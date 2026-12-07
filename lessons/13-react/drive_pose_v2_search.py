"""Drive pose v2 search (L3-28 Q5, C3/C5). Model only: no ROS, no device, no execution.

Pre-registered (PREREG, fixed before the run and written with this file's SHA before any search):
  hard filters H1..H7 and the ranking order. Results must not change them.
Stages: S1 0.05 rad grid (cheap polygon metrics) -> S2 0.02 rad refine around the S1 best -> S3 full metrics
(image self-occlusion mask, 16 hold-box corners, +/-2 deg extrinsic, look poses) -> S4 FCL incl. lidar housing
75/83/91 mm on S3 survivors in rank order until TOP_N pass.
Current = capture_move_plan.gravity static estimate (comparison only; x1.5 sensitivity reported). Not measured.
Run: python3 drive_pose_v2_search.py ../../artifacts/drive_pose_v2
"""
import hashlib, itertools, json, math, sys, time, xml.etree.ElementTree as ET
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np

PI = math.pi
LIM_OMX = ((-PI * .9, PI * .9), (-PI * .57, PI * .5), (-PI * .3, PI * .44), (-PI * .57, PI * .65))
W, H, INSET = 640, 480, 40
PREREG = dict(
    schema='drive_pose_v2_prereg_v1',
    omx_margin_rad=.05, hold_tol_rad=.03,
    look_theta_candidates_rad=[.8, 1.0, 1.2, 1.4], look_coverage_target=.95,
    sweep_radius_m=.30, body_rect_m=[[-.205, .125], [-.16, .16]], body_pad_m=.01,
    nav2_front_x_m=.125, front_rows_abs_y_m=.15, corridor_min_m=.26,
    depth_trust_slant_m=1.0, floor_grid_m=.025, self_occlusion_max=.10,
    extrinsic_perturb_deg=2.0, arm_max_x_m=.069, arm_min_z_m=.20,
    fcl_pass_m=.010, lidar_cases_mm=[75., 83., 91.], current_sensitivity=1.5,
    hard_filters=['H1 centre, 16 hold corners (+/-.03) and look poses inside OM-X - .05',
                  'H2 FCL non-adjacent and lidar housing >= .010 m, no contact, lidar 75/83/91 mm, centre + corners + look poses',
                  'H3 front: for |y|<=.15 the nearest visible floor x <= .125 (Nav2 front), centre and all corners',
                  'H4 seen corridor left and right >= .26 m, centre and all corners',
                  'H5 image self-occlusion (robot parts inside the 40 px inset) <= .10 at centre',
                  'H6 +/-2 deg camera roll/pitch/yaw (6 cases): H3 and H4 still hold at centre',
                  'H7 frames link4, link5, end_effector, camera optical, gripper L/R: x <= .069 and z >= .20, centre and corners'],
    ranking=['1 max estimated current over centre+corners, ascending (10 mA bins)',
             '2 look coverage (current-pose views only, conservative), descending',
             '3 min(corridor left, right), descending', '4 self-occlusion, ascending'],
    visibility_rule='floor point visible = in front of camera, inside 40 px inset, slant <= depth_trust, pixel not covered by '
                    'projected triangles of any robot collision element (camera_link excluded; triangles with a vertex within .01 m of the image plane skipped)',
    top_n=5)
FRAMES = ('link4', 'link5', 'end_effector_link', 'camera_color_optical_frame', 'gripper_left_link', 'gripper_right_link')


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def in_omx(q, margin):
    return all(lo + margin <= v <= hi - margin for v, (lo, hi) in zip(q, LIM_OMX))


def hold_corners(q, tol):
    return [[v + tol * s for v, s in zip(q, ss)] for ss in itertools.product((-1, 1), repeat=4)]


def look_poses(q, theta):
    return [[q[0] + theta] + list(q[1:]), [q[0] - theta] + list(q[1:])]


def rot(axis, a):
    c, s = math.cos(a), math.sin(a)
    if axis == 0: return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    if axis == 1: return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def hull_tris(v):
    from scipy.spatial import ConvexHull
    return v[ConvexHull(v).simplices]


def project(T, K, pts):
    """World points (N,3) -> (u, v, z_cam). T = camera_color_optical_frame in base_footprint."""
    pc = (pts - T[:3, 3]) @ T[:3, :3]
    z = pc[:, 2]
    with np.errstate(divide='ignore', invalid='ignore'):
        u = K[0, 0] * pc[:, 0] / z + K[0, 2]; v = K[1, 1] * pc[:, 1] / z + K[1, 2]
    return u, v, z


def grid_points(step):
    xs = np.round(np.arange(-.40, 1.2 + 1e-9, step), 4); ys = np.round(np.arange(-.90, .90 + 1e-9, step), 4)
    X, Y = np.meshgrid(xs, ys, indexing='ij')
    return xs, ys, np.stack([X.ravel(), Y.ravel(), np.zeros(X.size)], 1)


def corridor(vis, xs, ys):
    """vis (len(xs), len(ys)) bool. Rows of y seen while driving straight = any visible x. Contiguous from y=0."""
    row = vis.any(axis=0); i0 = int(np.argmin(np.abs(ys)))
    if not row[i0]: return 0., 0.
    L = i0
    while L + 1 < len(ys) and row[L + 1]: L += 1
    R = i0
    while R - 1 >= 0 and row[R - 1]: R -= 1
    return float(ys[L]), float(-ys[R])


def front_gap(vis, xs, ys, abs_y):
    worst = -math.inf
    for j, y in enumerate(ys):
        if abs(y) <= abs_y + 1e-9:
            cols = xs[vis[:, j] & (xs > 0)]
            worst = max(worst, float(cols.min()) if len(cols) else math.inf)
    return worst


def sweep_targets(xs, ys, pre):
    (bx0, bx1), (by0, by1) = pre['body_rect_m']; pad = pre['body_pad_m']
    X, Y = np.meshgrid(xs, ys, indexing='ij')
    inside_body = (X >= bx0 - pad) & (X <= bx1 + pad) & (np.abs(Y) <= by1 + pad)
    return (np.hypot(X, Y) <= pre['sweep_radius_m']) & (X >= bx0) & ~inside_body


class Model:
    def __init__(self, urdf, repo):
        from nominal_urdf_fk import Tree, origin
        from camera_mesh_audit import stl_vertices, corners
        from camera_pose_search import K
        self.tree, self.K = Tree(str(urdf)), np.array(K, float)
        self.elems = []
        for link in ET.parse(urdf).getroot().findall('link'):
            name = link.attrib['name']
            if name in ('camera_link', 'pi_camera_link'): continue
            for c in link.findall('collision'):
                g = c.find('geometry'); mesh, box, cyl = g.find('mesh'), g.find('box'), g.find('cylinder')
                if mesh is not None:
                    pre = 'package://turtlebot3_manipulation_description/'
                    v = stl_vertices(Path(repo) / 'turtlebot3_manipulation_description' / mesh.attrib['filename'][len(pre):])
                    tri = (v * np.array([float(x) for x in mesh.get('scale', '1 1 1').split()])).reshape(-1, 3, 3)
                elif box is not None:
                    h = np.array([float(x) for x in box.attrib['size'].split()]) / 2; tri = hull_tris(corners(-h, h))
                elif cyl is not None:
                    r, l = float(cyl.attrib['radius']), float(cyl.attrib['length']); a = np.linspace(0, 2 * PI, 16, endpoint=False)
                    tri = hull_tris(np.concatenate([np.c_[r * np.cos(a), r * np.sin(a), np.full(16, z)] for z in (-l / 2, l / 2)]))
                else: continue
                self.elems.append((name, origin(c.find('origin')), tri))
        self.xs, self.ys, self.pts = grid_points(PREREG['floor_grid_m'])

    def pos(self, q):
        p = dict(zip(('joint1', 'joint2', 'joint3', 'joint4'), q))
        p.update(gripper_left_joint=.01, gripper_right_joint=.01, wheel_left_joint=0., wheel_right_joint=0.); return p

    def cam(self, q, perturb=None):
        T = self.tree.transform('camera_color_optical_frame', self.pos(q), root='base_footprint').copy()
        if perturb is not None:
            ax, deg = perturb; T[:3, :3] = T[:3, :3] @ rot(ax, math.radians(deg))
        return T

    def mask(self, q, T):
        import cv2
        m = np.zeros((H, W), np.uint8); p = self.pos(q)
        for name, org, tri in self.elems:
            t = self.tree.transform(name, p, root='base_footprint') @ org
            w = tri.reshape(-1, 3) @ t[:3, :3].T + t[:3, 3]
            u, vv, z = project(T, self.K, w)
            ok = (z > .01).reshape(-1, 3).all(axis=1)
            if not ok.any(): continue
            uv = np.clip(np.c_[u, vv].reshape(-1, 3, 2)[ok], -4000, 4000).astype(np.int32)
            cv2.fillPoly(m, list(uv), 1)
        return m

    def visible(self, q, perturb=None):
        T = self.cam(q, perturb); m = self.mask(q, T)
        u, v, z = project(T, self.K, self.pts)
        slant = np.linalg.norm(self.pts - T[:3, 3], axis=1)
        ok = (z > .01) & (u >= INSET) & (u <= W - INSET) & (v >= INSET) & (v <= H - INSET) & (slant <= PREREG['depth_trust_slant_m'])
        iu, iv = np.clip(u, 0, W - 1).astype(int), np.clip(v, 0, H - 1).astype(int)
        ok &= m[iv, iu] == 0
        occ = float(m[INSET:H - INSET, INSET:W - INSET].mean())
        return ok.reshape(len(self.xs), len(self.ys)), occ

    def frames_ok(self, q):
        p = self.pos(q)
        f = [self.tree.transform(n, p, root='base_footprint')[:3, 3] for n in FRAMES]
        return max(x[0] for x in f) <= PREREG['arm_max_x_m'] and min(x[2] for x in f) >= PREREG['arm_min_z_m']


_M = None


def model():
    global _M
    if _M is None:
        from capture_limits_fcl import URDF, REPO
        _M = Model(URDF, REPO)
    return _M


def centre_j1(q):
    """Rotate j1 so the image centre ray hits the floor on y=0 (3 Newton-like steps)."""
    M = model(); q = list(q)
    for _ in range(3):
        T = M.cam(q); d = T[:3, 2]
        if d[2] >= -1e-6: return None
        s = -T[2, 3] / d[2]; c = T[:3, 3] + s * d
        if c[0] <= 0: return None
        q[0] -= math.atan2(c[1], c[0])
    return q


def current(q):
    import capture_move_plan as CMP
    rows = [CMP.gravity(x)[1] for x in [q] + hold_corners(q, PREREG['hold_tol_rad'])]
    return max(max(r.values()) for r in rows), {k: round(v) for k, v in rows[0].items()}


def cheap(q0):
    """S1/S2: polygon-free quick metrics at the centre only (no occlusion mask)."""
    M = model(); m = PREREG['omx_margin_rad'] + PREREG['hold_tol_rad']
    q = centre_j1(q0)
    if q is None or not in_omx(q, m) or not M.frames_ok(q): return None
    T = M.cam(q); u, v, z = project(T, M.K, M.pts)
    slant = np.linalg.norm(M.pts - T[:3, 3], axis=1)
    vis = ((z > .01) & (u >= INSET) & (u <= W - INSET) & (v >= INSET) & (v <= H - INSET) & (slant <= PREREG['depth_trust_slant_m'])).reshape(len(M.xs), len(M.ys))
    L, R = corridor(vis, M.xs, M.ys); fg = front_gap(vis, M.xs, M.ys, PREREG['front_rows_abs_y_m'])
    if min(L, R) < PREREG['corridor_min_m'] or fg > PREREG['nav2_front_x_m']: return None
    import capture_move_plan as CMP
    return dict(q=[round(x, 4) for x in q], cur=round(max(CMP.gravity(q)[1].values()), 1), L=L, R=R, front=fg)


def full(q):
    """S3: every non-FCL hard filter + ranking metrics."""
    M = model(); pre = PREREG; r = dict(q=[round(x, 5) for x in q], fail=[])
    corners_ = hold_corners(q, pre['hold_tol_rad'])
    if not all(in_omx(x, pre['omx_margin_rad']) for x in [q] + corners_): r['fail'].append('H1')
    if not all(M.frames_ok(x) for x in [q] + corners_): r['fail'].append('H7')
    vis_c, occ = M.visible(q); r['self_occlusion'] = round(occ, 4)
    if occ > pre['self_occlusion_max']: r['fail'].append('H5')
    rows = []
    for x in [q] + corners_:
        v = vis_c if x is q else M.visible(x)[0]
        L, R = corridor(v, M.xs, M.ys); rows.append((L, R, front_gap(v, M.xs, M.ys, pre['front_rows_abs_y_m'])))
    r['corridor_L'], r['corridor_R'], r['front_x'] = rows[0]
    r['corners_min_corridor'] = round(min(min(a, b) for a, b, _ in rows), 4); r['corners_max_front'] = round(max(c for *_, c in rows), 4)
    if r['corners_max_front'] > pre['nav2_front_x_m']: r['fail'].append('H3')
    if r['corners_min_corridor'] < pre['corridor_min_m']: r['fail'].append('H4')
    ext = []
    for ax, s in itertools.product((0, 1, 2), (-1, 1)):
        v = M.visible(q, (ax, s * pre['extrinsic_perturb_deg']))[0]; L, R = corridor(v, M.xs, M.ys)
        ext.append((min(L, R), front_gap(v, M.xs, M.ys, pre['front_rows_abs_y_m'])))
    r['extrinsic_min_corridor'] = round(min(a for a, _ in ext), 4); r['extrinsic_max_front'] = round(max(b for _, b in ext), 4)
    if r['extrinsic_min_corridor'] < pre['corridor_min_m'] or r['extrinsic_max_front'] > pre['nav2_front_x_m']: r['fail'].append('H6')
    tgt = sweep_targets(M.xs, M.ys, pre); best = None
    for th in pre['look_theta_candidates_rad']:
        lp = look_poses(q, th)
        if not all(in_omx(x, pre['omx_margin_rad']) for x in lp): continue
        u = vis_c.copy()
        for x in lp: u |= M.visible(x)[0]
        cov = float((u & tgt).sum() / tgt.sum())
        cand = dict(theta=th, coverage=round(cov, 4), poses=[[round(a, 5) for a in x] for x in lp])
        if best is None or cov > best['coverage'] + 1e-9: best = cand
        if cov >= pre['look_coverage_target']: best = cand; break
    r['look'] = best
    if best is None: r['fail'].append('H1')
    cmax, cc = current(q); r['max_current_ma'] = round(cmax); r['centre_current_ma'] = cc
    r['max_current_ma_x1p5'] = round(cmax * pre['current_sensitivity'])
    return r


def fcl(q_list):
    from drive_pose_study import gaps
    out = {}
    for name, urdf in LIDAR_URDFS.items():
        g = [gaps((urdf, q)) for q in q_list]
        out[name] = dict(min_m=min(x['min_m'] for x in g), lidar_min_m=min(x['lidar_min_m'] for x in g),
                         contacts=sorted({c for x in g for c in x['contacts']}),
                         worst=min(g, key=lambda x: min(x['min_m'], x['lidar_min_m']))['q'])
    return out


LIDAR_URDFS = {}


def rank_key(r):
    return (round(r['max_current_ma'] / 10), -(r['look'] or {}).get('coverage', 0), -min(r['corridor_L'], r['corridor_R']), r['self_occlusion'])


def main():
    out = Path(sys.argv[1])
    if out.exists(): raise SystemExit('output folder exists; use a new folder')
    out.mkdir(parents=True)
    (out / 'prereg.json').write_text(json.dumps(dict(PREREG, script_sha256=sha(__file__), written_unix=time.time()), indent=1))
    import capture_lidar_measured as LM, drive_pose_contract as D
    from capture_limits_fcl import URDF, BIN
    for mm in PREREG['lidar_cases_mm']:
        p = out / f'robot_lidar_{int(mm)}mm.urdf'; LM.make_urdf(p, mm / 1000); LIDAR_URDFS[f'lidar_{int(mm)}mm'] = p
    t0 = time.time(); m = PREREG['omx_margin_rad'] + PREREG['hold_tol_rad']
    rng = [np.round(np.arange(lo + m, hi - m + 1e-9, .05), 4) for lo, hi in LIM_OMX[1:]]
    g1 = [(0., a, b, c) for a, b, c in itertools.product(*rng)]
    with ProcessPoolExecutor(20) as ex:
        s1 = [r for r in ex.map(cheap, g1, chunksize=500) if r]
        s1.sort(key=lambda r: r['cur'])
        seeds = s1[:40]
        g2 = {tuple(np.round([0., r['q'][1] + a, r['q'][2] + b, r['q'][3] + c], 4)) for r in seeds
              for a, b, c in itertools.product(np.arange(-.04, .041, .02), repeat=3)}
        s2 = [r for r in ex.map(cheap, sorted(g2), chunksize=100) if r]
        s2.sort(key=lambda r: r['cur'])
        uniq, seen = [], set()
        for r in s2:
            k = tuple(np.round(r['q'][1:], 2))
            if k not in seen: seen.add(k); uniq.append(r)
        for r in s1:
            k = tuple(np.round(r['q'][1:], 2))
            if k not in seen: seen.add(k); uniq.append(r)
        s3 = list(ex.map(full, [r['q'] for r in uniq], chunksize=4))   # all S1+S2 survivors (run 1 capped at 200 found none)
        refs = dict(read3=list(D.CENTER_LOGICAL), read3_centred=centre_j1(list(D.CENTER_LOGICAL)), P1_scratch=[-.123, -.7, -.7, 1.9])
        ref_rows = dict(zip(refs, ex.map(full, list(refs.values()))))
    passing = sorted([r for r in s3 if not r['fail']], key=rank_key)
    chosen = []
    with ProcessPoolExecutor(6) as ex:
        for r in passing:
            qs = [r['q']] + hold_corners(r['q'], PREREG['hold_tol_rad']) + r['look']['poses']
            parts = [qs[i::6] for i in range(6)]
            res = list(ex.map(fcl, parts))
            agg = {k: dict(min_m=min(x[k]['min_m'] for x in res), lidar_min_m=min(x[k]['lidar_min_m'] for x in res),
                           contacts=sorted({c for x in res for c in x[k]['contacts']})) for k in LIDAR_URDFS}
            r['fcl'] = agg
            ok = all(v['min_m'] >= PREREG['fcl_pass_m'] and v['lidar_min_m'] >= PREREG['fcl_pass_m'] and not v['contacts'] for v in agg.values())
            if not ok: r['fail'].append('H2'); continue
            chosen.append(r)
            if len(chosen) >= PREREG['top_n']: break
        for k, r in ref_rows.items():
            qs = [r['q']] + hold_corners(r['q'], PREREG['hold_tol_rad']) + ((r['look'] or {}).get('poses') or [])
            res = list(ex.map(fcl, [qs[i::6] for i in range(6)]))
            r['fcl'] = {n: dict(min_m=min(x[n]['min_m'] for x in res), lidar_min_m=min(x[n]['lidar_min_m'] for x in res),
                                contacts=sorted({c for x in res for c in x[n]['contacts']})) for n in LIDAR_URDFS}
    rep = dict(schema='drive_pose_v2_search_v1', execution_allowed=False, physical_pose_certified=False,
               counts=dict(s1_grid=len(g1), s1_pass=len(s1), s2_grid=len(g2), s2_pass=len(s2), s3_evaluated=len(s3),
                           s3_pass_non_fcl=len(passing), fcl_checked=len(passing) and sum(1 for r in passing if 'fcl' in r), chosen=len(chosen)),
               s3_fail_tally={h: sum(h in r['fail'] for r in s3) for h in ('H1', 'H3', 'H4', 'H5', 'H6', 'H7')},
               chosen=chosen, references=ref_rows,
               s3_rows=[{k: r.get(k) for k in ('q', 'fail', 'max_current_ma', 'corridor_L', 'corridor_R', 'front_x', 'corners_min_corridor',
                                                'corners_max_front', 'extrinsic_min_corridor', 'extrinsic_max_front', 'self_occlusion')}
                        | dict(look_coverage=(r.get('look') or {}).get('coverage'), look_theta=(r.get('look') or {}).get('theta')) for r in s3], elapsed_s=round(time.time() - t0, 1),
               sources=dict(script_sha256=sha(__file__), urdf_sha256=sha(URDF), fcl_binary_sha256=sha(BIN)),
               limitations=['nominal URDF/K; real D435 extrinsics, intrinsics, cable and sag not modelled',
                            'current is a static gravity estimate; real load was larger than this model before (0-BS) -> compare only',
                            'self-occlusion = projected convex hulls of collision elements (conservative); floor assumed flat z=0',
                            'look coverage uses current-pose views only (path history ignored, conservative)',
                            'FCL samples centre, 16 hold corners and look poses only; motion into the pose is not checked'])
    (out / 'search.json').write_text(json.dumps(rep, indent=1))
    print(json.dumps(dict(counts=rep['counts'], tally=rep['s3_fail_tally'], elapsed=rep['elapsed_s'],
                          chosen=[{k: r[k] for k in ('q', 'max_current_ma', 'max_current_ma_x1p5', 'corridor_L', 'corridor_R', 'front_x', 'self_occlusion', 'look')} for r in chosen],
                          refs={k: {kk: r.get(kk) for kk in ('q', 'fail', 'max_current_ma', 'corridor_L', 'corridor_R', 'front_x', 'self_occlusion')} for k, r in ref_rows.items()}), ensure_ascii=False)[:6000])


if __name__ == '__main__':
    main()
