#!/usr/bin/env python3
"""q5_push_v1 (Lv3 L3-40 M2 X1~X5, M4; L3-41 N4): nominal geometry of pushing a STANDING chocoemong over with a j1-only
sweep (base fixed), and the re-judgement of the lying grasp that follows. Calculation only, operational=False.
RULE FILE: its SHA goes into RUN/prereg.json before `scan`. Editing it after the prereg closes the run.
Contact dynamics are NOT modelled: every pass is "nominal geometry, real test required" (grade as T, below F).

Pre-stated (Lv3 L3-41 N4): after the push the only strict pack path is chocoemong190_50y lying g0.8 (run5/run6);
50y/37y g1.0 have no strict path and are not a route.

Item: chocoemong 118 x 50 x 37 mm standing, the 50 mm face is pushed (face normal tangential), it tips over the 37 mm
side about the far bottom edge (tip angle atan(.037/.118) = 17.4 deg) and rests on its 118 x 50 face (height .037).
Robot: base_footprint, joint1 axis at x = AX. Item centre at radius r (end_effector_link origin radius) and bearing beta;
sweep direction s = +1 (ccw) / -1 (cw). Finger side extent from the EE axis DELTA (URDF collision, grip .01).

Grid (prereg): beta in {-1.0,-.5,0,.5,1.0}, s in {+1,-1}, h_p (EE origin height) in {.085,.095,.105},
  phi (tool angle, + down) in {0,.2,.4,.6}, r in [.27,.36] step .01 with R6 IK (ik_ee, LIM_R6) at every sweep sample.
  Gate order IK -> G2 -> sweep/fall FCL -> G3/G4 -> approach FCL; the first failing gate ends that config (reported).
Sweep: j1 from theta_start = beta - s*(.0185 + DELTA + GAP)/r to theta_end = theta_contact + s*STROKE/r,
  theta_contact = beta - s*(.0185 + DELTA)/r; samples <= .05 rad. Before contact the item stands; after contact the
  item is tipped by the angle alpha that puts its pushed face at the finger (quasi-static, alpha <= 17.4 deg); at
  theta_end the arm stops (Delta-j1 limit) and the item leans on the finger until it separates (separation angle by bisection on item_fingers >= 0, from
  max(17.4 deg, face displacement = stroke) to 90 deg, 6 steps); the fall from separation -> 90 deg is sampled (6)
  with the arm there (quasi-static; the finger touches ~6 mm before the nominal contact angle: reported).
Approach: joint-linear drive_v2 centre -> q_pre (same r/h_p/phi, j1 = theta_start - s*PRE_SWEEP), then j1-only to
  q_start (<= .05 rad samples), item standing.
Gates (all >= FCL_PASS unless noted), robot + lidar 75/83/91 + item + floor slab:
  G1 arm (self), lidarNN, arm_bin (arm/fingers vs floor), item_robot (item vs non-finger links) on approach, sweep, fall;
     item_fingers >= .01 on the approach and at the sweep start (no early contact); item_fingers >= 0 during the fall.
  G2 forbidden (X1): the fall region (from the pivot edge, length h + .02 + .01, width a + .04) does not enter the body
     rect [-.205,.125] x [-.16,.16] + .02. The finger sweep band (radial r-.067..r+.021 widened .01) and the low
     approach EE track (z < .20, widened .02) are covered by FCL against the robot and by G3.
  G3 seen_clear feasibility (X1): every 2.5 cm floor cell of those regions (except under the standing item) is visible
     (in image 40 px inset, robot mask + standing-item mask) from drive_v2 centre or one of the empty-gripper look poses
     (centre j1 + k*.25 within +-2.75).
  G4 re-observation (Lv3 safety 5): the 4 top corners of the rested item visible from those poses (robot mask).
  G5 X2 (reported, not gated): contact band height, push-line offset budget, sweep rotation of the push direction.
  G6 current (M4): static push torque estimate reported; the limit is UNDECIDED -> any implementation must refuse to
     push (fail-closed) until a measured hold current and a Lv3-approved limit exist.
X4 (once): grasp_feasible + K2' (C1._k2, depths 0/-.02, j1 offsets) for chocoemong190_50y lying g0.8, recomputed, and
     the check that its lying cross-section height equals the rest height .037.
Run: python3 q5_push_v1.py prereg RUN   /   python3 q5_push_v1.py scan RUN
"""
import hashlib, json, math, sys, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import d5_drop_contract_v1 as C1
import drive_pose_contract_v2 as D2

ITEM = dict(kind='box', a=.050, b=.037, h=.118)            # standing: x(b=.037) along the tangent, y(a=.050) radial
ROUTE = 'chocoemong190_50y/lying/g0.8'
BETAS = [-1.0, -.5, 0., .5, 1.0]; SIGNS = [1, -1]; HPS = [.085, .095, .105]; PHIS = [0., .2, .4, .6]
RS = [round(.27 + .01 * i, 3) for i in range(10)]
GAP, STROKE, DELTA = .02, .04, .0586
FINGER_X = (-.0674, .0207); FINGER_Z = .029
FCL_PASS = .01; STEP = .05; BODY = ((-.205, .125), (-.16, .16)); BODY_PAD = .02
TIP = math.atan2(ITEM['b'], ITEM['h'])
MU_NOTE = 'tip before slide needs h_eff > (b/2)/mu; mu unmeasured'
PRE_SWEEP = .25; APP_LOW_Z = .20
RULE = dict(schema='q5_push_rule_v1', item=ITEM, route=ROUTE, betas=BETAS, signs=SIGNS, h_p=HPS, phi=PHIS, r=[RS[0], RS[-1], .01],
            pre_sweep_rad=PRE_SWEEP, approach_low_z=APP_LOW_Z, order='IK -> G2 forbidden -> sweep+fall FCL -> G3/G4 visibility -> approach FCL; first failing gate ends the config',
            gap=GAP, stroke=STROKE, finger_delta=DELTA, fcl_pass=FCL_PASS, step=STEP, body_rect=BODY, body_pad=BODY_PAD,
            tip_deg=round(math.degrees(TIP), 2), look_poses='drive_v2 centre j1 + k*.25 within +-2.75 (empty gripper)',
            current_limit='UNDECIDED (fail-closed)', grade='nominal geometry, real test required')


def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def AX():
    import arm_ik
    return C1.link1_xyz()[0] + arm_ik.SHOULDER[0]


def frame(beta, s):
    """radial unit, tangent unit (ccw)."""
    return np.array([math.cos(beta), math.sin(beta), 0.]), np.array([-math.sin(beta), math.cos(beta), 0.])


def item_T(r, beta, s, alpha):
    """Standing item rotated by alpha about its far bottom edge (away from the pusher)."""
    ur, ut = frame(beta, s); c = np.array([AX(), 0., 0.]) + r * ur
    push = s * ut                                         # push direction
    piv = c + push * ITEM['b'] / 2                          # far bottom edge (line along ur), z = 0
    x0 = push; y0 = ur; z0 = np.array([0., 0., 1.])
    ca, sa = math.cos(alpha), math.sin(alpha)
    x = ca * x0 - sa * z0; z = sa * x0 + ca * z0; y = np.cross(z, x)
    T = np.eye(4); T[:3, 0], T[:3, 1], T[:3, 2] = x, y, z
    centre_rel = -ITEM['b'] / 2 * x + ITEM['h'] / 2 * z     # from the pivot edge
    T[:3, 3] = piv + centre_rel
    return T


def item_block(T):
    return f"item 0 B {ITEM['b']} {ITEM['a']} {ITEM['h']}\n" + ' '.join(format(float(v), '.17g') for v in T[:3, :].reshape(-1)) + '\n'


def floor_block():
    T = np.eye(4); T[2, 3] = -.011
    return ('bin_floorplane', C1.box_block('bin_floorplane', (4., 4., .02), T))


def item_pts(T):
    P = np.array([[sx * ITEM['b'] / 2, sy * ITEM['a'] / 2, sz * ITEM['h'] / 2] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    return P @ T[:3, :3].T + T[:3, 3]


def alpha_free(u, h_eff):
    """Unclipped: the tip angle at which the face point has moved u (used for the fall start after the stroke)."""
    lo, hi = 0., math.pi / 2
    for _ in range(50):
        m = (lo + hi) / 2
        if ITEM['b'] * (1 - math.cos(m)) + h_eff * math.sin(m) < u: lo = m
        else: hi = m
    return hi


def alpha_for(u, h_eff):
    """Tip angle that moves the pushed face point at height h_eff by u (face point x = b - b cos a + h sin a)."""
    if u <= 0: return 0.
    lo, hi = 0., TIP
    if ITEM['b'] * (1 - math.cos(hi)) + h_eff * math.sin(hi) <= u: return TIP
    for _ in range(40):
        m = (lo + hi) / 2
        if ITEM['b'] * (1 - math.cos(m)) + h_eff * math.sin(m) < u: lo = m
        else: hi = m
    return lo


def q_at(r, h_p, phi, theta):
    q = C1.ik_ee((AX() + r, 0., h_p), phi)
    if q is None: return None
    q = list(q); q[0] = theta
    import arm_ik
    lo, hi = arm_ik.LIM_R6[0]
    return q if lo <= theta <= hi else None


def gated(r, kind):
    keep = ('arm', 'lidar75', 'lidar83', 'lidar91', 'arm_bin', 'item_robot')
    return {k: v for k, v in r.items() if k in keep}


def fcl_at(q, T):
    return C1.fcl(q, .01, [floor_block(), ('item', item_block(T))])


def region_points(r, beta, s, th0, th1, approach_xy):
    ur, ut = frame(beta, s); push = s * ut; c = np.array([AX(), 0.]) + r * ur[:2]
    pivot = c + push[:2] * ITEM['b'] / 2
    L = ITEM['h'] + .02 + .01; Wd = ITEM['a'] + .04
    fall = [pivot + push[:2] * t + ur[:2] * w for t in np.arange(0, L + 1e-9, .005) for w in np.arange(-Wd / 2, Wd / 2 + 1e-9, .005)]
    band = []
    for th in np.linspace(th0, th1, max(2, int(abs(th1 - th0) / .01) + 1)):
        u = np.array([math.cos(th), math.sin(th)])
        for rr in np.arange(r + FINGER_X[0] - .01, r + FINGER_X[1] + .01 + 1e-9, .005):
            band.append(np.array([AX(), 0.]) + rr * u)
    app = [] if not len(approach_xy) else [np.asarray(p) + d * np.array([math.cos(a), math.sin(a)]) for p in approach_xy for d in (0., .02) for a in np.linspace(0, 2 * math.pi, 8, endpoint=False)]
    under = (c, ur[:2], push[:2])
    return np.array(fall), np.array(band), np.array(app), under


def in_body(pts):
    (x0, x1), (y0, y1) = BODY; p = BODY_PAD
    return bool(((pts[:, 0] >= x0 - p) & (pts[:, 0] <= x1 + p) & (pts[:, 1] >= y0 - p) & (pts[:, 1] <= y1 + p)).any())


def look_poses():
    c0 = list(D2.CENTER_LOGICAL); out = []
    for k in range(-11, 12):
        j1 = c0[0] + .25 * k
        if abs(j1) <= 2.75: out.append([j1] + c0[1:])
    return out


def vis_union(M, V1, item_world, poses):
    import cv2
    acc = np.zeros(len(M.pts), bool)
    for q in poses:
        T = M.cam(q); m = M.mask(q, T).copy()
        if item_world is not None:
            u, v, z = V1.project(T, M.K, item_world)
            if (z > .01).sum() >= 3: cv2.fillPoly(m, [cv2.convexHull(np.clip(np.c_[u, v][z > .01], -4000, 4000).astype(np.int32))], 1)
        u, v, z = V1.project(T, M.K, M.pts)
        ok = (z > .01) & (u >= V1.INSET) & (u <= V1.W - V1.INSET) & (v >= V1.INSET) & (v <= V1.H - V1.INSET)
        iu, iv = np.clip(u, 0, V1.W - 1).astype(int), np.clip(v, 0, V1.H - 1).astype(int)
        acc |= ok & (m[iv, iu] == 0)
    return acc


def cells_of(M, pts):
    res = M.xs[1] - M.xs[0]
    ix = np.round((pts[:, 0] - M.xs[0]) / res).astype(int); iy = np.round((pts[:, 1] - M.ys[0]) / res).astype(int)
    ok = (ix >= 0) & (ix < len(M.xs)) & (iy >= 0) & (iy < len(M.ys))
    return set(zip(ix[ok].tolist(), iy[ok].tolist())), bool(ok.all())


def _job(a):
    import drive_pose_v2_search as V1
    beta, s, h_p, phi, r = a
    out = dict(beta=beta, s=s, h_p=h_p, phi=phi, r=r)
    th_c = beta - s * (ITEM['b'] / 2 + DELTA) / r; th0 = th_c - s * GAP / r; th1 = th_c + s * STROKE / r
    n = max(1, math.ceil(abs(th1 - th0) / STEP)); ths = [th0 + (th1 - th0) * i / n for i in range(n + 1)]
    qs = [q_at(r, h_p, phi, t) for t in ths]
    if any(q is None for q in qs): return dict(out, passed=False, reason='ik')
    q_pre = q_at(r, h_p, phi, th0 - s * PRE_SWEEP)
    if q_pre is None: return dict(out, passed=False, reason='ik_pre')
    c0 = list(D2.CENTER_LOGICAL); app = C1.joint_path(c0, q_pre, STEP) + C1.joint_path(q_pre, qs[0], STEP)[1:]
    T0 = item_T(r, beta, s, 0.); worst = {}; fail = []
    E = [C1.ee_T(q)[:3, 3] for q in app]; E = [e[:2] for e in E if e[2] < APP_LOW_Z]       # only the low part of the track
    fall, band, appr, under = region_points(r, beta, s, th0, th1, E)
    if in_body(fall): return dict(out, passed=False, fail=['forbidden_body'])      # band/approach: FCL (arm-body) + G3
    def take(r_, ph, fingers_min=None):
        for k, v in r_.items():
            kk = f'{ph}:{k}'
            if kk not in worst or v['min_m'] < worst[kk]: worst[kk] = v['min_m']
        g = gated(r_, ph)
        if any(v['min_m'] < FCL_PASS for v in g.values()): fail.append(ph + ':' + min(g, key=lambda k: g[k]['min_m']))
        if fingers_min is not None and r_.get('item_fingers', dict(min_m=9))['min_m'] < fingers_min: fail.append(ph + ':item_fingers')
    h_eff = min(h_p + FINGER_Z, ITEM['h'])
    alpha_end = 0.
    for i, (t, q) in enumerate(zip(ths, qs)):
        u = s * (t - th_c) * r; al = alpha_for(u, h_eff); alpha_end = al
        take(fcl_at(q, item_T(r, beta, s, al)), 'sweep', FCL_PASS if i == 0 else None)
    # quasi-static: the item leans on the finger until it separates; separation angle by bisection (item_fingers >= 0)
    lo, hi = max(TIP, alpha_free(STROKE, h_eff)), math.pi / 2
    sep = lambda al: fcl_at(qs[-1], item_T(r, beta, s, al)).get('item_fingers', dict(min_m=9))['min_m'] >= 0.
    if not sep(hi): return dict(out, passed=False, fail=['fall:no_separation'], worst=worst)
    if not sep(lo):
        for _ in range(6):
            m = (lo + hi) / 2
            if sep(m): hi = m
            else: lo = m
        a_fall = hi
    else: a_fall = lo
    out['fall_separation_deg'] = round(math.degrees(a_fall), 1)
    for al in np.linspace(a_fall, math.pi / 2, 6):
        take(fcl_at(qs[-1], item_T(r, beta, s, al)), 'fall', 0.)
    if fail: return dict(out, passed=False, fail=fail, worst=worst)
    M = V1.model(); poses = look_poses(); vis = vis_union(M, V1, item_pts(T0), poses).reshape(len(M.xs), len(M.ys))
    c, ur, push = under; need = np.concatenate([fall, band, appr])
    rel = need - c; inside = (np.abs(rel @ push) <= ITEM['b'] / 2 + .0125) & (np.abs(rel @ ur) <= ITEM['a'] / 2 + .0125)
    cells, in_grid = cells_of(M, need[~inside])
    unseen = [cc for cc in cells if not vis[cc]]
    g3 = in_grid and not unseen
    if not g3: fail.append(f'unseen:{len(unseen)}' if in_grid else 'outside_grid')
    Tf = item_T(r, beta, s, math.pi / 2); top = item_pts(Tf)
    top = top[np.argsort(top[:, 2])[-4:]]
    import cv2
    seen4 = []
    for p in top:
        ok = False
        for q in poses:
            T = M.cam(q); m = M.mask(q, T); u, v, z = V1.project(T, M.K, p[None])
            if z[0] > .01 and V1.INSET <= u[0] <= V1.W - V1.INSET and V1.INSET <= v[0] <= V1.H - V1.INSET and not m[int(v[0]), int(u[0])]:
                ok = True; break
        seen4.append(ok)
    g4 = all(seen4)
    if not g4: fail.append('reobserve')
    if fail: return dict(out, passed=False, fail=fail, worst=worst, reobserve=seen4)
    for q in app: take(fcl_at(q, T0), 'approach', FCL_PASS)
    x2 = dict(contact_band_z=[round(max(h_p - FINGER_Z, 0.), 3), round(h_eff, 3)], finger_covers_face_radial=[round(FINGER_X[0], 4), round(FINGER_X[1], 4)],
              push_dir_rotation_rad=round(abs(th1 - th_c), 4), stroke_m=STROKE, tip_alpha_at_end_deg=round(math.degrees(alpha_end), 1),
              mu_min_tip_before_slide=round((ITEM['b'] / 2) / h_eff, 3))
    g6 = dict(force_n=round(.205 * 9.81 * (ITEM['b'] / 2) / h_eff, 3), j1_torque_nm=round(.205 * 9.81 * (ITEM['b'] / 2) / h_eff * r, 3), limit='UNDECIDED')
    gmin = {k: v for k, v in worst.items() if k.split(':')[1] in ('arm', 'lidar75', 'lidar83', 'lidar91', 'arm_bin', 'item_robot')}
    return dict(out, passed=not fail, fail=fail, n_approach=len(app), n_sweep=len(ths), worst=worst,
                min_gated=round(min(gmin.values()), 5) if gmin else None, x2=x2, g6=g6, reobserve=seen4)


def x4():
    c = next(dict(c) for c in C1.combos() if C1.ckey(c) == ROUTE)
    gf = C1.grasp_feasible(c)
    it = C1.PREREG['items'][c['item']]; L = C1.item_local(it, c['posture'], c['phi_g'], c['frac'], 0.)
    pts = (C1.item_points(it) @ L[:3, :3].T + L[:3, 3]) @ C1.rot_y(c['phi_g']).T
    height = float(np.ptp(pts[:, 2]))
    c0 = list(D2.CENTER_LOGICAL); k2 = []
    for dx in (0., -.02):
        for o in C1.PREREG['k2_j1_offsets']:
            _, _, j1, r = C1._k2((c, dx, [c0[0] + o] + c0[1:]))
            k2.append(dict(dx=dx, j1_offset=o, item_robot=r.get('item_robot', dict(min_m=None))['min_m'],
                           lidar=min(r[k]['min_m'] for k in r if k.startswith('lidar'))))
    k2_pass = all((x['item_robot'] is None or x['item_robot'] >= FCL_PASS) and x['lidar'] >= FCL_PASS for x in k2)
    return dict(route=ROUTE, grasp=gf, lying_height_m=round(height, 4), rest_height_m=ITEM['b'], height_match=abs(height - ITEM['b']) < 1e-6,
                k2=k2, k2_pass=k2_pass, pack_f='run5 strict A/B (look rule) + run6 robustness')


def prereg(run):
    run = Path(run); run.mkdir(parents=True, exist_ok=True); p = run / 'prereg.json'
    if p.exists(): raise SystemExit('prereg.json exists (new folder for changes)')
    files = {'d5_drop_contract_v1': Path(C1.__file__), 'drive_pose_contract_v2': Path(D2.__file__)}
    doc = dict(schema='q5_push_v1_prereg', source='Lv3 L3-40 M2 (X1~X5), M4; L3-41 N4', rule=RULE, rule_file=str(Path(__file__).resolve()),
               rule_sha256=sha(__file__), inputs={k: dict(path=str(v.resolve()), sha256=sha(v)) for k, v in files.items()},
               select='per (beta, s): passing configs listed; preferred = largest min gated distance, then middle h_p; '
                      'grade nominal geometry / real test required; no result changes these rules',
               written_unix=time.time())
    p.write_text(json.dumps(doc, indent=1)); print(p, sha(p))


def scan(run):
    run = Path(run).resolve(); pre = json.loads((run / 'prereg.json').read_text())
    if pre['rule_sha256'] != sha(__file__): raise SystemExit('rule file changed after prereg')
    for k, v in pre['inputs'].items():
        if sha(v['path']) != v['sha256']: raise SystemExit(f'input {k} changed after prereg')
    t0 = time.time()
    cand = [(b, s, h, ph, r) for b in BETAS for s in SIGNS for h in HPS for ph in PHIS for r in RS
            if C1.ik_ee((AX() + r, 0., h), ph) is not None]
    with ProcessPoolExecutor(20) as ex: rows = list(ex.map(_job, cand, chunksize=2))
    summ = {}
    for b in BETAS:
        for s in SIGNS:
            rr = [x for x in rows if x['beta'] == b and x['s'] == s]; ok = [x for x in rr if x['passed']]
            fails = {}
            for x in rr:
                for f in x.get('fail', [x.get('reason')]):
                    kf = f if f.startswith(('approach', 'sweep', 'fall')) else f.split(':')[0]; fails[kf] = fails.get(kf, 0) + 1
            best = max(ok, key=lambda x: (x['min_gated'], -abs(x['h_p'] - .095))) if ok else None
            summ[f'beta{b:+.1f}/s{s:+d}'] = dict(n=len(rr), passed=len(ok), best=None if not best else {k: best[k] for k in ('h_p', 'phi', 'r', 'min_gated', 'x2', 'g6')},
                                                  fail_counts=dict(sorted(fails.items(), key=lambda kv: -kv[1])[:6]))
    x = x4()
    (run / 'scan.json').write_text(json.dumps(dict(schema='q5_push_v1', operational=False, prereg_sha256=sha(run / 'prereg.json'), summary=summ,
        x4=x, rows=rows, n_ik=len(cand), elapsed_s=round(time.time() - t0, 1),
        limitations=['contact dynamics, friction, mass unmodelled (nominal geometry only, real test required)',
                     'quasi-static tip angle; finger extent from URDF collision at grip .01', 'scene objects (bins, walls) are runtime checks',
                     'current limit undecided: implementation must be fail-closed (M4)']), indent=1))
    print(json.dumps(dict(summary=summ, x4={k: v for k, v in x.items() if k != 'k2'}), indent=1)); print('elapsed', round(time.time() - t0))


if __name__ == '__main__':
    a = sys.argv
    if a[1] == 'prereg': prereg(a[2])
    elif a[1] == 'scan': scan(a[2])
    else: raise SystemExit(__doc__)
