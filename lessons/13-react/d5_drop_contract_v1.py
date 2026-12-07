"""Lv3 L3-33 (M1~M4, H1~H4): D5 drop contract + carried-item model v2 (grasp angle phi_g) + look-around. Model only.

No ROS, no device, no GPU, operational=False. Existing files (f4_*, se2_envelope_v2, fixture, dpolicy, envelopes, j2i)
are imported or read, never modified. Every stage writes into ONE pre-registered run folder (prereg.json first; each
stage refuses to run when prereg.json does not match PREREG of this file).

Stages (python3 d5_drop_contract_v1.py RUN_DIR STAGE):
  prereg  write RUN_DIR/prereg.json (folder must be new)
  m3      grasp feasibility, F4' (lidar plane occlusion), K2' (item clearance vs links), E1v2' (carry envelope) -> m3/
  ik      D5 candidates F (front entrance), S (side approach), W (over the top, reference) IK + bin margins -> d5/ik.json
  fcl     D5 FCL of the whole drop sequence (lidar 75/83/91 in one call) -> d5/fcl.json
  tag     D5 condition 4: AprilTag + floor target visibility at the drop stance (drive_v2) -> d5/tag.json
  look    look-around: joint1 sweep FCL (empty gripper) + floor visibility union -> look/look.json
The path stage (condition 1, E1v2') is nav_cfg/real_maps/d5_drop_path_v1.py (same RUN_DIR).

Carried item model v2 (fixes the v1 assumption 'item axis = gripper z' = horizontal grasp only):
  gripper frame = end_effector_link (x tool, y finger closing, pitch phi = j2+j3+j4, positive down). Item grasped
  on the floor with tool angle phi_g keeps its world orientation at the grasp, so in the gripper frame
    standing: item up-axis a = (-sin phi_g, 0, cos phi_g), grip point at fraction f of the height from the bottom
    lying:    item axis a = (cos phi_g, 0, sin phi_g) (radial, OMX has no wrist roll), grip at the middle
  depth dx shifts the item along gripper x (negative = toward the palm). During drop the tool angle is phi_g again,
  so the item is upright (standing) / horizontal (lying) at the drop.
"""
import functools, hashlib, itertools, json, math, subprocess, sys, tempfile, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
SCHEMA = 'd5_drop_contract_v1'

PREREG = dict(
    schema=SCHEMA + '_prereg',
    source='Lv3 L3-33 conditional approval (M1 H1~H4, M2 (a)~(d), M3, M4 (i)); user decisions 2026-12-06',
    items=dict(coke250=dict(kind='cyl', r=.0525 / 2, h=.133, bin='can'),
               pokeball_soda220=dict(kind='cyl', r=.0528 / (1 + math.cos(math.radians(36))), h=.170, bin='pet',
                                     note='circumscribed cylinder of the 5-sided prism; neck height/diameter unmeasured'),
               chocoemong190_50y=dict(kind='box', a=.050, b=.037, h=.118, bin='pack'),
               chocoemong190_37y=dict(kind='box', a=.037, b=.050, h=.118, bin='pack')),
    postures=['standing', 'lying'],
    phi_g=[0., .8, 1.0, 1.2, 1.4, 1.6],               # 0 = horizontal grasp (M4 i); .8..1.6 = approach_r6.PHI_RANGE samples
    standing_frac=.80,                                  # recycle_grasp_candidate BODY_Q
    neck_case=dict(item='pokeball_soda220', posture='standing', phi_g=0., frac=.88, note='nominal neck height, unmeasured'),
    depths_m=[0., -.005, -.01, -.02],
    grasp_reach_r_m=[.10, .60, .005],                   # horizontal distance from the joint1 axis, grasp feasibility scan
    ee_to_pad_m=.009,                                   # arm_ik TOOL .135 = end_effector .126 + .009
    fcl_pass_m=.010, lidar_cases_mm=[75., 83., 91.], slab_half_mm=[0., 5., 10., 15.],
    k2_j1_offsets=[-1.0, -.75, -.5, -.25, 0., .25, .5, .75, 1.0],
    e1_j1_step=.01, e1_pad_m=.01, e1_rule='path uses the conservative union over all grasp-feasible combos (Lv3 H1)',
    bin=dict(outer_depth_m=[.16, .196], outer_width_m=.246, wall_m=.003, floor_m=.003, lip_h_m=.025,
             wall_h_m=[.16, .195], placement_depth_m=.16, collision_wall_h_m=.195, collision_depth_m=.196,
             tag=dict(size_m=.060, centre_h_m=.100, ids={'can': 30, 'pet': 31, 'pack': 32}),
             note='user table: 24.5 x 16 x 19.5 cm (depth/height ambiguous); tutor USD recycle_bin: depth .196, back/side '
                  'walls .160, lip .025, tag 60 mm centre .100 on the inner back wall. Placement uses the smaller depth '
                  '(.16), collision uses the taller walls (.195) and the larger depth (.196); tag checked for both depths.'),
    drop=dict(lip_clear_m=.02, release_above_floor_m=.02, side_margin_m=.01, w_top_clear_m=.02,
              cart_step_m=.01, joint_step_max_rad=.05, grip_closed=.01, grip_open=[.01, .0145, .019],
              target_y_m=[-.04, -.02, 0., .02, .04],
              sequence='run2 direct: drive_v2 -(joint-linear)-> q_in (item at target, bottom lip+.02) -(vertical)-> q_low '
                       '(bottom floor+.02) -> open -> released item put on the floor (static obstacle) -> vertical lift to '
                       'the q_in height -(joint-linear)-> drive_v2. run1 straight insertion was infeasible (RUN1_CLOSED.md)',
              retract_finger_item_min_m=.003),
    cand_F=dict(front_x_cases=[.069, .125], d_m=[0., .25, .01], psi=[-.20, -.10, 0., .10, .20], e_m=[-.06, -.03, 0., .03, .06]),
    cand_S=dict(half_width_m=.16, s_m=[0., .25, .01], u_m=[-.24, .24, .02], psi=[-.20, -.10, 0., .10, .20], sides=['left', 'right']),
    cand_W=dict(front_x_cases=[.069, .125], d_m=[0., .25, .01], psi=[0.], e_m=[0.]),
    fcl_plan='nominal psi=0,e=0 (F) / psi=0 (S, best-margin u per s) at every feasible d|s step .02 with the best-margin '
             'target; then psi+-.2 (and e+-.06 for F) corners at the best d; joint-linear transitions <= .05 rad; sequence in drop.sequence',
    tag_rule='60 mm tag corners inside the image (40 px inset) at drive_v2 centre or a look pose, ray not blocked by the '
             'robot (self mask) or bin walls; distance and incidence reported; floor target footprint corners visible',
    look=dict(j1_range=[-2.75, 2.75], step_max=.05, rear_strips_m=[.30, .45], rear_half_width_m=.18,
              rear_max_age_s=2.0, reverse_max='minimal length that makes the rotation disk fully seen (runtime)',
              carrying='no look beyond centre +-1.0 while holding an item (Lv3 M2 d)'),
)


def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def prereg_sha(): return hashlib.sha256(json.dumps(PREREG, sort_keys=True).encode()).hexdigest()


def check_run(run):
    p = Path(run) / 'prereg.json'
    if not p.exists(): raise SystemExit('prereg.json missing: run the prereg stage first')
    d = json.loads(p.read_text())
    if d['prereg_sha256'] != prereg_sha(): raise SystemExit('PREREG changed after pre-registration: use a new run folder')
    return d


# ---------------------------------------------------------------- geometry helpers
def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def item_local(item, posture, phi_g, frac, dx):
    """4x4 item frame (z = item axis, centred) in the gripper (end_effector_link) frame."""
    g = phi_g; h = item['h']
    if posture == 'standing':
        a = np.array([-math.sin(g), 0., math.cos(g)]); s0, s1 = -frac * h, (1 - frac) * h
    else:
        a = np.array([math.cos(g), 0., math.sin(g)]); s0, s1 = -h / 2, h / 2
    y = np.array([0., 1., 0.]); x = np.cross(y, a)
    T = np.eye(4); T[:3, 0], T[:3, 1], T[:3, 2] = x, y, a
    T[:3, 3] = np.array([dx, 0., 0.]) + a * (s0 + s1) / 2
    return T


def item_points(item, n=24):
    """Surface sample points in the item frame (for hulls / extents)."""
    h = item['h']
    if item['kind'] == 'cyl':
        t = np.linspace(0, 2 * math.pi, n, endpoint=False)
        ring = np.c_[item['r'] * np.cos(t), item['r'] * np.sin(t)]
        return np.concatenate([np.c_[ring, np.full(n, z)] for z in (-h / 2, h / 2)])
    return np.array([[sx * item['b'] / 2, sy * item['a'] / 2, sz * h / 2] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])


def item_block(name, item, T):
    head = f"{name} 0 C {item['r']} {item['h']}" if item['kind'] == 'cyl' else f"{name} 0 B {item['b']} {item['a']} {item['h']}"
    return head + '\n' + ' '.join(format(float(v), '.17g') for v in T[:3, :].reshape(-1)) + '\n'


def box_block(name, size, T):
    return f"{name} 0 B {size[0]} {size[1]} {size[2]}\n" + ' '.join(format(float(v), '.17g') for v in T[:3, :].reshape(-1)) + '\n'


def combos(with_neck=True):
    P = PREREG; out = []
    for it in P['items']:
        for po in P['postures']:
            for g in P['phi_g']:
                out.append(dict(item=it, posture=po, phi_g=g, frac=P['standing_frac']))
    if with_neck:
        n = P['neck_case']; out.append(dict(item=n['item'], posture=n['posture'], phi_g=n['phi_g'], frac=n['frac'], neck=True))
    return out


def ckey(c): return f"{c['item']}/{c['posture']}/g{c['phi_g']:.1f}" + ('/neck' if c.get('neck') else '')


# ---------------------------------------------------------------- kinematics (end_effector point, URDF-consistent)
@functools.lru_cache(maxsize=1)
def tree():
    from nominal_urdf_fk import Tree
    from capture_limits_fcl import URDF
    return Tree(str(URDF))


def pos(q, grip=.01):
    p = dict(zip(('joint1', 'joint2', 'joint3', 'joint4'), q))
    p.update(gripper_left_joint=grip, gripper_right_joint=grip, wheel_left_joint=0., wheel_right_joint=0.)
    return p


def ee_T(q):
    return tree().transform('end_effector_link', pos(q), root='base_footprint')


@functools.lru_cache(maxsize=1)
def link1_xyz():
    t = tree().transform('link1', pos([0, 0, 0, 0]), root='base_footprint'); return tuple(float(v) for v in t[:3, 3])


def ik_ee(p_base, phi):
    """end_effector_link origin target (base_footprint) + tool angle -> joints within LIM_R6, or None."""
    import arm_ik
    l1 = link1_xyz(); x, y, z = p_base[0] - l1[0], p_base[1] - l1[1], p_base[2] - l1[2]
    ax = arm_ik.SHOULDER[0]                               # joint1 axis is .012 ahead of the link1 origin
    r = math.hypot(x - ax, y)
    if r < 1e-6: return None
    k = PREREG['ee_to_pad_m']; ux, uy = (x - ax) / r, y / r
    pad = (x + k * math.cos(phi) * ux, y + k * math.cos(phi) * uy, z - k * math.sin(phi))
    j = arm_ik.ik_phi(*pad, phi)
    if j is None or not all(lo <= v <= hi for v, (lo, hi) in zip(j, arm_ik.LIM_R6)): return None
    return j


def grasp_feasible(c):
    """Item on the floor at link1 bearing 0: is there an IK solution for the grip point at phi_g? (nominal)"""
    P = PREREG; it = P['items'][c['item']]
    L = item_local(it, c['posture'], c['phi_g'], c['frac'], 0.)
    # grip point height above the floor: lowest item point must be on the floor (z=0)
    R = rot_y(c['phi_g'])                                    # gripper frame -> world (bearing 0)
    pts = (item_points(it) @ L[:3, :3].T + L[:3, 3]) @ R.T
    gz = -pts[:, 2].min()
    import arm_ik
    ax = link1_xyz()[0] + arm_ik.SHOULDER[0]; lo, hi, st = P['grasp_reach_r_m']; ok = []
    for r in np.arange(lo, hi + 1e-9, st):
        if ik_ee((ax + r, 0., gz), c['phi_g']) is not None: ok.append(round(float(r), 3))
    return dict(grip_z=round(float(gz), 4), r_ok=[min(ok), max(ok)] if ok else None, n_ok=len(ok))


# ---------------------------------------------------------------- FCL with the three lidar housings in one call
@functools.lru_cache(maxsize=1)
def lidar_blocks():
    import capture_lidar_measured as LM
    from camera_surface_audit import export_geometry
    from capture_limits_fcl import REPO as R
    out = {}
    with tempfile.TemporaryDirectory(prefix='p3-d5-') as t:
        for mm in PREREG['lidar_cases_mm']:
            p = Path(t) / f'l{int(mm)}.urdf'; LM.make_urdf(p, mm / 1000)
            text, _ = export_geometry(str(p), str(R), [0, 0, 0, 0], .01)
            blk = [b for b in text.split('\n', 1)[1].split('\n') if b]
            for i in range(0, len(blk), 2):
                if blk[i].startswith('base_scan '):
                    out[f'lidar{int(mm)}'] = blk[i].replace('base_scan', f'lidar{int(mm)}', 1) + '\n' + blk[i + 1] + '\n'
    return out


@functools.lru_cache(maxsize=None)
def _stl(path):
    from camera_mesh_audit import stl_vertices
    return stl_vertices(path)


def robot_text(q, grip):
    import camera_surface_audit as CSA
    from capture_limits_fcl import URDF, REPO as R
    orig = CSA.stl_vertices; CSA.stl_vertices = lambda p: _stl(str(p))
    try:
        text, _ = CSA.export_geometry(str(URDF), str(R), q, grip)
    finally:
        CSA.stl_vertices = orig
    n, rest = text.split('\n', 1)
    blk = rest.split('\n'); keep = []
    for i in range(0, len(blk) - 1, 2):
        if blk[i].startswith('base_scan '): continue          # replaced by the three measured housings
        keep += [blk[i], blk[i + 1]]
    return keep


FINGERS = {'gripper_left_link', 'gripper_right_link', 'end_effector_link', 'dummy_mimic_fix'}


def fcl(q, grip, extra):
    """extra: list of (name, block text). Returns min distances by category (nominal FCL)."""
    from capture_limits_fcl import BIN, ARM, relevant
    keep = robot_text(q, grip)
    blocks = ['\n'.join(keep[i:i + 2]) + '\n' for i in range(0, len(keep), 2)] + list(lidar_blocks().values()) + [b for _, b in extra]
    data = f'{len(blocks)}\n' + ''.join(blocks)
    with tempfile.TemporaryDirectory(prefix='p3-d5f-') as t:
        p = Path(t) / 'g.txt'; p.write_text(data)
        r = subprocess.run([str(BIN), str(p)], text=True, capture_output=True, timeout=120, check=True)
    cat = {}
    def put(k, d, pr):
        if k not in cat or d < cat[k][0]: cat[k] = (d, pr)
    for x in json.loads(r.stdout)['pairs']:
        a, b, d = x['a'][0], x['b'][0], x['min_distance_m']; pr = f'{a}~{b}'; s = {a, b}
        lid = [n for n in s if n.startswith('lidar')]
        bin_ = any(n.startswith('bin_') for n in s); item = 'item' in s
        if lid:
            o = (s - set(lid)) or {lid[0]}
            o = next(iter(o))
            if o in ARM or o == 'link1' or o == 'item': put(lid[0], d, pr)
            continue
        if bin_ and item: put('item_bin', d, pr); continue
        if bin_:
            o = next(iter(n for n in s if not n.startswith('bin_')), None)
            if o in ARM or o in FINGERS: put('arm_bin', d, pr)
            elif o is not None: put('body_bin', d, pr)
            continue
        if item:
            o = next(iter(s - {'item'}))
            put('item_fingers' if o in FINGERS else 'item_robot', d, pr); continue
        if relevant(a, b): put('arm', d, pr)
    return {k: dict(min_m=round(v[0], 5), pair=v[1]) for k, v in cat.items()}


# ---------------------------------------------------------------- stage: prereg
def stage_prereg(run):
    run = Path(run)
    if run.exists(): raise SystemExit('run folder exists; use a new folder')
    run.mkdir(parents=True)
    import drive_pose_contract_v2 as D2, arm_ik
    from capture_limits_fcl import URDF, BIN
    rec = dict(PREREG, prereg_sha256=prereg_sha(), written_unix=time.time(), script_sha256=sha(__file__),
               drive_contract=dict(id=D2.CONTRACT_ID, sha=D2.contract_sha(), centre=list(D2.CENTER_LOGICAL), look_theta=D2.LOOK_THETA_RAD),
               lim_r6=arm_ik.LIM_R6, urdf_sha256=sha(URDF), fcl_binary_sha256=sha(BIN),
               originals_unchanged=['f4_lidar_occlusion.py', 'f4_item_clearance.py', 'grasp_depth_gate.py',
                                    'nav_cfg/real_maps/se2_envelope_v2.py', 'se2_fixture_v2.py', 'se2_dpolicy_v1.py', 'j2i_*'],
               execution_allowed=False, operational=False)
    (run / 'prereg.json').write_text(json.dumps(rec, indent=1))
    print('prereg', rec['prereg_sha256'][:12])


# ---------------------------------------------------------------- stage: m3
def _k2(args):
    c, dx, q = args
    it = PREREG['items'][c['item']]
    T = ee_T(q) @ item_local(it, c['posture'], c['phi_g'], c['frac'], dx)
    r = fcl(q, PREREG['drop']['grip_closed'], [('item', item_block('item', it, T))])
    return ckey(c), dx, q[0], r


def _f4(args):
    """Item vs lidar scan slab over the drive_v2 look sweep (item only; arm/baseline unchanged from F4)."""
    import f4_lidar_occlusion as F
    c, qs = args
    it = PREREG['items'][c['item']]; L = item_local(it, c['posture'], c['phi_g'], c['frac'], 0.)
    sc = tree().transform('base_scan', pos(qs[0]), root='base_footprint'); zs = sc[2, 3]
    if it['kind'] == 'cyl': tri0 = F.cyl_tris(it['r'], -it['h'] / 2, it['h'] / 2)
    else: tri0 = F.box_tris(it['b'], it['a'], it['h'])
    zmin, worst = math.inf, {}
    for q in qs:
        T = ee_T(q) @ L; tri = tri0 @ T[:3, :3].T + T[:3, 3]
        zmin = min(zmin, float(tri[:, :, 2].min()))
        for mm in PREREG['lidar_cases_mm']:
            l1x = link1_xyz()[0]; centre = (l1x + mm / 1000, 0.)
            for sh in PREREG['slab_half_mm']:
                iv, _ = F.spans(tri, centre, zs - sh / 1000, zs + sh / 1000, None)
                deg, _ = F.union_deg(iv); k = f'{int(mm)}mm/{sh:g}'
                worst[k] = max(worst.get(k, 0.), deg)
    return ckey(c), dict(item_min_z=round(zmin, 4), scan_z=round(float(zs), 4), occluded_deg_max=worst)


def _e1(q):
    sys.path.insert(0, str(HERE / 'nav_cfg/real_maps'))
    import se2_envelope as V1
    from camera_surface_audit import export_geometry
    from capture_limits_fcl import URDF, REPO as R
    text, _ = export_geometry(str(URDF), str(R), q, .01)
    xy, _ = V1.parse_geometry_xy(text); E = ee_T(q); out = {}
    for c in combos():
        it = PREREG['items'][c['item']]; pts = []
        for dx in (0., -.02):
            T = E @ item_local(it, c['posture'], c['phi_g'], c['frac'], dx)
            pts += (item_points(it) @ T[:3, :3].T + T[:3, 3])[:, :2].tolist()
        out[ckey(c)] = V1.convex_hull(pts)
    return dict(arm=V1.convex_hull(xy.tolist()), items=out)


def stage_m3(run, workers=20):
    check_run(run); out = Path(run) / 'm3'; out.mkdir()
    import drive_pose_contract_v2 as D2
    c0 = list(D2.CENTER_LOGICAL); t0 = time.time(); P = PREREG
    cs = combos()
    feas = {ckey(c): grasp_feasible(c) for c in cs}
    # F4' over the whole look sweep (.05 rad)
    th = D2.LOOK_THETA_RAD; n = math.ceil(2 * th / .05)
    sweep = [[c0[0] - th + 2 * th * i / n] + c0[1:] for i in range(n + 1)]
    with ProcessPoolExecutor(workers) as ex:
        f4 = dict(ex.map(_f4, [(c, sweep) for c in cs]))
        jobs = [(c, dx, [c0[0] + o] + c0[1:]) for c in cs for dx in P['depths_m'] for o in P['k2_j1_offsets']]
        k2raw = list(ex.map(_k2, jobs, chunksize=4))
    k2 = {}
    for k, dx, j1, r in k2raw:
        rec = k2.setdefault(k, {}).setdefault(f'dx{int(round(dx * 1000))}mm', dict(item_robot=math.inf, pair=None, j1=None, item_fingers=math.inf, lidar=math.inf))
        ir = r.get('item_robot', dict(min_m=math.inf))['min_m']
        if ir < rec['item_robot']: rec.update(item_robot=ir, pair=r['item_robot']['pair'], j1=round(j1, 4))
        rec['item_fingers'] = min(rec['item_fingers'], r.get('item_fingers', dict(min_m=math.inf))['min_m'])
        rec['lidar'] = min([rec['lidar']] + [r[x]['min_m'] for x in r if x.startswith('lidar')])
    for k in k2:
        for d in k2[k].values():
            d['pass'] = bool(d['item_robot'] >= P['fcl_pass_m'] and d['lidar'] >= P['fcl_pass_m'])
            for kk in ('item_robot', 'item_fingers', 'lidar'):
                if not math.isfinite(d[kk]): d[kk] = None
    (out / 'f4p.json').write_text(json.dumps(dict(schema=SCHEMA + '_f4p', sweep_n=len(sweep), rows=f4,
        any_item_occlusion=any(v > 0 for r in f4.values() for v in r['occluded_deg_max'].values())), indent=1))
    (out / 'k2p.json').write_text(json.dumps(dict(schema=SCHEMA + '_k2p', j1_offsets=P['k2_j1_offsets'], rows=k2), indent=1))
    (out / 'grasp_feasibility.json').write_text(json.dumps(feas, indent=1))
    # E1v2'
    sys.path.insert(0, str(HERE / 'nav_cfg/real_maps'))
    import se2_envelope as V1, se2_envelope_v2 as E2
    qs = E2.samples()
    with ProcessPoolExecutor(workers) as ex:
        rows = list(ex.map(_e1, qs, chunksize=8))
    e0 = [list(map(float, p)) for p in V1.NAV2_FOOTPRINT]
    arm = [p for r in rows for p in r['arm']]
    ok_keys = [ckey(c) for c in cs if feas[ckey(c)]['r_ok']]
    per = {}
    for k in [ckey(c) for c in cs]:
        pts = [p for r in rows for p in r['items'][k]]
        per[k] = dict(grasp_feasible=k in ok_keys, x=[min(p[0] for p in pts), max(p[0] for p in pts)],
                      y=[min(p[1] for p in pts), max(p[1] for p in pts)])
    items_all = [p for r in rows for k in ok_keys for p in r['items'][k]]
    E = V1.offset_polygon(V1.convex_hull(e0 + arm + items_all), P['e1_pad_m'])
    ext = lambda Q: dict(x=[min(p[0] for p in Q), max(p[0] for p in Q)], y=[min(p[1] for p in Q), max(p[1] for p in Q)])
    prev = json.loads((REPO / 'artifacts/p3_se2_envelope_v2/envelopes_v2.json').read_text())
    env = dict(schema='p3_se2_envelope_v2p', n_poses=len(qs), pad_m=P['e1_pad_m'],
               E0=dict(poly=e0, disk_radius_m=V1.max_radius(e0)),
               E1v2p=dict(poly=E, disk_radius_m=V1.max_radius(E), extent=ext(E),
                          label="E0 + URDF arm + carried items (grasp-feasible combos, phi_g, depth 0/-.02) over drive_v2 hold corners x whole look sweep + pad"),
               E1v2_reference=dict(disk_radius_m=prev['E1v2']['disk_radius_m'], extent=prev['E1v2']['extent']),
               arm_extent=ext(arm), per_combo=per, feasible_combos=ok_keys, operational=False, elapsed_s=round(time.time() - t0, 1))
    (out / 'envelopes_v2p.json').write_text(json.dumps(env, indent=1))
    print(json.dumps(dict(feasible=len(ok_keys), of=len(cs), E1v2p_r=round(env['E1v2p']['disk_radius_m'], 4), ext=env['E1v2p']['extent'],
                          f4_any=any(v > 0 for r in f4.values() for v in r['occluded_deg_max'].values()), s=round(time.time() - t0)), indent=1))


# ---------------------------------------------------------------- D5 geometry (bin frame: origin = outer front face centre on the floor, +x into the bin)
def bin_boxes(depth=None, wall_h=None):
    b = PREREG['bin']; D = depth or b['collision_depth_m']; Hh = wall_h or b['collision_wall_h_m']; w, t = b['outer_width_m'], b['wall_m']
    return [('bin_floor', (D, w, b['floor_m']), (D / 2, 0, b['floor_m'] / 2)),
            ('bin_back', (t, w, Hh), (D - t / 2, 0, Hh / 2)),
            ('bin_left', (D, t, Hh), (D / 2, w / 2 - t / 2, Hh / 2)),
            ('bin_right', (D, t, Hh), (D / 2, -w / 2 + t / 2, Hh / 2)),
            ('bin_lip', (t, w - 2 * t, b['lip_h_m']), (t / 2, 0, b['lip_h_m'] / 2))]


def interior():
    b = PREREG['bin']; t = b['wall_m']; m = PREREG['drop']['side_margin_m']
    return (t + m, b['placement_depth_m'] - t - m, -b['outer_width_m'] / 2 + t + m, b['outer_width_m'] / 2 - t - m)


def stance(cand, **k):
    """Base pose (x, y, yaw) in the bin frame."""
    if cand in ('F', 'W'):
        psi, d, e, fx = k['psi'], k['d'], k['e'], k['front_x']
        return (-d - fx * math.cos(psi), e - fx * math.sin(psi), psi)
    psi, s, u, side = k['psi'], k['s'], k['u'], k['side']
    hw = PREREG['cand_S']['half_width_m']
    yaw = (math.pi / 2 if side == 'left' else -math.pi / 2) + psi     # left: robot faces +y, bin on its right
    return (-s - hw, u, yaw)


def to_base(pt, st):
    x, y, yaw = st; d = np.asarray(pt[:2], float) - [x, y]; c, s = math.cos(yaw), math.sin(yaw)
    return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], pt[2]])


def base_to_bin_T(st):
    x, y, yaw = st; T = np.eye(4); T[:3, :3] = rot_z(yaw); T[:3, 3] = [x, y, 0.]; return T


def item_world_pts(c, q, dx=0.):
    it = PREREG['items'][c['item']]
    T = ee_T(q) @ item_local(it, c['posture'], c['phi_g'], c['frac'], dx)
    return item_points(it) @ T[:3, :3].T + T[:3, 3], T


def place_ik(c, st, target_xy, bottom_z):
    """IK so that the item (orientation phi_g) has its footprint centre at target_xy (bin frame) and bottom at bottom_z."""
    it = PREREG['items'][c['item']]
    # item centre offset from the end effector in a frame aligned with the link1 bearing (gripper frame rotated by j1)
    L = item_local(it, c['posture'], c['phi_g'], c['frac'], 0.)
    R = rot_y(c['phi_g']); cen = R @ L[:3, 3]; pts = (item_points(it) @ L[:3, :3].T + L[:3, 3]) @ R.T
    lowest = pts[:, 2].min()
    tb = to_base((target_xy[0], target_xy[1], 0.), st)
    import arm_ik
    l1 = link1_xyz(); ax = l1[0] + arm_ik.SHOULDER[0]          # joint1 axis in base_footprint
    # the item centre is displaced radially by cen[0] from the ee: solve the ee radius so that the centre hits the target
    bx, by = tb[0] - ax, tb[1] - l1[1]; rc = math.hypot(bx, by); bear = math.atan2(by, bx)
    r_ee = rc - cen[0]; lat = cen[1]
    if r_ee <= .05 or abs(lat) > 1e-9: return None
    ee = (ax + r_ee * math.cos(bear), l1[1] + r_ee * math.sin(bear), bottom_z - lowest)
    q = ik_ee(ee, c['phi_g'])
    return q


def footprint_ok(c, q, st, z_lo=None):
    """Item points (bin frame) inside the interior xy (with margin) -> margins; and lowest z."""
    pts, _ = item_world_pts(c, q)
    Tb = base_to_bin_T(st); w = pts @ Tb[:3, :3].T + Tb[:3, 3]
    x0, x1, y0, y1 = interior()
    return dict(mx=float(min(w[:, 0].min() - x0, x1 - w[:, 0].max())), my=float(min(w[:, 1].min() - y0, y1 - w[:, 1].max())),
                zmin=float(w[:, 2].min()), xmin=float(w[:, 0].min()), xmax=float(w[:, 0].max()),
                ymin=float(w[:, 1].min()), ymax=float(w[:, 1].max()))


def joint_path(qa, qb, step):
    n = max(1, math.ceil(max(abs(a - b) for a, b in zip(qa, qb)) / step))
    return [[a + (b - a) * i / n for a, b in zip(qa, qb)] for i in range(n + 1)]


def drop_sequence(c, cand, st, x_c, y_c):
    """run2 'direct' sequence. Returns (ok, reason, dict(seq=[(phase, q, grip, item_T or None, released_T or None)], ...))."""
    P = PREREG; dr = P['drop']; b = P['bin']; it = P['items'][c['item']]
    z_rel = b['floor_m'] + dr['release_above_floor_m']
    z_pass = b['lip_h_m'] + dr['lip_clear_m'] if cand != 'W' else b['collision_wall_h_m'] + dr['w_top_clear_m']
    q_in = place_ik(c, st, (x_c, y_c), z_pass)
    if q_in is None: return False, 'ik_in', None
    import drive_pose_contract_v2 as D2
    c0 = list(D2.CENTER_LOGICAL); js = dr['joint_step_max_rad']
    L = item_local(it, c['posture'], c['phi_g'], c['frac'], 0.)
    seq = [('to_in', q, dr['grip_closed'], ee_T(q) @ L, None) for q in joint_path(c0, q_in, js)]
    prev = q_in
    if cand == 'W':
        q_low = q_in
    else:
        n = max(1, math.ceil((z_pass - z_rel) / dr['cart_step_m']))
        for i in range(1, n + 1):
            q = place_ik(c, st, (x_c, y_c), z_pass + (z_rel - z_pass) * i / n)
            if q is None: return False, 'ik_lower', None
            if max(abs(a - bb) for a, bb in zip(q, prev)) > js: return False, 'joint_jump_lower', None
            seq.append(('lower', q, dr['grip_closed'], ee_T(q) @ L, None)); prev = q
        q_low = prev
    fo = footprint_ok(c, q_low, st)
    if fo['mx'] < -1e-9 or fo['my'] < -1e-9: return False, 'footprint', None
    T_rel = ee_T(q_low) @ L
    for g in dr['grip_open']:
        seq.append(('open', q_low, g, T_rel, None))
    # released item rests on the floor (drops release_above_floor straight down; W: falls to the floor too)
    T_rest = T_rel.copy(); Tb = base_to_bin_T(st)
    lowest = float(((item_points(it) @ T_rel[:3, :3].T + T_rel[:3, 3]) @ Tb[:3, :3].T + Tb[:3, 3])[:, 2].min())
    T_rest[2, 3] -= lowest - b['floor_m']
    go = dr['grip_open'][-1]; ee0 = ee_T(q_low)[:3, 3]; lift = (z_pass - z_rel) if cand != 'W' else 0.
    n = max(1, math.ceil(lift / dr['cart_step_m'])) if lift > 0 else 0
    for i in range(1, n + 1):
        q = ik_ee(ee0 + [0, 0, lift * i / n], c['phi_g'])
        if q is None: return False, 'ik_lift', None
        if max(abs(a - bb) for a, bb in zip(q, prev)) > js: return False, 'joint_jump_lift', None
        seq.append(('lift', q, go, None, T_rest)); prev = q
    seq += [('to_drive', q, go, None, T_rest) for q in joint_path(prev, c0, js)[1:]]
    return True, 'ok', dict(seq=seq, q_in=q_in, q_low=q_low, footprint=fo)


def cand_grid(cand):
    P = PREREG
    if cand in ('F', 'W'):
        g = P['cand_' + cand]; lo, hi, st = g['d_m']
        for fx in g['front_x_cases']:
            for d in np.round(np.arange(lo, hi + 1e-9, st), 3):
                for psi in g['psi']:
                    for e in g['e_m']:
                        yield dict(front_x=fx, d=float(d), psi=psi, e=e)
    else:
        g = P['cand_S']; lo, hi, st = g['s_m']; ulo, uhi, ust = g['u_m']
        for side in g['sides']:
            for s in np.round(np.arange(lo, hi + 1e-9, st), 3):
                for u in np.round(np.arange(ulo, uhi + 1e-9, ust), 3):
                    for psi in g['psi']:
                        yield dict(side=side, s=float(s), u=float(u), psi=psi)


def x_targets(c):
    x0, x1, _, _ = interior()
    return [round(float(v), 3) for v in np.arange(x0, x1 + 1e-9, .01)]


def _ik_job(args):
    """Footprint margin at the release pose (cheap) for every prereg (x_c, y_c); full sequence in descending margin
    order until the first success = best margin (search order only; parameters as pre-registered)."""
    c, cand, k = args
    st = stance(cand, **k); reasons = {}; cands = []
    dr = PREREG['drop']; b = PREREG['bin']
    z_rel = b['floor_m'] + dr['release_above_floor_m'] if cand != 'W' else b['collision_wall_h_m'] + dr['w_top_clear_m']
    for y_c in dr['target_y_m']:
        for x_c in x_targets(c):
            q = place_ik(c, st, (x_c, y_c), z_rel)
            if q is None: reasons['ik_low_pre'] = reasons.get('ik_low_pre', 0) + 1; continue
            f = footprint_ok(c, q, st); m = min(f['mx'], f['my'])
            if m < -1e-9: reasons['footprint_pre'] = reasons.get('footprint_pre', 0) + 1; continue
            cands.append((m, x_c, y_c))
    cands.sort(reverse=True); best = None
    for m, x_c, y_c in cands:
        ok, why, res = drop_sequence(c, cand, st, x_c, y_c)
        reasons[why] = reasons.get(why, 0) + 1
        if ok:
            best = dict(x_c=x_c, y_c=y_c, margin=round(m, 4), n_release_ok=len(cands)); break
    return ckey(c), cand, k, best, reasons


def stage_ik(run, workers=22):
    check_run(run); out = Path(run) / 'd5'; out.mkdir(exist_ok=True)
    feas = json.loads((Path(run) / 'm3/grasp_feasibility.json').read_text())
    cs = [c for c in combos() if feas[ckey(c)]['r_ok']]
    t0 = time.time(); rows = []
    jobs = [(c, cand, k) for cand in ('F', 'S', 'W') for c in cs for k in cand_grid(cand)]
    with ProcessPoolExecutor(workers) as ex:
        for r in ex.map(_ik_job, jobs, chunksize=16):
            rows.append(dict(combo=r[0], cand=r[1], stance=r[2], best=r[3], reasons=r[4]))
    summ = {}
    for r in rows:
        k = f"{r['cand']}|{r['combo']}" + (f"|front{r['stance']['front_x']}" if 'front_x' in r['stance'] else f"|{r['stance']['side']}")
        s = summ.setdefault(k, dict(n=0, ok=0, nominal_ok=[], reasons={}))
        s['n'] += 1
        if r['best']:
            s['ok'] += 1
            st = r['stance']
            if st['psi'] == 0. and st.get('e', 0.) == 0.:
                s['nominal_ok'].append(st.get('d', None) if 'd' in st else [st['s'], st['u']])
        for kk, v in r['reasons'].items(): s['reasons'][kk] = s['reasons'].get(kk, 0) + v
    (out / 'ik.json').write_text(json.dumps(dict(schema=SCHEMA + '_ik', script_sha256=sha(__file__), n_jobs=len(jobs), summary=summ, rows=rows,
                                                elapsed_s=round(time.time() - t0, 1)), indent=1))
    print(json.dumps({k: dict(ok=v['ok'], n=v['n'], nominal=v['nominal_ok'][:30]) for k, v in summ.items() if v['ok']}, indent=0)[:6000])
    print('elapsed', round(time.time() - t0))


# ---------------------------------------------------------------- stage: fcl
def _fcl_job(args):
    c, cand, k, x_c, y_c = args
    st = stance(cand, **k)
    ok, why, res = drop_sequence(c, cand, st, x_c, y_c)
    if not ok: return dict(combo=ckey(c), cand=cand, stance=k, ok=False, reason=why)
    it = PREREG['items'][c['item']]
    Tbin_in_base = np.linalg.inv(base_to_bin_T(st))
    bins = []
    for name, size, cen in bin_boxes():
        T = np.eye(4); T[:3, 3] = cen; T = Tbin_in_base @ T
        bins.append((name, box_block(name, size, T)))
    worst = {}; per_phase = {}
    for ph, q, grip, T_item, T_rest in res['seq']:
        extra = list(bins)
        if T_item is not None: extra.append(('item', item_block('item', it, T_item)))
        if T_rest is not None: extra.append(('item', item_block('item', it, T_rest)))
        r = fcl(q, grip, extra)
        for kk, v in r.items():
            if ph == 'open' and kk == 'item_fingers': continue
            if T_rest is not None and kk == 'item_bin': continue          # resting item touches the floor by design
            if T_rest is not None and kk == 'item_fingers': kk = 'released_item_fingers'
            if kk not in worst or v['min_m'] < worst[kk]['min_m']: worst[kk] = dict(v, phase=ph)
            pp = per_phase.setdefault(ph, {})
            if kk not in pp or v['min_m'] < pp[kk]: pp[kk] = v['min_m']
    crit = {kk: v for kk, v in worst.items() if kk not in ('item_fingers', 'body_bin', 'released_item_fingers')}
    rf = worst.get('released_item_fingers')
    passed = all(v['min_m'] >= PREREG['fcl_pass_m'] for v in crit.values()) and (rf is None or rf['min_m'] >= PREREG['drop']['retract_finger_item_min_m'])
    # release check: item-fingers at the open phase and tip margin
    fo = res['footprint']
    tip = None
    if c['posture'] == 'standing':
        w = 2 * it['r'] if it['kind'] == 'cyl' else min(it['a'], it['b'])
        tip = dict(h_over_w=round(it['h'] / w, 2), fall_m=PREREG['drop']['release_above_floor_m'],
                   static_tip_angle_deg=round(math.degrees(math.atan2(w / 2, it['h'] / 2)), 1))
    return dict(combo=ckey(c), cand=cand, stance=k, x_c=x_c, y_c=y_c, ok=True, passed=passed, worst=worst, per_phase=per_phase,
                n_samples=len(res['seq']), footprint={kk: round(v, 4) for kk, v in fo.items()}, tip=tip, q_low=[round(v, 4) for v in res['q_low']])


def stage_fcl(run, workers=22):
    check_run(run); d5 = Path(run) / 'd5'
    ik = json.loads((d5 / 'ik.json').read_text())
    feas = json.loads((Path(run) / 'm3/grasp_feasibility.json').read_text())
    cmap = {ckey(c): c for c in combos() if feas[ckey(c)]['r_ok']}
    jobs, plan = [], {}
    for r in ik['rows']:
        if not r['best']: continue
        st = r['stance']; key = (r['cand'], r['combo'], st.get('front_x', st.get('side')))
        plan.setdefault(key, []).append(r)
    for key, rs in plan.items():
        cand = key[0]
        nom = [r for r in rs if r['stance']['psi'] == 0. and r['stance'].get('e', 0.) == 0.]
        if cand == 'S':
            # per s keep the u with the best margin
            bys = {}
            for r in nom:
                s = r['stance']['s']
                if s not in bys or r['best']['margin'] > bys[s]['best']['margin']: bys[s] = r
            nom = list(bys.values())
            sel = [r for r in nom if round(r['stance']['s'] * 100) % 2 == 0]
        else:
            sel = [r for r in nom if round(r['stance']['d'] * 100) % 2 == 0]
        for r in sel:
            jobs.append((cmap[r['combo']], cand, r['stance'], r['best']['x_c'], r['best']['y_c']))
    t0 = time.time()
    with ProcessPoolExecutor(workers) as ex:
        rows = list(ex.map(_fcl_job, jobs))
    # robustness corners at the best nominal stance per key
    corner_jobs = []
    for key, rs in plan.items():
        cand = key[0]
        cands = [x for x in rows if x['ok'] and x.get('passed') and x['cand'] == cand and x['combo'] == key[1]
                 and x['stance'].get('front_x', x['stance'].get('side')) == key[2]]
        if not cands: continue
        best = max(cands, key=lambda x: min(v['min_m'] for kk, v in x['worst'].items() if kk not in ('item_fingers', 'body_bin', 'released_item_fingers')))
        b = best['stance']
        for psi in (-.20, .20):
            for e in ((-.06, .06) if cand != 'S' else (None,)):
                k = dict(b, psi=psi) if e is None else dict(b, psi=psi, e=e)
                ok = [r for r in rs if r['stance'] == k]
                if ok: corner_jobs.append((cmap[key[1]], cand, k, ok[0]['best']['x_c'], ok[0]['best']['y_c']))
                else: corner_jobs.append(None)
    cj = [j for j in corner_jobs if j]
    with ProcessPoolExecutor(workers) as ex:
        crow = list(ex.map(_fcl_job, cj))
    summ = {}
    for r in rows:
        k = f"{r['cand']}|{r['combo']}|{r['stance'].get('front_x', r['stance'].get('side'))}"
        s = summ.setdefault(k, dict(n=0, passed=[], failed=[]))
        s['n'] += 1
        v = r['stance'].get('d', r['stance'].get('s'))
        (s['passed'] if r.get('passed') else s['failed']).append(v)
    (d5 / 'fcl.json').write_text(json.dumps(dict(schema=SCHEMA + '_fcl', script_sha256=sha(__file__), n_jobs=len(jobs), summary=summ, rows=rows,
        corners=crow, corners_missing_ik=sum(j is None for j in corner_jobs), elapsed_s=round(time.time() - t0, 1)), indent=1))
    print(json.dumps(summ, indent=0)[:6000]); print('corners', sum(r.get('passed', False) for r in crow), '/', len(crow), 'elapsed', round(time.time() - t0))


# ---------------------------------------------------------------- stage: tag
def _seg_hits_box(p0, p1, cen, size, eps=1e-4):
    lo = np.asarray(cen) - np.asarray(size) / 2 + eps; hi = np.asarray(cen) + np.asarray(size) / 2 - eps
    d = p1 - p0; t0, t1 = 0., 1.
    for i in range(3):
        if abs(d[i]) < 1e-12:
            if p0[i] < lo[i] or p0[i] > hi[i]: return False
        else:
            a, b = (lo[i] - p0[i]) / d[i], (hi[i] - p0[i]) / d[i]
            a, b = min(a, b), max(a, b); t0, t1 = max(t0, a), min(t1, b)
            if t0 > t1: return False
    return t1 > 1e-3 and t0 < 1 - 1e-3


def _tag_job(args):
    cand, k, combo_key, xy = args
    sys.path.insert(0, str(HERE))
    import drive_pose_v2_search as V1, drive_pose_contract_v2 as D2
    M = V1.model(); b = PREREG['bin']; st = stance(cand, **k)
    Tb = base_to_bin_T(st); Bb = np.linalg.inv(Tb)          # Tb: base -> bin, Bb: bin -> base (frame fix 2026-12-06)
    c0 = list(D2.CENTER_LOGICAL); poses = {'centre': c0, 'look+': [c0[0] + D2.LOOK_THETA_RAD] + c0[1:], 'look-': [c0[0] - D2.LOOK_THETA_RAD] + c0[1:]}
    res = {}
    for depth in b['outer_depth_m']:
        s = b['tag']['size_m'] / 2; xb = depth - b['wall_m'] - 1e-3; zc = b['tag']['centre_h_m']
        corners = np.array([[xb, sy * s, zc + sz * s] for sy in (-1, 1) for sz in (-1, 1)])
        cw = corners @ Bb[:3, :3].T + Bb[:3, 3]
        walls = [(cen, size) for n, size, cen in bin_boxes(depth=depth) if n != 'bin_back']
        for pn, q in poses.items():
            T = M.cam(q); m = M.mask(q, T); u, v, z = V1.project(T, M.K, cw)
            inimg = bool((z > .01).all() and (u >= V1.INSET).all() and (u <= V1.W - V1.INSET).all() and (v >= V1.INSET).all() and (v <= V1.H - V1.INSET).all())
            selfocc = inimg and bool(any(m[int(vv), int(uu)] for uu, vv in zip(u, v)))
            camb = Tb @ np.r_[T[:3, 3], 1]
            blocked = any(_seg_hits_box(camb[:3], corner, cen, size) for corner in corners for cen, size in walls)
            n_w = (Bb[:3, :3] @ np.array([-1., 0, 0])); vdir = T[:3, 3] - cw.mean(0); vdir /= np.linalg.norm(vdir)
            inc = math.degrees(math.acos(max(-1., min(1., float(n_w @ vdir)))))
            px = float(np.ptp(u)) if inimg else None
            res[f'd{depth}/{pn}'] = dict(in_image=inimg, self_occluded=selfocc, wall_blocked=blocked,
                                         ok=bool(inimg and not selfocc and not blocked), dist_m=round(float(np.linalg.norm(T[:3, 3] - cw.mean(0))), 3),
                                         incidence_deg=round(inc, 1), tag_px=None if px is None else round(px, 1))
        # floor target footprint visibility (corners of the placed item footprint, on the bin floor)
    fl = {}
    if xy:
        x0, x1, y0, y1 = xy
        pts = np.array([[x, y, b['floor_m']] for x in (x0, x1) for y in (y0, y1)]); pw = pts @ Bb[:3, :3].T + Bb[:3, 3]
        for pn, q in poses.items():
            T = M.cam(q); m = M.mask(q, T); u, v, z = V1.project(T, M.K, pw)
            inimg = bool((z > .01).all() and (u >= V1.INSET).all() and (u <= V1.W - V1.INSET).all() and (v >= V1.INSET).all() and (v <= V1.H - V1.INSET).all())
            camb = Tb @ np.r_[T[:3, 3], 1]
            blocked = any(_seg_hits_box(camb[:3], p, cen, size) for p in pts for n, size, cen in bin_boxes() if n != 'bin_floor')
            selfocc = inimg and bool(any(m[int(vv), int(uu)] for uu, vv in zip(u, v)))
            fl[pn] = dict(in_image=inimg, wall_blocked=blocked, self_occluded=selfocc, ok=bool(inimg and not blocked and not selfocc))
    return dict(cand=cand, stance=k, combo=combo_key, tag=res, floor=fl,
                tag_ok_any=any(v['ok'] for v in res.values()), tag_ok_both_depths=all(any(v['ok'] for kk, v in res.items() if kk.startswith(f'd{d}/')) for d in b['outer_depth_m']),
                floor_ok_any=any(v['ok'] for v in fl.values()) if fl else None)


def stage_tag(run, workers=16):
    check_run(run); d5 = Path(run) / 'd5'
    f = json.loads((d5 / 'fcl.json').read_text())
    jobs = [(r['cand'], r['stance'], r['combo'], (r['footprint']['xmin'], r['footprint']['xmax'], r['footprint']['ymin'], r['footprint']['ymax']))
            for r in f['rows'] if r.get('passed')]
    t0 = time.time()
    with ProcessPoolExecutor(workers) as ex:
        rows = list(ex.map(_tag_job, jobs))
    summ = {}
    for r in rows:
        k = f"{r['cand']}|{r['combo']}|{r['stance'].get('front_x', r['stance'].get('side'))}"
        s = summ.setdefault(k, dict(n=0, tag_both=0, tag_any=0, floor=0, all_ok=[]))
        s['n'] += 1; s['tag_both'] += r['tag_ok_both_depths']; s['tag_any'] += r['tag_ok_any']; s['floor'] += bool(r['floor_ok_any'])
        if r['tag_ok_both_depths'] and r['floor_ok_any']: s['all_ok'].append(r['stance'].get('d', r['stance'].get('s')))
    (d5 / 'tag.json').write_text(json.dumps(dict(schema=SCHEMA + '_tag', script_sha256=sha(__file__), rule=PREREG['tag_rule'], summary=summ, rows=rows,
                                                elapsed_s=round(time.time() - t0, 1)), indent=1))
    print(json.dumps(summ, indent=0)[:5000])


# ---------------------------------------------------------------- stage: look
def _look_fcl(q): return q[0], fcl(q, .01, [])


def stage_look(run, workers=22):
    check_run(run); out = Path(run) / 'look'; out.mkdir()
    import drive_pose_contract_v2 as D2, drive_pose_v2_search as V1
    L = PREREG['look']; c0 = list(D2.CENTER_LOGICAL); lo, hi = L['j1_range']
    n = math.ceil((hi - lo) / L['step_max']); qs = [[lo + (hi - lo) * i / n] + c0[1:] for i in range(n + 1)]
    t0 = time.time()
    with ProcessPoolExecutor(workers) as ex:
        rows = list(ex.map(_look_fcl, qs))
    M = V1.model(); X, Y = np.meshgrid(M.xs, M.ys, indexing='ij'); tgt = V1.sweep_targets(M.xs, M.ys, V1.PREREG)
    (bx0, bx1), (_, by1) = V1.PREREG['body_rect_m']; body = (X >= bx0) & (X <= bx1) & (np.abs(Y) <= by1)
    u = np.zeros_like(tgt); vis_per = []
    for q in qs:
        v = M.visible(q)[0]; u |= v; vis_per.append(int((v & tgt).sum()))
    rear = {}
    for dlen in L['rear_strips_m']:
        R = (X <= bx0) & (X >= bx0 - dlen) & (np.abs(Y) <= L['rear_half_width_m'])
        miss = R & ~u
        rear[f'{dlen}'] = dict(seen=int((u & R).sum()), n=int(R.sum()),
                               unseen=[[round(float(X[i, j]), 3), round(float(Y[i, j]), 3)] for i, j in zip(*np.nonzero(miss))])
    miss = tgt & ~u & ~body
    crit = lambda r: min(v['min_m'] for kk, v in r.items() if kk in ('arm',) or kk.startswith('lidar'))
    worst = min(rows, key=lambda x: crit(x[1]))
    summ = dict(n=len(qs), step=round((hi - lo) / n, 4), j1_range=[lo, hi],
                arm_min_m=min(r['arm']['min_m'] for _, r in rows),
                lidar_min_m={k: min(r[k]['min_m'] for _, r in rows if k in r) for k in ('lidar75', 'lidar83', 'lidar91')},
                worst_j1=round(worst[0], 4), worst=worst[1],
                rotation_disk=dict(targets=int(tgt.sum()), unseen_excl_body=int(miss.sum())), rear=rear)
    summ['fcl_pass'] = bool(summ['arm_min_m'] >= PREREG['fcl_pass_m'] and all(v >= PREREG['fcl_pass_m'] for v in summ['lidar_min_m'].values()))
    fails = [dict(j1=round(j1, 4), **{k: v['min_m'] for k, v in r.items() if k == 'arm' or k.startswith('lidar')}) for j1, r in rows if crit(r) < PREREG['fcl_pass_m']]
    (out / 'look.json').write_text(json.dumps(dict(schema=SCHEMA + '_look', script_sha256=sha(__file__), summary=summ, fails=fails,
        samples=[dict(j1=round(j1, 4), **{k: v['min_m'] for k, v in r.items()}) for j1, r in rows], disk_seen_per_pose=vis_per,
        rules=dict(rear_max_age_s=L['rear_max_age_s'], reverse_max=L['reverse_max'], carrying=L['carrying']),
        limitations=['empty gripper only (Lv3 M2 d); cable wrap, rotation speed and frame count unmeasured',
                     'nominal URDF + nominal camera model; floor flat'], elapsed_s=round(time.time() - t0, 1)), indent=1))
    print(json.dumps(dict(summ, worst=None), indent=1)); print('fails', len(fails))


if __name__ == '__main__':
    run, stage = sys.argv[1], sys.argv[2]
    dict(prereg=stage_prereg, m3=stage_m3, ik=stage_ik, fcl=stage_fcl, tag=stage_tag, look=stage_look)[stage](run)
