#!/usr/bin/env python3
"""run7 (Lv3 L3-43 Q1 + Q2, Z1~Z5): chocoemong190_50y LYING, grasp tool angle g in {.86, .90, .94, .98}, the whole
D5 chain recomputed per g (no interpolation from g .8 / 1.0). Calculation only, operational=False.
This is the RULE FILE of run7: its SHA and every input SHA go into RUN7/prereg.json before any stage. Editing this file
or an input after the prereg closes run7 (new folder). run3~run6 files and all v1/v2/v3 scripts are imported only.

User decision 2026-12-06: chocoemong stays in the task (standing -> Q5 push-over, lying -> this chain); no exclusion.

Stages (python3 d5_drop_contract_run7.py STAGE RUN7 [...]); each refuses to overwrite its output:
  prereg RUN7               write prereg.json (rule + input SHAs)
  m3     RUN7  -> m3.json   Z1: grasp window, F4' (item vs lidar slab, drive_v2 look sweep), K2' (dx 0/-.005/-.01,
                            drive_v2 j1 centre +-1.0 step .05), E1v2' containment (item hull over the se2_envelope_v2
                            hold/look samples, dx 0/-.02 = run3 m3 rule) inside run3 E1v2p with inward distance >= pad
  z2     RUN7  -> z2.json   Z2: per r in the grasp window: drive_v2 -> pre-grasp (ee +.06 above, open .019) ->
                            vertical descent (.005) -> grasp -> close -> vertical lift .06 -> drive_v2, item + floor FCL
  q2     RUN7  -> q2.json   Q2: q5 rested pose vs the lying grasp section; yaw tolerance; re-approach geometry
  ik     RUN7  -> ik.json   D5 F: C2.solve over C2.grid('F') (run3 rule, tutor bin)
  fcl    RUN7  -> fcl.json  nominal every .02 d + psi/e corners + J3 tolerance (C2.fcl_eval / C2._tol_job)
  look   RUN7  -> look.json run5 rule (tag/floor/stage1 with item mask, look pose order, swing FCL)
  robust RUN7  -> robust.json run6 rule (J3 levels, 8 points, drop + look re-pick) for every look-ok nominal row
  path   RUN7  -> path.json run4 bin_aligned lattice (d5_drop_path_v3.job), rules 'base' (= run5 strict) and
                            'robust' (+ run6 robust tol not None at both neighbours); nominal + 26 perturbed, separate
  verdict RUN7 -> verdict.json (pre-stated rule VERDICT below)
"""
import hashlib, json, math, sys, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE / 'nav_cfg/real_maps'))
import d5_drop_contract_v2 as C2          # replaces C1.PREREG in memory with the run3 (tutor bin) values
C1 = C2.C1
import d5_drop_look_v1 as L5
import d5_drop_look_robust_v1 as R6
import drive_pose_contract_v2 as D2
import q5_push_v1 as Q5

ITEM = 'chocoemong190_50y'
G = [.86, .90, .94, .98]
K2_DX = [0., -.005, -.01]
K2_J1 = [round(-1.0 + .05 * i, 2) for i in range(41)]
Z2_PRE_M, Z2_STEP_M, Z2_LIFT_M = .06, .005, .06      # .005: keeps every joint step <= .05 rad (.01 gave ~.06)
GRIP_OPEN, GRIP_CLOSED = .019, .01        # URDF gripper_left_joint upper .019 (B4 real opening unmeasured)
PASS, CONTACT_MIN, ITEM_FLOOR_LIFT_MIN = .01, .003, .005
PERCEPTION_BOUND = .010                   # L3-23 synthetic upper bound (not a real measurement, L3-38)
GRIP_LOWER = -.010                        # URDF gripper_left_joint lower (fully closed)
REF_G = [.80] + G                         # reference: the current g .80 route re-checked with the Z2 grasp-time gates
REF_DZ = [0., .0025, .005, .0075, .01, .0125, .015]   # reference: grip point raised by dz (item stays on the floor)
RUN = dict(run3=REPO / 'artifacts/d5_drop_contract_v1_run3', run4=REPO / 'artifacts/d5_drop_contract_v1_run4',
           run5=REPO / 'artifacts/d5_drop_contract_v1_run5', run6=REPO / 'artifacts/d5_drop_contract_v1_run6',
           q5=REPO / 'artifacts/q5_push_v1')
RULE = dict(
    schema='d5_drop_contract_run7_rule', source='Lv3 L3-43 Q1 (Z1~Z5) + Q2; user 2026-12-06 chocoemong kept in the task',
    item=ITEM, posture='lying', g=G, depth_dx_m=K2_DX, k2_j1_offsets=K2_J1, fcl_pass_m=PASS,
    z1=dict(f4='C1._f4 over drive_v2 centre j1 +-LOOK_THETA step .05 (run3 m3 rule); pass = 0 deg occlusion for every lidar case/slab',
            k2='C1._k2 at every (dx, j1 offset); pass(dx) = item_robot >= .01 and lidar >= .01 at all 41 offsets',
            e1='item points (dx 0/-.02) over se2_envelope_v2.samples() inside run3 E1v2p poly with inward distance >= pad .01; '
               'fail -> run4/run5 path results not usable for that g (recorded as failure)'),
    z2=dict(pre_m=Z2_PRE_M, step_m=Z2_STEP_M, lift_m=Z2_LIFT_M, grip_open=GRIP_OPEN, grip_closed=GRIP_CLOSED,
            gates='approach/descent (open): arm, lidarNN, arm_floor, item_robot >= .01; finger_floor, item_fingers >= .003; '
                  'grasp pose (open): finger_floor, item_fingers >= .003; lift/return (closed, item attached): arm, lidarNN, '
                  'arm_floor, item_robot >= .01, finger_floor >= .003, item_floor >= .005 (lift samples after the grasp); '
                  'closed-grip item_fingers is model penetration (box vs closed fingers), not gated',
            b4='nominal URDF opening .019, real B4 unmeasured',
            contact='per finger: points of the URDF collision mesh whose (vertical, long-axis) position overlaps the item '
                    'side; closing travel to first contact = min(|y| - a/2) over them (grip at contact = .019 - travel, must '
                    'be >= URDF lower -.01); patch = overlapping points within first contact + .002 (world z span, count)',
            reference=dict(g=REF_G, dz=REF_DZ, scope='grasp pose only (IK, finger_floor open, lateral open, contact patch); '
                           'REFERENCE ONLY: not in the verdict, a raised grip changes the carried-item model (K2/E1/D5) and '
                           'needs its own Lv3-approved run')),
    z3=dict(rule='radial half-width of the contiguous Z2-passing r window (grid .005) AND lateral finger clearance at the '
                 'grasp pose (open .019) must both be > .010 (strict; equal is not a candidate) -> "candidate if measured" '
                 '(runtime HOLD fail-closed until u_bias/u_ext/u_arm/grip depth are measured); lateral added from L3-37 R5'),
    z4='K2 depth 0/5/10 mm reported; candidate needs dx 0 and -.005 to pass (criterion 5 mm fixed here)',
    q2='q5 scan.json passing rows: rested pose (item_T alpha pi/2) height vs the lying section, long axis vs bearing '
       '(j1 only changes the bearing), yaw tolerance delta_max from the lateral clearance, two re-approach base poses '
       '(along the long axis, item at r mid of the window, facing it), body rect + .02 vs item footprint',
    d5='run3 rules via C2 (ik grid F both front cases, fcl nominal .02 + corners + J3), run5 look rule (item mask), run6 '
       'robust rule (levels R6.LEVELS), run4 bin_aligned lattice; maps from run4 prereg; env = run3 E1v2p (only if Z1 e1 passes)',
    verdict='per g: "candidate if measured" iff Z1 (f4 0, e1 inside, k2 dx 0 and -.005), Z2 window non-empty, Z3 both '
            '> .010, and robust strict nominal states > 0 in at least one map; else "no execution evidence (nominal)" with '
            'the failing items listed. Q2 result is reported with it (re-approach requirement is a separate design).',
    operational=False)


def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def combo(g): return dict(item=ITEM, posture='lying', phi_g=float(g), frac=C2.PREREG['standing_frac'])


def gkey(g): return f'{ITEM}/lying/g{g:.2f}'


def g_of(key): return float(key.split('/')[2][1:])


def AX(): return Q5.AX()


def input_files():
    import se2_envelope_v2 as E2, se2_fixture_v2 as F, se2_dpolicy_v1 as D, d5_drop_path_v3 as P3, drive_pose_v2_search as V1, arm_ik
    from capture_limits_fcl import URDF, BIN
    R = RUN
    f = {'run3/prereg.json': R['run3'] / 'prereg.json', 'run3/m3/envelopes_v2p.json': R['run3'] / 'm3/envelopes_v2p.json',
         'run3/d5/fcl.json': R['run3'] / 'd5/fcl.json', 'run4/prereg.json': R['run4'] / 'prereg.json', 'run4/path/path.json': R['run4'] / 'path/path.json',
         'run5/prereg.json': R['run5'] / 'prereg.json', 'run5/look/look.json': R['run5'] / 'look/look.json', 'run5/path/path.json': R['run5'] / 'path/path.json',
         'run6/prereg.json': R['run6'] / 'prereg.json', 'run6/robust.json': R['run6'] / 'robust.json',
         'q5/prereg.json': R['q5'] / 'prereg.json', 'q5/scan.json': R['q5'] / 'scan.json',
         'd5_drop_contract_v1': C1.__file__, 'd5_drop_contract_v2': C2.__file__, 'd5_drop_look_v1': L5.__file__,
         'd5_drop_look_robust_v1': R6.__file__, 'q5_push_v1': Q5.__file__, 'd5_drop_path_v3': P3.__file__, 'd5_drop_path_v2': P3.P2.__file__,
         'se2_envelope_v2': E2.__file__, 'se2_fixture_v2': F.__file__, 'se2_dpolicy_v1': D.__file__, 'layout': F.LAYOUT_PATH,
         'drive_pose_contract_v2': D2.__file__, 'drive_pose_v2_search': V1.__file__, 'arm_ik': arm_ik.__file__, 'urdf': URDF, 'fcl_binary': BIN}
    maps = Path(json.loads((R['run4'] / 'prereg.json').read_text())['maps_dir'])
    import yaml
    for L in 'ABC':
        y = maps / f'p3_{L}.yaml'; f[f'map_{L}.yaml'] = y; f[f'map_{L}.image'] = maps / yaml.safe_load(y.read_text())['image']
    return {k: str(Path(v).resolve()) for k, v in f.items()}, str(maps.resolve())


def prereg(run):
    run = Path(run); run.mkdir(parents=True, exist_ok=True); p = run / 'prereg.json'
    if p.exists(): raise SystemExit('prereg.json exists (new folder for changes)')
    files, maps = input_files()
    doc = dict(schema='d5_drop_contract_run7_prereg', rule=RULE, rule_file=str(Path(__file__).resolve()), rule_sha256=sha(__file__),
               c2_prereg_sha256=C2.prereg_sha(), maps_dir=maps, inputs={k: dict(path=v, sha256=sha(v)) for k, v in files.items()},
               execution_allowed=False, operational=False, written_unix=time.time())
    p.write_text(json.dumps(doc, indent=1)); print(p, sha(p))


def check(run):
    run = Path(run).resolve(); pre = json.loads((run / 'prereg.json').read_text())
    if pre['rule_sha256'] != sha(__file__): raise SystemExit('rule file changed after prereg: close run7, open a new run')
    if pre['c2_prereg_sha256'] != C2.prereg_sha(): raise SystemExit('C2 PREREG changed')
    for k, v in pre['inputs'].items():
        if sha(v['path']) != v['sha256']: raise SystemExit(f'input {k} changed after prereg')
    return run, pre


def out_path(run, name):
    p = run / name
    if p.exists(): raise SystemExit(f'{p} exists (stages never overwrite)')
    return p


# ---------------------------------------------------------------- FCL with item/floor categories (C1.fcl blocks, finer split)
def fcl7(q, grip, item_T=None):
    from capture_limits_fcl import BIN, ARM, relevant
    import subprocess, tempfile
    it = C1.PREREG['items'][ITEM]
    keep = C1.robot_text(q, grip)
    blocks = ['\n'.join(keep[i:i + 2]) + '\n' for i in range(0, len(keep), 2)] + list(C1.lidar_blocks().values()) + [Q5.floor_block()[1]]
    if item_T is not None: blocks.append(C1.item_block('item', it, item_T))
    with tempfile.TemporaryDirectory(prefix='p3-r7-') as t:
        p = Path(t) / 'g.txt'; p.write_text(f'{len(blocks)}\n' + ''.join(blocks))
        r = subprocess.run([str(BIN), str(p)], text=True, capture_output=True, timeout=120, check=True)
    cat = {}
    def put(k, d, pr):
        if k not in cat or d < cat[k][0]: cat[k] = (d, pr)
    for x in json.loads(r.stdout)['pairs']:
        a, b, d = x['a'][0], x['b'][0], x['min_distance_m']; s = {a, b}; pr = f'{a}~{b}'
        lid = [n for n in s if n.startswith('lidar')]
        if lid:
            o = next(iter((s - set(lid)) or {lid[0]}))
            if o in ARM or o in ('link1', 'item'): put(lid[0], d, pr)
            continue
        fl = 'bin_floorplane' in s
        if fl and 'item' in s: put('item_floor', d, pr); continue
        if fl:
            o = next(iter(s - {'bin_floorplane'}))
            if o in C1.FINGERS: put('finger_floor', d, pr)
            elif o in ARM: put('arm_floor', d, pr)
            continue
        if 'item' in s:
            o = next(iter(s - {'item'})); put('item_fingers' if o in C1.FINGERS else 'item_robot', d, pr); continue
        if relevant(a, b): put('arm', d, pr)
    return {k: dict(min_m=round(v[0], 5), pair=v[1]) for k, v in cat.items()}


GATE_OPEN = dict(arm=PASS, lidar75=PASS, lidar83=PASS, lidar91=PASS, arm_floor=PASS, item_robot=PASS, finger_floor=CONTACT_MIN, item_fingers=CONTACT_MIN)
GATE_LIFT = dict(arm=PASS, lidar75=PASS, lidar83=PASS, lidar91=PASS, arm_floor=PASS, item_robot=PASS, finger_floor=CONTACT_MIN, item_floor=ITEM_FLOOR_LIFT_MIN)


def gate_fail(r, gate):
    return sorted(k for k, lim in gate.items() if k in r and r[k]['min_m'] < lim)


# ---------------------------------------------------------------- Z1
def f4_sweep():
    c0 = list(D2.CENTER_LOGICAL); th = D2.LOOK_THETA_RAD; n = math.ceil(2 * th / .05)
    return [[c0[0] - th + 2 * th * i / n] + c0[1:] for i in range(n + 1)]


def _k2_job(a):
    g, dx, o = a; c0 = list(D2.CENTER_LOGICAL)
    _, _, j1, r = C1._k2((combo(g), dx, [c0[0] + o] + c0[1:]))
    lid = min([r[k]['min_m'] for k in r if k.startswith('lidar')] or [math.inf])
    return g, dx, o, r.get('item_robot', dict(min_m=math.inf, pair=None)), lid


def _f4_job(g):
    _, rec = C1._f4((combo(g), f4_sweep())); return g, rec


def item_hull_pts(g, q, dxs=(0., -.02)):
    it = C1.PREREG['items'][ITEM]; E = C1.ee_T(q); pts = []
    for dx in dxs:
        T = E @ C1.item_local(it, 'lying', g, C2.PREREG['standing_frac'], dx)
        pts += (C1.item_points(it) @ T[:3, :3].T + T[:3, 3])[:, :2].tolist()
    return pts


def inward_distance(poly, pts):
    """Signed distance of each point to the boundary of a convex CCW-or-CW polygon (positive inside)."""
    P = np.asarray(poly, float); X = np.asarray(pts, float)
    area = .5 * np.sum(P[:, 0] * np.roll(P[:, 1], -1) - np.roll(P[:, 0], -1) * P[:, 1]); sgn = 1. if area > 0 else -1.
    d = np.full(len(X), np.inf)
    for i in range(len(P)):
        a, b = P[i], P[(i + 1) % len(P)]; e = b - a; L = np.hypot(*e)
        if L < 1e-12: continue
        d = np.minimum(d, sgn * (e[0] * (X[:, 1] - a[1]) - e[1] * (X[:, 0] - a[0])) / L)
    return d


def _e1_job(a):
    g, qs = a; return g, [p for q in qs for p in item_hull_pts(g, q)]


def stage_m3(run, workers=22):
    run, pre = check(run); out = out_path(run, 'm3.json'); t0 = time.time()
    import se2_envelope_v2 as E2
    env = json.loads((RUN['run3'] / 'm3/envelopes_v2p.json').read_text()); poly = env['E1v2p']['poly']; pad = env['pad_m']
    feas = {gkey(g): C1.grasp_feasible(combo(g)) for g in G}
    qs = E2.samples(); chunks = [qs[i::workers] for i in range(workers)]
    with ProcessPoolExecutor(workers) as ex:
        k2raw = list(ex.map(_k2_job, [(g, dx, o) for g in G for dx in K2_DX for o in K2_J1], chunksize=4))
        f4 = dict(ex.map(_f4_job, G))
        e1raw = list(ex.map(_e1_job, [(g, ch) for g in G for ch in chunks]))
    rows = {}
    for g in G:
        k = gkey(g); k2 = {}
        for gg, dx, o, ir, lid in k2raw:
            if gg != g: continue
            d = k2.setdefault(f'dx{int(round(-dx * 1000))}mm', dict(item_robot=math.inf, pair=None, j1_offset=None, lidar=math.inf))
            if ir['min_m'] < d['item_robot']: d.update(item_robot=ir['min_m'], pair=ir['pair'], j1_offset=o)
            d['lidar'] = min(d['lidar'], lid)
        for d in k2.values(): d['pass'] = bool(d['item_robot'] >= PASS and d['lidar'] >= PASS)
        pts = [p for gg, P in e1raw if gg == g for p in P]; dist = inward_distance(poly, pts)
        f4z = all(v == 0. for v in f4[g]['occluded_deg_max'].values())
        rows[k] = dict(grasp=feas[k], f4=f4[g], f4_zero=f4z, k2=k2,
                       e1=dict(min_inward_m=round(float(dist.min()), 5), pad_m=pad, inside=bool(dist.min() >= pad - 1e-9), n_pts=len(pts)),
                       z1_pass=bool(f4z and dist.min() >= pad - 1e-9 and k2['dx0mm']['pass'] and k2['dx5mm']['pass']))
    out.write_text(json.dumps(dict(schema='run7_m3', operational=False, prereg_sha256=sha(run / 'prereg.json'), rows=rows,
                                   e1_samples=len(qs), elapsed_s=round(time.time() - t0, 1)), indent=1))
    print(json.dumps({k: dict(grasp=v['grasp'], f4_zero=v['f4_zero'], e1=v['e1'], k2={kk: (vv['item_robot'], vv['pass']) for kk, vv in v['k2'].items()})
                      for k, v in rows.items()}, indent=1))


# ---------------------------------------------------------------- Z2
def item_on_floor_T(g, q):
    it = C1.PREREG['items'][ITEM]; T = C1.ee_T(q) @ C1.item_local(it, 'lying', g, C2.PREREG['standing_frac'], 0.)
    z = (C1.item_points(it) @ T[:3, :3].T + T[:3, 3])[:, 2].min(); T = T.copy(); T[2, 3] -= z
    return T, float(z)


def grasp_plan(g, r, gz):
    """Joint samples of the grasp sequence or (None, reason)."""
    ax = AX(); js = C1.PREREG['drop']['joint_step_max_rad']; c0 = list(D2.CENTER_LOGICAL)
    n = int(round(Z2_PRE_M / Z2_STEP_M)); m = int(round(Z2_LIFT_M / Z2_STEP_M))
    desc = [C1.ik_ee((ax + r, 0., gz + Z2_PRE_M * (1 - i / n)), g) for i in range(n + 1)]
    if any(q is None for q in desc): return None, 'ik_descent'
    lift = [C1.ik_ee((ax + r, 0., gz + Z2_LIFT_M * i / m), g) for i in range(m + 1)]
    if any(q is None for q in lift): return None, 'ik_lift'
    for a, b in list(zip(desc, desc[1:])) + list(zip(lift, lift[1:])):
        if max(abs(x - y) for x, y in zip(a, b)) > js: return None, 'joint_jump'
    return dict(approach=C1.joint_path(c0, list(desc[0]), js), descent=[list(q) for q in desc[1:]], grasp=list(desc[-1]),
                lift=[list(q) for q in lift[1:]], ret=C1.joint_path(list(lift[-1]), c0, js)[1:]), 'ok'


def _z2_job(a):
    g, r, gz = a; plan, why = grasp_plan(g, r, gz)
    if plan is None: return dict(g=g, r=r, passed=False, reason=why)
    it = C1.PREREG['items'][ITEM]; L = C1.item_local(it, 'lying', g, C2.PREREG['standing_frac'], 0.)
    T_floor, z_err = item_on_floor_T(g, plan['grasp']); fails = {}; worst = {}
    def take(ph, r_, gate):
        for k, v in r_.items():
            kk = f'{ph}:{k}'
            if kk not in worst or v['min_m'] < worst[kk]['min_m']: worst[kk] = v
        for k in gate_fail(r_, gate): fails[f'{ph}:{k}'] = fails.get(f'{ph}:{k}', 0) + 1
    for q in plan['approach'] + plan['descent']: take('approach', fcl7(q, GRIP_OPEN, T_floor), GATE_OPEN)
    rg = fcl7(plan['grasp'], GRIP_OPEN, T_floor); take('grasp_open', rg, GATE_OPEN)
    lat = rg.get('item_fingers', dict(min_m=None))['min_m']; cp = contact_patch(plan['grasp'], T_floor)
    for q in plan['lift'] + plan['ret']:
        T = C1.ee_T(q) @ L; T = T.copy(); T[2, 3] -= z_err           # same item-in-gripper offset as on the floor
        take('lift', fcl7(q, GRIP_CLOSED, T), GATE_LIFT)
    return dict(g=g, r=r, passed=not fails, fails=fails, lateral_clear_m=lat, contact=cp, ik_item_floor_err_m=round(z_err, 6),
                n=dict(approach=len(plan['approach']) + len(plan['descent']), lift=len(plan['lift']) + len(plan['ret'])),
                worst={k: v['min_m'] for k, v in worst.items()})


def contact_patch(q, item_T, n=8):
    """Finger mesh vs item side when the fingers close along the item's lateral axis (see RULE z2.contact)."""
    it = C1.PREREG['items'][ITEM]; keep = C1.robot_text(q, GRIP_OPEN); Ti = np.linalg.inv(item_T); out = {}
    W = np.array([[1 - (a + b) / n, a / n, b / n] for a in range(n + 1) for b in range(n + 1 - a)])
    for i in range(0, len(keep), 2):
        nm = keep[i].split()[0]
        if nm not in ('gripper_left_link', 'gripper_right_link'): continue
        tri = np.array(keep[i + 1].split(), float).reshape(-1, 3, 3); P = np.einsum('kj,tjd->tkd', W, tri).reshape(-1, 3)
        L = P @ Ti[:3, :3].T + Ti[:3, 3]
        ov = (np.abs(L[:, 0]) <= it['b'] / 2) & (np.abs(L[:, 2]) <= it['h'] / 2)
        if not ov.any(): out[nm] = None; continue
        gap = np.abs(L[ov, 1]) - it['a'] / 2; t = float(gap.min()); patch = P[ov][gap <= t + .002]
        out[nm] = dict(travel_m=round(t, 5), grip_at_contact=round(GRIP_OPEN - t, 5), reachable=bool(GRIP_OPEN - t >= GRIP_LOWER),
                       patch_z=[round(float(patch[:, 2].min()), 4), round(float(patch[:, 2].max()), 4)], patch_n=int(len(patch)))
    return out


def _ref_job(a):
    g, r, gz, dz = a; q = C1.ik_ee((AX() + r, 0., gz + dz), g)
    if q is None: return dict(g=g, r=r, dz=dz, ik=False)
    q0 = C1.ik_ee((AX() + r, 0., gz), g)
    if q0 is None: return dict(g=g, r=r, dz=dz, ik=False)
    T, _ = item_on_floor_T(g, q0); f = fcl7(q, GRIP_OPEN, T)
    return dict(g=g, r=r, dz=dz, ik=True, finger_floor=f.get('finger_floor', dict(min_m=None))['min_m'],
                lateral_open=f.get('item_fingers', dict(min_m=None))['min_m'], contact=contact_patch(q, T))


def contiguous_window(rs_pass, step=.005):
    """Longest run of consecutive grid values (step) -> (lo, hi) or None."""
    v = sorted(round(x, 3) for x in rs_pass); best = None; cur = []
    for x in v:
        if cur and abs(x - cur[-1] - step) > 1e-6: cur = []
        cur.append(x)
        if best is None or len(cur) > len(best): best = list(cur)
    return None if not best else (best[0], best[-1])


def z3_class(half_radial, lateral, bound=PERCEPTION_BOUND):
    if half_radial is None or lateral is None: return 'no_execution_evidence'
    return 'candidate_if_measured' if (half_radial > bound + 1e-9 and lateral > bound + 1e-9) else 'no_execution_evidence'


def stage_z2(run, workers=22):
    run, pre = check(run); out = out_path(run, 'z2.json'); t0 = time.time()
    m3 = json.loads((run / 'm3.json').read_text())['rows']; jobs = []
    for g in G:
        gf = m3[gkey(g)]['grasp']
        if gf['r_ok']:
            lo, hi = gf['r_ok']
            jobs += [(g, round(float(r), 3), gf['grip_z']) for r in np.arange(lo, hi + 1e-9, C1.PREREG['grasp_reach_r_m'][2])]
    ref_jobs = []
    for g in REF_G:
        gf = C1.grasp_feasible(combo(g))
        if gf['r_ok']:
            lo, hi = gf['r_ok']
            ref_jobs += [(g, round(float(r), 3), gf['grip_z'], dz) for r in np.arange(lo, hi + 1e-9, C1.PREREG['grasp_reach_r_m'][2]) for dz in REF_DZ]
    with ProcessPoolExecutor(workers) as ex:
        rows = list(ex.map(_z2_job, jobs)); ref = list(ex.map(_ref_job, ref_jobs))
    ref_summ = {}
    for g in REF_G:
        for dz in REF_DZ:
            m = [x for x in ref if x['g'] == g and x['dz'] == dz and x['ik']]
            both = lambda x: all(v is not None and v['reachable'] for v in x['contact'].values())
            ref_summ[f'g{g:.2f}/dz{dz * 1000:.1f}mm'] = dict(
                n_ik=len(m), floor_ok_r=[x['r'] for x in m if x['finger_floor'] is not None and x['finger_floor'] >= CONTACT_MIN],
                min_finger_floor=min((x['finger_floor'] for x in m if x['finger_floor'] is not None), default=None),
                lateral_open=min((x['lateral_open'] for x in m if x['lateral_open'] is not None), default=None),
                contact_both_fingers_r=[x['r'] for x in m if both(x)],
                patch_z=sorted({tuple(v['patch_z']) for x in m if both(x) for v in x['contact'].values()})[:3])
    summ = {}
    for g in G:
        mine = [x for x in rows if x['g'] == g]; ok = [x['r'] for x in mine if x['passed']]; w = contiguous_window(ok)
        half = None if w is None else round((w[1] - w[0]) / 2, 4)
        lat = min((x['lateral_clear_m'] for x in mine if x['passed'] and x['lateral_clear_m'] is not None), default=None)
        summ[gkey(g)] = dict(r_tested=[x['r'] for x in mine], r_pass=ok, window=w, half_radial=half, lateral_clear_m=lat,
                             z3=z3_class(half, lat), fail_counts={k: sum(x.get('fails', {}).get(k, 0) > 0 for x in mine)
                                                                 for k in sorted({k for x in mine for k in x.get('fails', {})})})
    out.write_text(json.dumps(dict(schema='run7_z2', operational=False, prereg_sha256=sha(run / 'prereg.json'), summary=summ, rows=rows,
                                   reference=dict(note=RULE['z2']['reference'], summary=ref_summ, rows=ref),
                                   b4='nominal .019 (unmeasured)', elapsed_s=round(time.time() - t0, 1)), indent=1))
    print(json.dumps(summ, indent=1)); print(json.dumps(ref_summ, indent=0))


# ---------------------------------------------------------------- Q2
def yaw_tolerance(lateral, a=.050, h=.118):
    """Largest item yaw delta (rad) relative to the bearing whose finger-direction extent a cos d + h sin d fits a + 2 lateral."""
    if lateral is None or lateral <= 0: return 0.
    lo, hi = 0., math.pi / 2
    for _ in range(60):
        m = (lo + hi) / 2
        if a * math.cos(m) + h * math.sin(m) <= a + 2 * lateral: lo = m
        else: hi = m
    return lo


def reapproach(T_item, r_g):
    """Two base poses (x, y, yaw) in the push-stance base frame putting the item at radius r_g on bearing 0, long axis radial."""
    c = T_item[:2, 3]; u = T_item[:2, 2] / np.linalg.norm(T_item[:2, 2]); out = []
    for sgn in (1, -1):
        p = c + sgn * r_g * u; yaw = math.atan2(c[1] - p[1], c[0] - p[0])
        base = p - AX() * np.array([math.cos(yaw), math.sin(yaw)])
        it = Q5.item_pts(T_item)[:, :2] - base; R = np.array([[math.cos(yaw), math.sin(yaw)], [-math.sin(yaw), math.cos(yaw)]])
        loc = it @ R.T; (x0, x1), (y0, y1) = Q5.BODY; pd = Q5.BODY_PAD
        ov = bool(loc[:, 0].min() <= x1 + pd and loc[:, 0].max() >= x0 - pd and loc[:, 1].min() <= y1 + pd and loc[:, 1].max() >= y0 - pd)
        out.append(dict(base_xy=[round(float(base[0]), 4), round(float(base[1]), 4)], yaw_rad=round(yaw, 4),
                        move_m=round(float(np.linalg.norm(base)), 4), turn_rad=round(abs(math.atan2(math.sin(yaw), math.cos(yaw))), 4),
                        body_overlaps_item=ov))
    return out


def stage_q2(run):
    run, pre = check(run); out = out_path(run, 'q2.json')
    scan = json.loads((RUN['q5'] / 'scan.json').read_text()); z2 = json.loads((run / 'z2.json').read_text())['summary']
    rows = [x for x in scan['rows'] if x['passed']]; res = []
    for x in rows:
        T = Q5.item_T(x['r'], x['beta'], x['s'], math.pi / 2); pts = Q5.item_pts(T)
        c = T[:2, 3]; bear = math.atan2(c[1], c[0] - AX()); ax = math.atan2(T[1, 2], T[0, 2])
        mis = abs(math.atan2(math.sin(ax - bear), math.cos(ax - bear))); mis = min(mis, math.pi - mis)
        per_g = {}
        for g in G:
            s = z2[gkey(g)]
            if not s['window']: per_g[gkey(g)] = None; continue      # Z2 failed: no grasp radius -> re-approach undefined
            dmax = yaw_tolerance(s['lateral_clear_m']); rg = round((s['window'][0] + s['window'][1]) / 2, 4)
            per_g[gkey(g)] = dict(yaw_tol_rad=round(dmax, 4), j1_absorbs=bool(mis <= dmax), r_mid=rg, reapproach=reapproach(T, rg))
        res.append(dict(beta=x['beta'], s=x['s'], h_p=x['h_p'], phi=x['phi'], r=x['r'],
                        rest_height_m=round(float(np.ptp(pts[:, 2])), 5), height_match=abs(float(np.ptp(pts[:, 2])) - .037) < 1e-6,
                        rest_centre_xy=[round(float(v), 4) for v in c], bearing_rad=round(bear, 4), long_axis_rad=round(ax, 4),
                        yaw_mismatch_rad=round(mis, 4), per_g=per_g))
    summ = dict(n=len(res), height_match_all=all(r['height_match'] for r in res),
                yaw_mismatch_range=[min(r['yaw_mismatch_rad'] for r in res), max(r['yaw_mismatch_rad'] for r in res)] if res else None,
                j1_absorbs_any=any(v and v['j1_absorbs'] for r in res for v in r['per_g'].values()),
                yaw_tol_rad={k: (v['yaw_tol_rad'] if v else None) for k, v in (res[0]['per_g'].items() if res else [])},
                reapproach_move_m=[min(mv), max(mv)] if (mv := [p['move_m'] for r in res for v in r['per_g'].values() if v for p in v['reapproach']]) else None,
                per_g_window_none=sorted(k for k, v in z2.items() if not v['window']),
                reapproach_without_overlap=sum(any(not p['body_overlaps_item'] for p in v['reapproach']) for r in res for v in r['per_g'].values() if v))
    out.write_text(json.dumps(dict(schema='run7_q2', operational=False, prereg_sha256=sha(run / 'prereg.json'), summary=summ, rows=res,
                                   note='j1 rotates the arm about its axis: it changes the bearing, never the item yaw relative to the bearing'), indent=1))
    print(json.dumps(summ, indent=1))


# ---------------------------------------------------------------- D5 chain (run3 / run5 / run6 rules)
def _ik_job(a):
    g, k = a; best, reasons = C2.solve(combo(g), 'F', k)
    return dict(combo=gkey(g), cand='F', stance=k, best=best, reasons=reasons)


def stage_ik(run, workers=22):
    run, pre = check(run); out = out_path(run, 'ik.json'); t0 = time.time()
    jobs = [(g, k) for g in G for k in C2.grid('F')]
    with ProcessPoolExecutor(workers) as ex: rows = list(ex.map(_ik_job, jobs, chunksize=16))
    summ = {}
    for r in rows:
        s = summ.setdefault(f"F|{r['combo']}|front{r['stance']['front_x']}", dict(n=0, ok=0, nominal_ok=[]))
        s['n'] += 1
        if r['best']:
            s['ok'] += 1
            if r['stance']['psi'] == 0. and r['stance']['e'] == 0.: s['nominal_ok'].append(r['stance']['d'])
    out.write_text(json.dumps(dict(schema='run7_ik', operational=False, n_jobs=len(jobs), summary=summ, rows=rows, elapsed_s=round(time.time() - t0, 1)), indent=1))
    print(json.dumps(summ, indent=0))


def _fcl_job(a):
    g, k, x_c, y_c, kind = a
    return dict(C2.fcl_eval(combo(g), 'F', k, x_c, y_c), combo=gkey(g), cand='F', stance=k, x_c=x_c, y_c=y_c, kind=kind)


def _tol_job(a):
    g, k = a; r = C2._tol_job((combo(g), 'F', k)); r['combo'] = gkey(g); return r


def stage_fcl(run, workers=22):
    run, pre = check(run); out = out_path(run, 'fcl.json'); t0 = time.time()
    ik = json.loads((run / 'ik.json').read_text()); plan = {}
    for r in ik['rows']:
        if r['best']: plan.setdefault((r['combo'], r['stance']['front_x']), []).append(r)
    jobs = [(g_of(c), r['stance'], r['best']['x_c'], r['best']['y_c'], 'nominal') for (c, fx), rs in plan.items() for r in rs
            if r['stance']['psi'] == 0. and r['stance']['e'] == 0. and round(r['stance']['d'] * 100) % 2 == 0]
    with ProcessPoolExecutor(workers) as ex: rows = list(ex.map(_fcl_job, jobs))
    cj = []
    for (c, fx), rs in plan.items():
        good = [x for x in rows if x.get('passed') and x['combo'] == c and x['stance']['front_x'] == fx]
        if not good: continue
        best = max(good, key=lambda x: min(v['min_m'] for kk, v in x['worst'].items() if kk not in ('item_fingers', 'body_bin', 'released_item_fingers', 'fall_item_walls')))
        for psi in (-.20, .20):
            for e in (-.06, .06):
                k = dict(best['stance'], psi=psi, e=e); m = [r for r in rs if r['stance'] == k]
                if m: cj.append((g_of(c), k, m[0]['best']['x_c'], m[0]['best']['y_c'], 'corner'))
    tj = [(g_of(r['combo']), r['stance']) for r in rows if r.get('passed')]
    with ProcessPoolExecutor(workers) as ex:
        crow = list(ex.map(_fcl_job, cj)); trow = list(ex.map(_tol_job, tj))
    summ = {}
    for r in rows:
        s = summ.setdefault(f"F|{r['combo']}|front{r['stance']['front_x']}", dict(n=0, passed=[], failed=[], j3_tol={}))
        s['n'] += 1; (s['passed'] if r.get('passed') else s['failed']).append(r['stance']['d'])
    for t in trow: summ[f"F|{t['combo']}|front{t['stance']['front_x']}"]['j3_tol'][str(t['stance']['d'])] = t['j3_tol']
    for r in crow:
        s = summ[f"F|{r['combo']}|front{r['stance']['front_x']}"]; s.setdefault('corners', []).append(bool(r.get('passed')))
    out.write_text(json.dumps(dict(schema='run7_fcl', operational=False, n_jobs=len(jobs), summary=summ, rows=rows, corners=crow, j3=trow,
                                   elapsed_s=round(time.time() - t0, 1)), indent=1))
    print(json.dumps(summ, indent=0))


def _look_job(row):
    """d5_drop_look_v1._look_job with the combo dict passed directly (its key parser does not know g .86~.98)."""
    import drive_pose_v2_search as V1
    k, x_c, y_c = row['stance'], row['x_c'], row['y_c']; c = combo(g_of(row['combo']))
    vis = L5.Vis(c); st = C1.stance('F', **k); fp = row['footprint']; xy = (fp['xmin'], fp['xmax'], fp['ymin'], fp['ymax'])
    P = L5.poses3(); out = dict(cand='F', stance=k, combo=row['combo'], x_c=x_c, y_c=y_c)
    tg = {pn: vis.tag(q, st) for pn, q in P.items()}
    out['tag_ok_both_depths'] = all(any(tg[pn][d]['ok'] for pn in P) for d in C1.PREREG['bin']['outer_depth_m'])
    out['floor_centre'] = vis.floor(P['centre'], st, xy); s1 = []
    lo, hi, stp = C2.PREREG['stage1']['d1_m']
    for d1 in np.round(np.arange(lo, hi + 1e-9, stp), 3):
        k1, dl = C2.stage1_stance(k, float(d1))
        if dl <= 0: continue
        st1 = C1.stance('F', **k1); f = {pn: vis.floor(q, st1, xy) for pn, q in P.items()}
        s1.append(dict(d1=float(d1), floor_ok=any(v['ok'] for v in f.values())))
    out['stage1'] = s1
    ok, why, res = C2.seq_for(c, 'F', st, x_c, y_c)
    if not ok: out.update(look=None, look_reason='seq_' + why); return out
    q_in = list(res['q_in']); c0 = list(D2.CENTER_LOGICAL); lo4, hi4 = D2.LIM_OMX[3]
    cen_ma = V1.current(c0)[0]; tried = []; vis_ok = 0; look = None
    for d1, d4 in L5.order():
        q = [c0[0] + d1, c0[1], c0[2], c0[3] + d4]
        if not lo4 <= q[3] <= hi4 or not vis.floor(q, st, xy)['ok']: continue
        vis_ok += 1
        if len(tried) >= L5.LOOK_FCL_MAX: continue
        ma = V1.current(q)[0]; rec = dict(dj1=d1, dj4=d4, current_ma=round(ma), current_x1p5=round(ma * 1.5), centre_current_ma=round(cen_ma))
        if ma * 1.5 > L5.CURRENT_CAP_MA: rec.update(passed=False, reason='current'); tried.append(rec); continue
        sw = L5.swing_fcl(c, 'F', st, q, q_in); rec.update(sw); tried.append(rec)
        if sw['passed']: look = rec; break
    out.update(look=look, look_vis_candidates=vis_ok, look_tried=tried)
    return out


def nominal69(s): return s['front_x'] == .069 and s['psi'] == 0. and s['e'] == 0.


def stage_look(run, workers=20):
    run, pre = check(run); out = out_path(run, 'look.json'); t0 = time.time()
    fc = json.loads((run / 'fcl.json').read_text())
    rows = [r for r in fc['rows'] if r.get('passed') and nominal69(r['stance'])]
    with ProcessPoolExecutor(workers) as ex: res = list(ex.map(_look_job, rows))
    summ = {}
    for r in res:
        s = summ.setdefault(r['combo'], dict(rows=0, centre_floor=0, look=0, tag=0, d=[]))
        s['rows'] += 1; s['centre_floor'] += r['floor_centre']['ok']; s['look'] += r['look'] is not None; s['tag'] += r['tag_ok_both_depths']
        s['d'].append(r['stance']['d'])
    out.write_text(json.dumps(dict(schema='run7_look', operational=False, summary=summ, rows=res, elapsed_s=round(time.time() - t0, 1)), indent=1))
    print(json.dumps(summ, indent=1))


def _rob_job(a):
    row, lvl, sp, se = a; c = combo(g_of(row['combo'])); k = dict(row['stance'])
    kk = dict(k, psi=round(k['psi'] + sp * lvl['psi'], 5), e=round(k['e'] + se * lvl['e'], 5))
    return dict(R6.point(c, kk, row['look']), combo=row['combo'], d=k['d'], level=lvl, sp=sp, se=se)


def stage_robust(run, workers=20):
    run, pre = check(run); out = out_path(run, 'robust.json'); t0 = time.time()
    look = json.loads((run / 'look.json').read_text())
    rows = [r for r in look['rows'] if r['tag_ok_both_depths'] and (r['look'] is not None or r['floor_centre']['ok'])]
    pts = [(sp, se) for sp in (-1, 0, 1) for se in (-1, 0, 1) if (sp, se) != (0, 0)]
    pending = {(r['combo'], r['stance']['d']): r for r in rows}; results = {}
    for lvl in R6.LEVELS:
        if not pending: break
        with ProcessPoolExecutor(workers) as ex: o = list(ex.map(_rob_job, [(r, lvl, sp, se) for r in pending.values() for sp, se in pts]))
        for key in list(pending):
            mine = [x for x in o if (x['combo'], x['d']) == key]; p = all(x['passed'] for x in mine)
            results.setdefault(key, []).append(dict(level=lvl, passed=p, points=mine))
            if p: pending.pop(key)
        print('level done', round(time.time() - t0), 'pending', len(pending), flush=True)
    summ = {}
    for (c, d), lv in results.items():
        last = next((x for x in lv if x['passed']), lv[-1])
        summ[f'{c}|{d:.2f}'] = dict(robust_tol=next((x['level'] for x in lv if x['passed']), None),
                                    dj4_nonzero_used=any(isinstance(o.get('look'), dict) and o['look']['dj4'] != 0 for o in last['points']),
                                    fail_reasons=sorted({o.get('reason') for x in lv for o in x['points'] if not o['passed']} - {None}))
    out.write_text(json.dumps(dict(schema='run7_robust', operational=False, summary=summ,
                                   results={f'{k[0]}|{k[1]:.2f}': v for k, v in results.items()}, elapsed_s=round(time.time() - t0, 1)), indent=1))
    print(json.dumps(summ, indent=1))


def build_sets(ik, fc, look, robust, e1_ok):
    """run5 build() logic on run7 files; returns {'base': sets, 'robust': sets}, vis. Combos failing Z1 e1 are excluded."""
    K = lambda c, d: f'F|{c}|{d:.2f}'
    ik_ok = {K(r['combo'], r['stance']['d']) for r in ik['rows'] if r['best'] and nominal69(r['stance'])}
    fcl_ok = {K(r['combo'], r['stance']['d']) for r in fc['rows'] if r.get('passed') and nominal69(r['stance'])}
    j3_ok = {K(r['combo'], r['stance']['d']) for r in fc['j3'] if r['j3_tol'] and nominal69(r['stance'])}
    Lr = {K(r['combo'], r['stance']['d']): r for r in look['rows']}
    tag_ok = {k for k, r in Lr.items() if r['tag_ok_both_depths']}
    floor = {k for k, r in Lr.items() if r['floor_centre']['ok'] or r['look'] is not None}
    rob_ok = {f'F|{k}' for k, v in robust['summary'].items() if v['robust_tol'] is not None}
    vis = {f'{k}#{x["d1"]:.2f}': x['floor_ok'] for k, r in Lr.items() for x in r['stage1']}
    sets = {'base': {}, 'robust': {}}
    for k in ik_ok:
        _, c, d = k.split('|'); d = float(d)
        if not e1_ok.get(c, False): continue
        lo, hi = math.floor(round(d * 100) / 2) * .02, math.ceil(round(d * 100) / 2) * .02
        nbk = [K(c, v) for v in sorted({round(lo, 2), round(hi, 2)})]
        if not all(x in fcl_ok and x in tag_ok and x in j3_ok and x in floor for x in nbk): continue
        sets['base'][f'strict#F#{c}'] = dict(sets['base'].get(f'strict#F#{c}', {}), **{str(round(d, 2)): nbk})
        if all(x in rob_ok for x in nbk):
            sets['robust'][f'strict#F#{c}'] = dict(sets['robust'].get(f'strict#F#{c}', {}), **{str(round(d, 2)): nbk})
    return sets, vis


def _path_job(j):
    import d5_drop_path_v3 as P3
    r = P3.job(j); r['rule'] = j['rule']; return r


def stage_path(run, workers=20):
    run, pre = check(run); out = out_path(run, 'path.json'); t0 = time.time()
    import se2_fixture_v2 as F
    ld = lambda n: json.loads((run / n).read_text())
    m3 = ld('m3.json')['rows']; e1_ok = {k: v['e1']['inside'] for k, v in m3.items()}
    sets, vis = build_sets(ld('ik.json'), ld('fcl.json'), ld('look.json'), ld('robust.json'), e1_ok)
    layout = json.loads(F.LAYOUT_PATH.read_text()); jobs = []
    for rule in ('base', 'robust'):
        if not sets[rule]: continue
        base = dict(maps_dir=pre['maps_dir'], env_json=str(RUN['run3'] / 'm3/envelopes_v2p.json'), sets=sets[rule], vis=vis, lattice='bin_aligned', rule=rule)
        for L in 'ABC':
            jobs.append(dict(base, letter=L))
            for p in F.perturbations(layout['fit_perturbations']['robust_03']):
                if p != (0., 0., 0.): jobs.append(dict(base, letter=L, pert=list(p)))
    F.reach_table()
    with ProcessPoolExecutor(workers) as ex: rows = list(ex.map(_path_job, jobs))
    summ = {}
    for rule in ('base', 'robust'):
        for g in G:
            c = gkey(g); s = summ.setdefault(rule, {}).setdefault(c, {})
            for L in 'ABC':
                nm = [r for r in rows if r['rule'] == rule and r['letter'] == L and not r['pert']]
                per = [r for r in rows if r['rule'] == rule and r['letter'] == L and r['pert']]
                cnt = lambda r: r['bins']['pack'].get('strict', {}).get('F', {}).get(c, 0)
                s[L] = dict(nominal_states=cnt(nm[0]) if nm else 0, perturbed_any=sum(cnt(r) > 0 for r in per), n_pert=len(per))
    out.write_text(json.dumps(dict(schema='run7_path', operational=False, allowed={r: {k: sorted(v) for k, v in S.items()} for r, S in sets.items()},
                                   e1_ok=e1_ok, summary=summ, rows=rows, elapsed_s=round(time.time() - t0, 1),
                                   limitations=['nominal layout fit / URDF / tutor bin; real bin pose and robot front unmeasured',
                                                'perturbed-only states are not evidence (Lv3 P4)']), indent=1))
    print(json.dumps(summ, indent=1))


# ---------------------------------------------------------------- verdict
def verdict_for(m3row, z2s, path_rob):
    why = []
    if not m3row['f4_zero']: why.append('Z1 F4 occlusion')
    if not m3row['e1']['inside']: why.append('Z1 E1v2 outside')
    for k in ('dx0mm', 'dx5mm'):
        if not m3row['k2'][k]['pass']: why.append(f'Z4 K2 {k}')
    if not z2s['window']: why.append('Z2 no passing r')
    if z2s['half_radial'] is None or z2s['half_radial'] <= PERCEPTION_BOUND + 1e-9: why.append(f"Z3 radial half {z2s['half_radial']} <= .010")
    if z2s['lateral_clear_m'] is None or z2s['lateral_clear_m'] <= PERCEPTION_BOUND + 1e-9: why.append(f"Z3 lateral {z2s['lateral_clear_m']} <= .010")
    if not any(v['nominal_states'] > 0 for v in path_rob.values()): why.append('D5 robust strict nominal path 0')
    return ('candidate_if_measured' if not why else 'no_execution_evidence'), why


def stage_verdict(run):
    run, pre = check(run); out = out_path(run, 'verdict.json')
    ld = lambda n: json.loads((run / n).read_text())
    m3, z2, path, q2 = ld('m3.json')['rows'], ld('z2.json')['summary'], ld('path.json')['summary'], ld('q2.json')['summary']
    res = {}
    for g in G:
        c = gkey(g); pr = path.get('robust', {}).get(c, {L: dict(nominal_states=0) for L in 'ABC'})
        v, why = verdict_for(m3[c], z2[c], pr)
        res[c] = dict(verdict=v, reasons=why, k2={k: m3[c]['k2'][k]['item_robot'] for k in m3[c]['k2']}, z2=z2[c],
                      path_base=path.get('base', {}).get(c), path_robust=pr)
    out.write_text(json.dumps(dict(schema='run7_verdict', operational=False, rule=RULE['verdict'], per_g=res, q2=q2,
                                   grade='nominal; even a candidate stays HOLD (fail-closed) until the real measurements exist'), indent=1))
    print(json.dumps({k: (v['verdict'], v['reasons']) for k, v in res.items()}, indent=1))


STAGES = dict(m3=stage_m3, z2=stage_z2, q2=stage_q2, ik=stage_ik, fcl=stage_fcl, look=stage_look, robust=stage_robust, path=stage_path, verdict=stage_verdict)

if __name__ == '__main__':
    a = sys.argv
    if len(a) < 3: raise SystemExit(__doc__)
    if a[1] == 'prereg': prereg(a[2])
    elif a[1] in STAGES: STAGES[a[1]](a[2])
    else: raise SystemExit(__doc__)
