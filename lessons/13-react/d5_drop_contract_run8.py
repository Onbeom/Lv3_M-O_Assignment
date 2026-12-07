#!/usr/bin/env python3
"""run8 (Lv3 L3-44 R3 + AA1~AA5): chocoemong190_50y LYING with the grip point RAISED by dz (world z) above the item
middle, g in {.94, .98, 1.00} x dz in {.0075, .010, .0125, .015}; the whole chain recomputed per (g, dz) (AA1: F4',
E1v2', K2', Z2, D5 ik/fcl/look/robust/path; nothing reused from run7b). Plus stage z2t (AA4): Z2 recheck of the T
grasps (coke250 / pokeball_soda220 lying, g 1.0 / 1.2, middle-height grip as pre-registered in run3).
Calculation only, operational=False. RULE FILE of run8: its SHA and every input SHA go into RUN8/prereg.json first;
editing it or an input after the prereg closes run8 (new folder, AA5). Existing scripts are imported only.

Carried-item model with dz: C1.item_local is wrapped IN MEMORY (C1 file unchanged). For posture 'lying' the combo
carries frac = DZ_TAG + dz (frac is unused for lying in C1); the wrapper shifts the item by rot_y(g)^T (0, 0, -dz) in
the gripper frame, i.e. the item sits dz lower in the world than the grip point. Every C1/C2/L5/R6 helper reads
C1.item_local at call time, so all stages use the same model (worker processes are forked after the wrap).

Stages (python3 d5_drop_contract_run8.py STAGE RUN8), never overwrite:
  prereg | m3 | z2 | z2t | q2 | ik | fcl | look | robust | path | verdict
Gates and thresholds are the run7 ones (d5_drop_contract_run7 RULE) plus:
  contact (AA2): at the grasp pose both fingers must reach the item side within the URDF closing range (grip at
  contact >= -.010) and the contact patch height (world z span of finger points within first contact + .002) must be
  >= PATCH_MIN_M = .005 (nominal minimum, fixed here). Results carry "grip stability (slip/rotation) unverified,
  real test required".
  verdict (AA3): as run7 (Z1 f4 0 / e1 inside / K2 dx 0 and -.005, Z2 window with contact, Z3 radial half AND lateral
  > .010 strictly, robust strict nominal path > 0 in a map) -> "candidate if measured" (runtime HOLD fail-closed until
  measured); otherwise "no execution evidence (nominal)".
"""
import hashlib, json, math, sys, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE / 'nav_cfg/real_maps'))
import d5_drop_contract_run7 as R7       # imports C2 (tutor bin PREREG into C1), L5, R6, Q5; helpers reused, file unchanged
C1, C2, L5, R6, Q5, D2 = R7.C1, R7.C2, R7.L5, R7.R6, R7.Q5, R7.D2

ITEM = 'chocoemong190_50y'
G8 = [.94, .98, 1.00]
DZ = [.0075, .010, .0125, .015]
DZ_TAG = 100.
PATCH_MIN_M = .005
T_ITEMS, T_G = ['coke250', 'pokeball_soda220'], [1.0, 1.2]
PASS, CONTACT_MIN, PERCEPTION_BOUND = R7.PASS, R7.CONTACT_MIN, R7.PERCEPTION_BOUND
GRIP_OPEN, GRIP_CLOSED, GRIP_LOWER = R7.GRIP_OPEN, R7.GRIP_CLOSED, R7.GRIP_LOWER
RUN = R7.RUN
R_STEP = C1.PREREG['grasp_reach_r_m'][2]
RULE = dict(
    schema='d5_drop_contract_run8_rule', source='Lv3 L3-44 R3 (AA1~AA5), R2 (Z2 mandatory); user 2026-12-06 chocoemong kept',
    item=ITEM, g=G8, dz_m=DZ, dz_model='item shifted by rot_y(g)^T (0,0,-dz) in the gripper frame (grip point dz above the item middle)',
    base_rule='d5_drop_contract_run7.RULE (z1, z2 gates, z3, z4, q2, d5) applied per (g, dz)',
    contact=dict(patch_min_m=PATCH_MIN_M, reach='grip at contact >= -.010 for both fingers',
                 note='nominal minimum; grip stability (slip/rotation) unverified, real test required'),
    z2t=dict(items=T_ITEMS, g=T_G, grip='middle height (run3 T model, dz 0)', gates='run7 Z2 gates + contact (cylinder section)',
             note='T has no strict path (can 0); result only corrects the T grasp evidence (AA4)'),
    verdict='run7 verdict + Z2 contact (AA3)', operational=False)


# ---------------------------------------------------------------- dz model (in-memory wrap)
_ORIG_ITEM_LOCAL = C1.item_local


def item_local_dz(item, posture, phi_g, frac, dx):
    if posture == 'lying' and frac >= DZ_TAG - 1e-9:
        dz = frac - DZ_TAG
        T = _ORIG_ITEM_LOCAL(item, posture, phi_g, .8, dx).copy()
        T[:3, 3] += C1.rot_y(phi_g).T @ np.array([0., 0., -dz])
        return T
    return _ORIG_ITEM_LOCAL(item, posture, phi_g, frac, dx)


C1.item_local = item_local_dz


def combo(g, dz, item=ITEM): return dict(item=item, posture='lying', phi_g=float(g), frac=DZ_TAG + float(dz))


def ckey(g, dz): return f'{ITEM}/lying/g{g:.2f}/dz{dz * 1000:.1f}'


def parse(key):
    p = key.split('/'); return float(p[2][1:]), round(float(p[3][2:]) / 1000, 6)


def combos(): return [(g, dz) for g in G8 for dz in DZ]


def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def prereg(run):
    run = Path(run); run.mkdir(parents=True, exist_ok=True); p = run / 'prereg.json'
    if p.exists(): raise SystemExit('prereg.json exists (new folder for changes)')
    files, maps = R7.input_files(); files['d5_drop_contract_run7'] = str(Path(R7.__file__).resolve())
    doc = dict(schema='d5_drop_contract_run8_prereg', rule=RULE, rule_file=str(Path(__file__).resolve()), rule_sha256=sha(__file__),
               c2_prereg_sha256=C2.prereg_sha(), maps_dir=maps, inputs={k: dict(path=v, sha256=sha(v)) for k, v in files.items()},
               execution_allowed=False, operational=False, written_unix=time.time())
    p.write_text(json.dumps(doc, indent=1)); print(p, sha(p))


def check(run):
    run = Path(run).resolve(); pre = json.loads((run / 'prereg.json').read_text())
    if pre['rule_sha256'] != sha(__file__): raise SystemExit('rule file changed after prereg: close run8, open a new run')
    if pre['c2_prereg_sha256'] != C2.prereg_sha(): raise SystemExit('C2 PREREG changed')
    for k, v in pre['inputs'].items():
        if sha(v['path']) != v['sha256']: raise SystemExit(f'input {k} changed after prereg')
    return run, pre


out_path = R7.out_path


# ---------------------------------------------------------------- generic FCL / contact (item name as a parameter)
def item_T_block(item, T): return C1.item_block('item', C1.PREREG['items'][item], T)


def fcl8(q, grip, item, item_T):
    """R7.fcl7 categories for any item (R7.fcl7 is fixed to ITEM)."""
    from capture_limits_fcl import BIN, ARM, relevant
    import subprocess, tempfile
    keep = C1.robot_text(q, grip)
    blocks = ['\n'.join(keep[i:i + 2]) + '\n' for i in range(0, len(keep), 2)] + list(C1.lidar_blocks().values()) + [Q5.floor_block()[1]]
    if item_T is not None: blocks.append(item_T_block(item, item_T))
    with tempfile.TemporaryDirectory(prefix='p3-r8-') as t:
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


def contact_patch(q, item, item_T, n=8):
    """R7.contact_patch generalised: box (half b vertical, a lateral, h long) or lying cylinder (radius r, axis h)."""
    it = C1.PREREG['items'][item]; keep = C1.robot_text(q, GRIP_OPEN); Ti = np.linalg.inv(item_T); out = {}
    W = np.array([[1 - (a + b) / n, a / n, b / n] for a in range(n + 1) for b in range(n + 1 - a)])
    for i in range(0, len(keep), 2):
        nm = keep[i].split()[0]
        if nm not in ('gripper_left_link', 'gripper_right_link'): continue
        tri = np.array(keep[i + 1].split(), float).reshape(-1, 3, 3); P = np.einsum('kj,tjd->tkd', W, tri).reshape(-1, 3)
        L = P @ Ti[:3, :3].T + Ti[:3, 3]
        if it['kind'] == 'box':
            ov = (np.abs(L[:, 0]) <= it['b'] / 2) & (np.abs(L[:, 2]) <= it['h'] / 2); half = np.full(len(L), it['a'] / 2)
        else:
            ov = (np.abs(L[:, 0]) <= it['r']) & (np.abs(L[:, 2]) <= it['h'] / 2); half = np.sqrt(np.clip(it['r'] ** 2 - L[:, 0] ** 2, 0, None))
        if not ov.any(): out[nm] = None; continue
        gap = np.abs(L[ov, 1]) - half[ov]; t = float(gap.min()); patch = P[ov][gap <= t + .002]
        out[nm] = dict(travel_m=round(t, 5), grip_at_contact=round(GRIP_OPEN - t, 5), reachable=bool(GRIP_OPEN - t >= GRIP_LOWER),
                       patch_z=[round(float(patch[:, 2].min()), 4), round(float(patch[:, 2].max()), 4)],
                       patch_h_m=round(float(np.ptp(patch[:, 2])), 4), patch_n=int(len(patch)))
    return out


def contact_ok(cp):
    return bool(cp) and all(v is not None and v['reachable'] and v['patch_h_m'] >= PATCH_MIN_M - 1e-9 for v in cp.values())


# ---------------------------------------------------------------- m3 (Z1/Z4 per (g, dz))
def _k2_job(a):
    g, dz, dx, o = a; c0 = list(D2.CENTER_LOGICAL)
    _, _, j1, r = C1._k2((combo(g, dz), dx, [c0[0] + o] + c0[1:]))
    lid = min([r[k]['min_m'] for k in r if k.startswith('lidar')] or [math.inf])
    return g, dz, dx, o, r.get('item_robot', dict(min_m=math.inf, pair=None)), lid


def _f4_job(a):
    g, dz = a; _, rec = C1._f4((combo(g, dz), R7.f4_sweep())); return g, dz, rec


def _e1_job(a):
    g, dz, qs = a; it = C1.PREREG['items'][ITEM]; pts = []
    for q in qs:
        E = C1.ee_T(q)
        for dx in (0., -.02):
            T = E @ C1.item_local(it, 'lying', g, DZ_TAG + dz, dx); pts += (C1.item_points(it) @ T[:3, :3].T + T[:3, 3])[:, :2].tolist()
    return g, dz, pts


def stage_m3(run, workers=22):
    run, pre = check(run); out = out_path(run, 'm3.json'); t0 = time.time()
    import se2_envelope_v2 as E2
    env = json.loads((RUN['run3'] / 'm3/envelopes_v2p.json').read_text()); poly = env['E1v2p']['poly']; pad = env['pad_m']
    feas = {ckey(g, dz): C1.grasp_feasible(combo(g, dz)) for g, dz in combos()}
    qs = E2.samples(); chunks = [qs[i::workers] for i in range(workers)]
    with ProcessPoolExecutor(workers) as ex:
        k2raw = list(ex.map(_k2_job, [(g, dz, dx, o) for g, dz in combos() for dx in R7.K2_DX for o in R7.K2_J1], chunksize=4))
        f4 = {(g, dz): rec for g, dz, rec in ex.map(_f4_job, combos())}
        e1raw = list(ex.map(_e1_job, [(g, dz, ch) for g, dz in combos() for ch in chunks]))
    rows = {}
    for g, dz in combos():
        k = ckey(g, dz); k2 = {}
        for gg, dd, dx, o, ir, lid in k2raw:
            if (gg, dd) != (g, dz): continue
            d = k2.setdefault(f'dx{int(round(-dx * 1000))}mm', dict(item_robot=math.inf, pair=None, j1_offset=None, lidar=math.inf))
            if ir['min_m'] < d['item_robot']: d.update(item_robot=ir['min_m'], pair=ir['pair'], j1_offset=o)
            d['lidar'] = min(d['lidar'], lid)
        for d in k2.values(): d['pass'] = bool(d['item_robot'] >= PASS and d['lidar'] >= PASS)
        pts = [p for gg, dd, P in e1raw if (gg, dd) == (g, dz) for p in P]; dist = R7.inward_distance(poly, pts)
        f4z = all(v == 0. for v in f4[(g, dz)]['occluded_deg_max'].values())
        rows[k] = dict(grasp=feas[k], f4=f4[(g, dz)], f4_zero=f4z, k2=k2,
                       e1=dict(min_inward_m=round(float(dist.min()), 5), pad_m=pad, inside=bool(dist.min() >= pad - 1e-9), n_pts=len(pts)),
                       z1_pass=bool(f4z and dist.min() >= pad - 1e-9 and k2['dx0mm']['pass'] and k2['dx5mm']['pass']))
    out.write_text(json.dumps(dict(schema='run8_m3', operational=False, prereg_sha256=sha(run / 'prereg.json'), rows=rows,
                                   elapsed_s=round(time.time() - t0, 1)), indent=1))
    print(json.dumps({k: dict(grasp=v['grasp'], f4_zero=v['f4_zero'], e1=v['e1']['min_inward_m'],
                              k2={kk: (vv['item_robot'], vv['pass']) for kk, vv in v['k2'].items()}) for k, v in rows.items()}, indent=1))


# ---------------------------------------------------------------- Z2 (shared by z2 and z2t)
def floor_T(item, c, q):
    it = C1.PREREG['items'][item]; T = C1.ee_T(q) @ C1.item_local(it, 'lying', c['phi_g'], c['frac'], 0.)
    z = (C1.item_points(it) @ T[:3, :3].T + T[:3, 3])[:, 2].min(); T = T.copy(); T[2, 3] -= z
    return T, float(z)


def z2_eval(item, c, r, gz):
    plan, why = R7.grasp_plan(c['phi_g'], r, gz)
    if plan is None: return dict(r=r, passed=False, reason=why)
    it = C1.PREREG['items'][item]; L = C1.item_local(it, 'lying', c['phi_g'], c['frac'], 0.)
    T_floor, z_err = floor_T(item, c, plan['grasp']); fails = {}; worst = {}
    def take(ph, r_, gate):
        for k, v in r_.items():
            kk = f'{ph}:{k}'
            if kk not in worst or v['min_m'] < worst[kk]: worst[kk] = v['min_m']
        for k in R7.gate_fail(r_, gate): fails[f'{ph}:{k}'] = fails.get(f'{ph}:{k}', 0) + 1
    for q in plan['approach'] + plan['descent']: take('approach', fcl8(q, GRIP_OPEN, item, T_floor), R7.GATE_OPEN)
    rg = fcl8(plan['grasp'], GRIP_OPEN, item, T_floor); take('grasp_open', rg, R7.GATE_OPEN)
    lat = rg.get('item_fingers', dict(min_m=None))['min_m']; cp = contact_patch(plan['grasp'], item, T_floor)
    if not contact_ok(cp): fails['grasp_contact'] = 1
    for q in plan['lift'] + plan['ret']:
        T = (C1.ee_T(q) @ L).copy(); T[2, 3] -= z_err
        take('lift', fcl8(q, GRIP_CLOSED, item, T), R7.GATE_LIFT)
    return dict(r=r, passed=not fails, fails=fails, lateral_clear_m=lat, contact=cp, ik_item_floor_err_m=round(z_err, 6), worst=worst)


def summarise_z2(rows):
    ok = [x['r'] for x in rows if x['passed']]; w = R7.contiguous_window(ok)
    half = None if w is None else round((w[1] - w[0]) / 2, 4)
    inw = [x for x in rows if x['passed'] and w and w[0] - 1e-9 <= x['r'] <= w[1] + 1e-9]
    lat = min((x['lateral_clear_m'] for x in inw if x['lateral_clear_m'] is not None), default=None)
    fc = {}
    for x in rows:
        for k in x.get('fails', {}): fc[k] = fc.get(k, 0) + 1
        if x.get('reason'): fc[x['reason']] = fc.get(x['reason'], 0) + 1
    return dict(r_tested=[x['r'] for x in rows], r_pass=ok, window=w, half_radial=half, lateral_clear_m=lat, z3=R7.z3_class(half, lat),
                fail_counts=fc, patch_h_min=min((v['patch_h_m'] for x in inw for v in (x['contact'] or {}).values() if v), default=None),
                stability='grip stability (slip/rotation) unverified, real test required')


def _z2_job(a):
    g, dz, r, gz = a; return dict(z2_eval(ITEM, combo(g, dz), r, gz), key=ckey(g, dz))


def stage_z2(run, workers=22):
    run, pre = check(run); out = out_path(run, 'z2.json'); t0 = time.time()
    m3 = json.loads((run / 'm3.json').read_text())['rows']; jobs = []
    for g, dz in combos():
        gf = m3[ckey(g, dz)]['grasp']
        if gf['r_ok']:
            lo, hi = gf['r_ok']; jobs += [(g, dz, round(float(r), 3), gf['grip_z']) for r in np.arange(lo, hi + 1e-9, R_STEP)]
    with ProcessPoolExecutor(workers) as ex: rows = list(ex.map(_z2_job, jobs))
    summ = {ckey(g, dz): summarise_z2([x for x in rows if x['key'] == ckey(g, dz)]) for g, dz in combos()}
    out.write_text(json.dumps(dict(schema='run8_z2', operational=False, prereg_sha256=sha(run / 'prereg.json'), summary=summ, rows=rows,
                                   elapsed_s=round(time.time() - t0, 1)), indent=1))
    print(json.dumps({k: {kk: v[kk] for kk in ('window', 'half_radial', 'lateral_clear_m', 'z3', 'patch_h_min', 'fail_counts')} for k, v in summ.items()}, indent=1))


def _z2t_job(a):
    item, g, r, gz = a; c = dict(item=item, posture='lying', phi_g=g, frac=C2.PREREG['standing_frac'])
    return dict(z2_eval(item, c, r, gz), key=f'{item}/lying/g{g:.1f}')


def stage_z2t(run, workers=22):
    run, pre = check(run); out = out_path(run, 'z2t.json'); t0 = time.time(); jobs = []; feas = {}
    for item in T_ITEMS:
        for g in T_G:
            c = dict(item=item, posture='lying', phi_g=g, frac=C2.PREREG['standing_frac']); gf = C1.grasp_feasible(c)
            feas[f'{item}/lying/g{g:.1f}'] = gf
            if gf['r_ok']:
                lo, hi = gf['r_ok']; jobs += [(item, g, round(float(r), 3), gf['grip_z']) for r in np.arange(lo, hi + 1e-9, R_STEP)]
    with ProcessPoolExecutor(workers) as ex: rows = list(ex.map(_z2t_job, jobs))
    summ = {k: dict(summarise_z2([x for x in rows if x['key'] == k]), grasp=v) for k, v in feas.items()}
    out.write_text(json.dumps(dict(schema='run8_z2t', operational=False, prereg_sha256=sha(run / 'prereg.json'), summary=summ, rows=rows,
                                   note=RULE['z2t']['note'], elapsed_s=round(time.time() - t0, 1)), indent=1))
    print(json.dumps({k: {kk: v[kk] for kk in ('window', 'half_radial', 'lateral_clear_m', 'z3', 'fail_counts')} for k, v in summ.items()}, indent=1))


# ---------------------------------------------------------------- Q2
def stage_q2(run):
    run, pre = check(run); out = out_path(run, 'q2.json')
    scan = json.loads((RUN['q5'] / 'scan.json').read_text()); z2 = json.loads((run / 'z2.json').read_text())['summary']
    rows = [x for x in scan['rows'] if x['passed']]; res = []
    for x in rows:
        T = Q5.item_T(x['r'], x['beta'], x['s'], math.pi / 2); pts = Q5.item_pts(T); c = T[:2, 3]
        bear = math.atan2(c[1], c[0] - R7.AX()); ax = math.atan2(T[1, 2], T[0, 2])
        mis = abs(math.atan2(math.sin(ax - bear), math.cos(ax - bear))); mis = min(mis, math.pi - mis); per = {}
        for k, s in z2.items():
            if not s['window']: per[k] = None; continue
            dmax = R7.yaw_tolerance(s['lateral_clear_m']); rg = round((s['window'][0] + s['window'][1]) / 2, 4)
            per[k] = dict(yaw_tol_rad=round(dmax, 4), j1_absorbs=bool(mis <= dmax), r_mid=rg, reapproach=R7.reapproach(T, rg))
        res.append(dict(beta=x['beta'], s=x['s'], h_p=x['h_p'], phi=x['phi'], r=x['r'], rest_height_m=round(float(np.ptp(pts[:, 2])), 5),
                        yaw_mismatch_rad=round(mis, 4), per_combo=per))
    mv = [p['move_m'] for r in res for v in r['per_combo'].values() if v for p in v['reapproach']]
    tv = [p['turn_rad'] for r in res for v in r['per_combo'].values() if v for p in v['reapproach']]
    summ = dict(n=len(res), height_match_all=all(abs(r['rest_height_m'] - .037) < 1e-6 for r in res),
                yaw_mismatch_range=[min(r['yaw_mismatch_rad'] for r in res), max(r['yaw_mismatch_rad'] for r in res)] if res else None,
                j1_absorbs_any=any(v and v['j1_absorbs'] for r in res for v in r['per_combo'].values()),
                reapproach_move_m=[min(mv), max(mv)] if mv else None, reapproach_turn_rad=[min(tv), max(tv)] if tv else None,
                reapproach_without_overlap=sum(any(not p['body_overlaps_item'] for p in v['reapproach']) for r in res for v in r['per_combo'].values() if v),
                combos_without_window=sorted(k for k, v in z2.items() if not v['window']))
    out.write_text(json.dumps(dict(schema='run8_q2', operational=False, prereg_sha256=sha(run / 'prereg.json'), summary=summ, rows=res,
                                   note='geometry only; the re-approach itself is a separate design (Lv3 L3-44 R4)'), indent=1))
    print(json.dumps(summ, indent=1))


# ---------------------------------------------------------------- D5 chain per (g, dz)
def _ik_job(a):
    g, dz, k = a; best, reasons = C2.solve(combo(g, dz), 'F', k)
    return dict(combo=ckey(g, dz), cand='F', stance=k, best=best, reasons=reasons)


def stage_ik(run, workers=22):
    run, pre = check(run); out = out_path(run, 'ik.json'); t0 = time.time()
    jobs = [(g, dz, k) for g, dz in combos() for k in C2.grid('F')]
    with ProcessPoolExecutor(workers) as ex: rows = list(ex.map(_ik_job, jobs, chunksize=16))
    summ = {}
    for r in rows:
        s = summ.setdefault(f"F|{r['combo']}|front{r['stance']['front_x']}", dict(n=0, ok=0, nominal_ok=[]))
        s['n'] += 1
        if r['best']:
            s['ok'] += 1
            if r['stance']['psi'] == 0. and r['stance']['e'] == 0.: s['nominal_ok'].append(r['stance']['d'])
    out.write_text(json.dumps(dict(schema='run8_ik', operational=False, n_jobs=len(jobs), summary=summ, rows=rows, elapsed_s=round(time.time() - t0, 1)), indent=1))
    print(json.dumps({k: v['nominal_ok'] for k, v in summ.items()}, indent=0))


def _fcl_job(a):
    key, k, x_c, y_c, kind = a; g, dz = parse(key)
    return dict(C2.fcl_eval(combo(g, dz), 'F', k, x_c, y_c), combo=key, cand='F', stance=k, x_c=x_c, y_c=y_c, kind=kind)


def _tol_job(a):
    key, k = a; g, dz = parse(key); r = C2._tol_job((combo(g, dz), 'F', k)); r['combo'] = key; return r


def stage_fcl(run, workers=22):
    run, pre = check(run); out = out_path(run, 'fcl.json'); t0 = time.time()
    ik = json.loads((run / 'ik.json').read_text()); plan = {}
    for r in ik['rows']:
        if r['best']: plan.setdefault((r['combo'], r['stance']['front_x']), []).append(r)
    jobs = [(c, r['stance'], r['best']['x_c'], r['best']['y_c'], 'nominal') for (c, fx), rs in plan.items() for r in rs
            if r['stance']['psi'] == 0. and r['stance']['e'] == 0. and round(r['stance']['d'] * 100) % 2 == 0]
    with ProcessPoolExecutor(workers) as ex: rows = list(ex.map(_fcl_job, jobs))
    cj = []
    skip = ('item_fingers', 'body_bin', 'released_item_fingers', 'fall_item_walls')
    for (c, fx), rs in plan.items():
        good = [x for x in rows if x.get('passed') and x['combo'] == c and x['stance']['front_x'] == fx]
        if not good: continue
        best = max(good, key=lambda x: min(v['min_m'] for kk, v in x['worst'].items() if kk not in skip))
        for psi in (-.20, .20):
            for e in (-.06, .06):
                k = dict(best['stance'], psi=psi, e=e); m = [r for r in rs if r['stance'] == k]
                if m: cj.append((c, k, m[0]['best']['x_c'], m[0]['best']['y_c'], 'corner'))
    tj = [(r['combo'], r['stance']) for r in rows if r.get('passed')]
    with ProcessPoolExecutor(workers) as ex:
        crow = list(ex.map(_fcl_job, cj)); trow = list(ex.map(_tol_job, tj))
    summ = {}
    for r in rows:
        s = summ.setdefault(f"F|{r['combo']}|front{r['stance']['front_x']}", dict(n=0, passed=[], failed=[], j3_tol={}))
        s['n'] += 1; (s['passed'] if r.get('passed') else s['failed']).append(r['stance']['d'])
    for t in trow: summ[f"F|{t['combo']}|front{t['stance']['front_x']}"]['j3_tol'][str(t['stance']['d'])] = t['j3_tol']
    for r in crow: summ[f"F|{r['combo']}|front{r['stance']['front_x']}"].setdefault('corners', []).append(bool(r.get('passed')))
    out.write_text(json.dumps(dict(schema='run8_fcl', operational=False, n_jobs=len(jobs), summary=summ, rows=rows, corners=crow, j3=trow,
                                   elapsed_s=round(time.time() - t0, 1)), indent=1))
    print(json.dumps({k: dict(passed=v['passed'], failed=v['failed']) for k, v in summ.items()}, indent=0))


def _look_job(row):
    """R7._look_job with the (g, dz) combo."""
    import drive_pose_v2_search as V1
    k, x_c, y_c = row['stance'], row['x_c'], row['y_c']; g, dz = parse(row['combo']); c = combo(g, dz)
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
    cen_ma = V1.current(c0)[0]; tried = []; look = None
    for d1, d4 in L5.order():
        q = [c0[0] + d1, c0[1], c0[2], c0[3] + d4]
        if not lo4 <= q[3] <= hi4 or not vis.floor(q, st, xy)['ok']: continue
        if len(tried) >= L5.LOOK_FCL_MAX: continue
        ma = V1.current(q)[0]; rec = dict(dj1=d1, dj4=d4, current_ma=round(ma), current_x1p5=round(ma * 1.5), centre_current_ma=round(cen_ma))
        if ma * 1.5 > L5.CURRENT_CAP_MA: rec.update(passed=False, reason='current'); tried.append(rec); continue
        sw = L5.swing_fcl(c, 'F', st, q, q_in); rec.update(sw); tried.append(rec)
        if sw['passed']: look = rec; break
    out.update(look=look, look_tried=tried)
    return out


def stage_look(run, workers=20):
    run, pre = check(run); out = out_path(run, 'look.json'); t0 = time.time()
    fc = json.loads((run / 'fcl.json').read_text())
    rows = [r for r in fc['rows'] if r.get('passed') and R7.nominal69(r['stance'])]
    with ProcessPoolExecutor(workers) as ex: res = list(ex.map(_look_job, rows))
    summ = {}
    for r in res:
        s = summ.setdefault(r['combo'], dict(rows=0, centre_floor=0, look=0, tag=0))
        s['rows'] += 1; s['centre_floor'] += r['floor_centre']['ok']; s['look'] += r['look'] is not None; s['tag'] += r['tag_ok_both_depths']
    out.write_text(json.dumps(dict(schema='run8_look', operational=False, summary=summ, rows=res, elapsed_s=round(time.time() - t0, 1)), indent=1))
    print(json.dumps(summ, indent=1))


def _rob_job(a):
    row, lvl, sp, se = a; g, dz = parse(row['combo']); c = combo(g, dz); k = dict(row['stance'])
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
    out.write_text(json.dumps(dict(schema='run8_robust', operational=False, summary=summ,
                                   results={f'{k[0]}|{k[1]:.2f}': v for k, v in results.items()}, elapsed_s=round(time.time() - t0, 1)), indent=1))
    print(json.dumps({k: (v['robust_tol'], v['dj4_nonzero_used']) for k, v in summ.items()}, indent=1))


def stage_path(run, workers=20):
    run, pre = check(run); out = out_path(run, 'path.json'); t0 = time.time()
    import se2_fixture_v2 as F
    ld = lambda n: json.loads((run / n).read_text())
    m3 = ld('m3.json')['rows']; e1_ok = {k: v['e1']['inside'] for k, v in m3.items()}
    sets, vis = R7.build_sets(ld('ik.json'), ld('fcl.json'), ld('look.json'), ld('robust.json'), e1_ok)
    layout = json.loads(F.LAYOUT_PATH.read_text()); jobs = []
    for rule in ('base', 'robust'):
        if not sets[rule]: continue
        base = dict(maps_dir=pre['maps_dir'], env_json=str(RUN['run3'] / 'm3/envelopes_v2p.json'), sets=sets[rule], vis=vis, lattice='bin_aligned', rule=rule)
        for L in 'ABC':
            jobs.append(dict(base, letter=L))
            for p in F.perturbations(layout['fit_perturbations']['robust_03']):
                if p != (0., 0., 0.): jobs.append(dict(base, letter=L, pert=list(p)))
    F.reach_table()
    with ProcessPoolExecutor(workers) as ex: rows = list(ex.map(R7._path_job, jobs))
    summ = {}
    for rule in ('base', 'robust'):
        for g, dz in combos():
            c = ckey(g, dz); s = summ.setdefault(rule, {}).setdefault(c, {})
            for L in 'ABC':
                nm = [r for r in rows if r['rule'] == rule and r['letter'] == L and not r['pert']]
                per = [r for r in rows if r['rule'] == rule and r['letter'] == L and r['pert']]
                cnt = lambda r: r['bins']['pack'].get('strict', {}).get('F', {}).get(c, 0)
                s[L] = dict(nominal_states=cnt(nm[0]) if nm else 0, perturbed_any=sum(cnt(r) > 0 for r in per), n_pert=len(per))
    out.write_text(json.dumps(dict(schema='run8_path', operational=False, allowed={r: {k: sorted(v) for k, v in S.items()} for r, S in sets.items()},
                                   e1_ok=e1_ok, summary=summ, rows=rows, elapsed_s=round(time.time() - t0, 1)), indent=1))
    print(json.dumps({r: {c: {L: v['nominal_states'] for L, v in x.items()} for c, x in S.items()} for r, S in summ.items()}, indent=1))


def stage_verdict(run):
    run, pre = check(run); out = out_path(run, 'verdict.json')
    ld = lambda n: json.loads((run / n).read_text())
    m3, z2, path, q2, z2t = ld('m3.json')['rows'], ld('z2.json')['summary'], ld('path.json')['summary'], ld('q2.json')['summary'], ld('z2t.json')['summary']
    res = {}
    for g, dz in combos():
        c = ckey(g, dz); pr = path.get('robust', {}).get(c, {L: dict(nominal_states=0) for L in 'ABC'})
        v, why = R7.verdict_for(m3[c], z2[c], pr)
        res[c] = dict(verdict=v, reasons=why, k2={k: m3[c]['k2'][k]['item_robot'] for k in m3[c]['k2']}, z2=z2[c],
                      path_base=path.get('base', {}).get(c), path_robust=pr, stability='grip stability (slip/rotation) unverified, real test required')
    t = {k: dict(z3=v['z3'], window=v['window'], fail_counts=v['fail_counts'],
                 t_grasp='evidence' if v['z3'] == 'candidate_if_measured' else 'no grasp evidence') for k, v in z2t.items()}
    out.write_text(json.dumps(dict(schema='run8_verdict', operational=False, rule=RULE['verdict'], per_combo=res, t_grasp=t, q2=q2,
                                   grade='nominal; a candidate stays HOLD (fail-closed) until measured'), indent=1))
    print(json.dumps({k: (v['verdict'], v['reasons']) for k, v in res.items()}, indent=1)); print(json.dumps(t, indent=1))


STAGES = dict(m3=stage_m3, z2=stage_z2, z2t=stage_z2t, q2=stage_q2, ik=stage_ik, fcl=stage_fcl, look=stage_look, robust=stage_robust,
              path=stage_path, verdict=stage_verdict)

if __name__ == '__main__':
    a = sys.argv
    if len(a) < 3: raise SystemExit(__doc__)
    if a[1] == 'prereg': prereg(a[2])
    elif a[1] in STAGES: STAGES[a[1]](a[2])
    else: raise SystemExit(__doc__)
