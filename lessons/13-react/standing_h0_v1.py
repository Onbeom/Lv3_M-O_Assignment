"""Lv3 L3-35 O4 (Q1~Q3, (i)~(iv)) + L3-36 Q1/Q4: standing item horizontal grasp ("h0", tool angle ~0). Model only:
no ROS, no device, no GPU, operational=False. Design: STANDING_GRASP_H0_DESIGN.md. Originals (approach_r6 e302f7ab,
recycle_grasp_candidate d3269d29, grasp_depth_gate(_v2), d5_drop_contract_v1) are imported or read, never modified.

Stages (python3 standing_h0_v1.py RUN_DIR STAGE):
  prereg  RUN_DIR/prereg.json (new folder; this file's SHA, the d5 v2 SHA, the selection rule)
  grasp   (i)+Q1: for item x frac x phi x bearing x r: pre-grasp (pad .06 back along the radial direction, fingers open)
          -> straight horizontal approach (<= .005 m, joint step <= .05) -> close -> vertical lift .02. FCL with the floor
          (z < 0 box), the target item (fixed in the world), the robot and the three lidar housings.
          pass = arm/fingers-floor >= .010, arm(not fingers)-item >= .010, open fingers-item >= .003 on every approach
          sample before the grasp (Q1: fingers never push the item first) and >= 0 at the grasp sample (opening
          wide enough, nominal URDF opening: B4 unmeasured), lidar >= .010, lifted item-robot (not fingers) >= .010.
  carry   K2' (item-robot >= .010, lidar >= .010) over drive_v2 j1 +-1.0 (9 points) at depth 0, per item x frac x phi
  d5      F front entrance (d5_drop_contract_v2 solve + fcl_eval, tutor bin) at front .069, psi 0, e 0, d .04..16 (.02)
  select  (iv) + Q2 by the pre-registered rule (SELECT below), writes select.json
Q3 (re-observation before the straight approach) is a runtime rule, implemented later in a new file (approach_r6 R2
freshness: age <= .5 s, position change <= .02 m), not computed here.
"""
import hashlib, json, math, subprocess, sys, tempfile, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(HERE))
import d5_drop_contract_v2 as C2            # patches d5_drop_contract_v1.PREREG in memory (tutor bin); files unchanged
C1 = C2.C1

SCHEMA = 'standing_h0_v1'
ITEMS = ['coke250', 'pokeball_soda220', 'chocoemong190_50y', 'chocoemong190_37y']
PREREG = dict(
    schema=SCHEMA + '_prereg',
    source='Lv3 L3-35 O4 (Q1~Q3, (iv) rule in prereg) + L3-36 Q1 (coke standing h0 accepted by the user 2026-12-06) + Q4',
    items=ITEMS, frac=[.75, .80, .85, .90],
    frac_caps=dict(all='finger link origin z vs item top reported per row (not enforced; finger mesh top not modelled)', pokeball_soda220=.80,
                   pokeball_note='Lv3 L3-36 Q4: neck start nominal .85 h minus margin .05 h (unmeasured)'),
    phi=[-.10, -.05, -.03, 0., .03, .05, .10], bearing=[-.10, 0., .10], r_m=[.18, .42, .01],
    approach_modes=['vertical', 'radial', 'base'],
    approach_mode_note='vertical: fingers open, tool angle phi, descend .06 straight down onto the item (arm only); radial: '
                       '.06 straight horizontal along the j1 radial direction (arm only); base: arm fixed at the grasp pose, '
                       'the base drives .06 straight forward (item moves -x in the base frame). Preference order = list order.',
    pregrasp_back_m=.06, approach_step_m=.005, joint_step_max_rad=.05, lift_m=.02, grip_open=.019, grip_closed=.01,
    floor_box=dict(size=[2., 2., .05], top_z=0.),
    pass_m=dict(floor=.010, arm_item=.010, finger_item_approach=.003, finger_item_grasp=.0001, lidar=.010, lifted_item_robot=.010, arm=.010),
    carry=dict(j1_offsets=[-1.0, -.75, -.5, -.25, 0., .25, .5, .75, 1.0], depth_m=0., pass_m=.010),
    d5=dict(front_x=.069, d_m=[.04, .16, .02], psi=0., e=0., source='d5_drop_contract_v2 solve+fcl_eval (tutor bin)'),
    q2=dict(base_err_m=.03, base_err_deg=1., rule='robust if the contiguous feasible r interval around the chosen r has '
            'width >= .06 (+-.03) at bearing 0 and at both bearing +-.10 some r is feasible (j1 absorbs bearing); '
            'else "nominal feasible, execution uncertain"'),
    SELECT=dict(
        mode='per item: the first approach mode (approach_modes order) for which frac+tol below give an available h0; '
             'every mode is reported',
        frac='per item and mode: frac (within caps) with the widest contiguous r interval at phi 0, bearing 0; tie -> larger '
             'minimum floor clearance; tie -> lower frac',
        tol='per item at the selected frac: the widest tol in [.10, .05, .03] such that every phi sample with |phi| <= tol '
            'passes grasp (some r at bearing 0), carry (K2\') and d5 (some d passes FCL); none -> h0 not available for the item',
        no_change='results do not change this rule (Lv3 L3-35 O4 iv)'),
    adoption='calculation only; contract adoption after results + Lv3; gripper opening B4 unmeasured (nominal URDF)',
)


def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def prereg_sha(): return hashlib.sha256(json.dumps(PREREG, sort_keys=True).encode()).hexdigest()


def check_run(run):
    p = Path(run) / 'prereg.json'
    if not p.exists(): raise SystemExit('prereg.json missing')
    d = json.loads(p.read_text())
    if d['prereg_sha256'] != prereg_sha() or d['script_sha256'] != sha(__file__) or d['d5v2_sha256'] != sha(C2.__file__):
        raise SystemExit('changed after pre-registration: close this run, open a new one')
    return d


# ---------------------------------------------------------------- FCL (raw pairs, own categories)
def fcl_pairs(q, grip, extra):
    from capture_limits_fcl import BIN
    keep = C1.robot_text(q, grip)
    blocks = ['\n'.join(keep[i:i + 2]) + '\n' for i in range(0, len(keep), 2)] + list(C1.lidar_blocks().values()) + [b for _, b in extra]
    with tempfile.TemporaryDirectory(prefix='p3-h0-') as t:
        p = Path(t) / 'g.txt'; p.write_text(f'{len(blocks)}\n' + ''.join(blocks))
        r = subprocess.run([str(BIN), str(p)], text=True, capture_output=True, timeout=120, check=True)
    return [(x['a'][0], x['b'][0], x['min_distance_m']) for x in json.loads(r.stdout)['pairs']]


FING = {'gripper_left_link', 'gripper_right_link'}


def categorize(pairs):
    from capture_limits_fcl import ARM, relevant
    cat = {}
    def put(k, d, pr):
        if k not in cat or d < cat[k][0]: cat[k] = (d, pr)
    for a, b, d in pairs:
        s = {a, b}; pr = f'{a}~{b}'
        lid = [n for n in s if n.startswith('lidar')]
        if lid:
            o = next(iter((s - set(lid)) or {lid[0]}))
            if o in ARM or o == 'link1' or o == 'item': put('lidar', d, pr)
            continue
        if 'floor' in s:
            o = next(iter(s - {'floor'}))
            if o in ARM or o in ('link1', 'end_effector_link'): put('floor', d, pr)
            continue
        if 'item' in s:
            o = next(iter(s - {'item'}))
            if o in FING: put('finger_item', d, pr)
            elif o in ('end_effector_link', 'dummy_mimic_fix'): continue
            else: put('arm_item', d, pr)
            continue
        if relevant(a, b): put('arm', d, pr)
    return {k: (round(v[0], 5), v[1]) for k, v in cat.items()}


def floor_block():
    f = PREREG['floor_box']; T = np.eye(4); T[2, 3] = f['top_z'] - f['size'][2] / 2
    return ('floor', C1.box_block('floor', f['size'], T))


# ---------------------------------------------------------------- (i) + Q1
def combo(item, phi, frac): return dict(item=item, posture='standing', phi_g=phi, frac=frac)


def grasp_job(a):
    mode, item, frac, phi, bear, r = a; P = PREREG; it = C1.PREREG['items'][item]
    import arm_ik
    l1 = C1.link1_xyz(); ax = l1[0] + arm_ik.SHOULDER[0]
    c = combo(item, phi, frac); L = C1.item_local(it, 'standing', phi, frac, 0.)
    pts = C1.item_points(it) @ L[:3, :3].T + L[:3, 3]
    R = C1.rot_y(phi); gz = -(pts @ R.T)[:, 2].min()                  # ee height so the item bottom is on the floor
    ub = np.array([math.cos(bear), math.sin(bear)])
    ee = lambda rr, dz=0.: (ax + rr * ub[0], l1[1] + rr * ub[1], gz + dz)
    out = dict(mode=mode, item=item, frac=frac, phi=phi, bearing=bear, r=r)
    qg = C1.ik_ee(ee(r), phi)
    if qg is None: return dict(out, ok=False, reason='ik_grasp')
    Titem = C1.ee_T(qg) @ L; iblk = ('item', C1.item_block('item', it, Titem)); fl = floor_block()
    seq = []
    n = math.ceil(P['pregrasp_back_m'] / P['approach_step_m']); prev = None; B = P['pregrasp_back_m']
    for i in range(n, -1, -1):
        f = B * i / n
        if mode == 'base':
            q = qg; Ti = Titem.copy(); Ti[0, 3] += f                          # item ahead of its final place (base frame)
            extra = [fl, ('item', C1.item_block('item', it, Ti))]
        else:
            q = C1.ik_ee(ee(r - f) if mode == 'radial' else ee(r, f), phi); extra = [fl, iblk]
            if q is None: return dict(out, ok=False, reason='ik_approach')
            if prev is not None and max(abs(x - y) for x, y in zip(q, prev)) > P['joint_step_max_rad']: return dict(out, ok=False, reason='joint_jump')
        seq.append(('approach' if i else 'grasp', q, P['grip_open'], extra)); prev = q
    nl = 2
    for i in range(1, nl + 1):
        q = C1.ik_ee(ee(r, P['lift_m'] * i / nl), phi)
        if q is None: return dict(out, ok=False, reason='ik_lift')
        seq.append(('lift', q, P['grip_closed'], [fl, ('item', C1.item_block('item', it, C1.ee_T(q) @ L))]))
    worst = {}
    for ph, q, g, extra in seq:
        cat = categorize(fcl_pairs(q, g, extra))
        for k, (d, pr) in cat.items():
            kk = k if ph != 'lift' or k not in ('arm_item', 'finger_item') else ('lifted_item_robot' if k == 'arm_item' else None)
            if kk is None: continue
            if kk == 'finger_item': kk = 'finger_item_' + ('grasp' if ph == 'grasp' else 'approach')
            if kk not in worst or d < worst[kk][0]: worst[kk] = (d, pr, ph)
    pm = P['pass_m']
    need = dict(floor=pm['floor'], arm_item=pm['arm_item'], finger_item_approach=pm['finger_item_approach'],
                finger_item_grasp=pm['finger_item_grasp'], lidar=pm['lidar'], lifted_item_robot=pm['lifted_item_robot'], arm=pm['arm'])
    fails = [k for k, v in need.items() if k in worst and worst[k][0] < v]
    # finger top vs item top
    fz = max(float(np.max(C1.tree().transform(f, C1.pos(qg, P['grip_open']), root='base_footprint')[2, 3])) for f in FING)
    top = float(Titem[2, 3] + it['h'] / 2)
    return dict(out, ok=not fails, fails=fails, worst={k: dict(min_m=v[0], pair=v[1], phase=v[2]) for k, v in worst.items()},
                finger_origin_z=round(fz, 4), item_top_z=round(top, 4), q_grasp=[round(v, 4) for v in qg])


def frac_ok(item, frac):
    cap = PREREG['frac_caps'].get(item)
    return cap is None or frac <= cap + 1e-9


def stage_grasp(run, workers=22):
    check_run(run); out = Path(run) / 'grasp.json'; P = PREREG; lo, hi, st = P['r_m']
    jobs = [(m, it, f, p, b, round(float(r), 3)) for m in P['approach_modes'] for it in P['items'] for f in P['frac'] if frac_ok(it, f) for p in P['phi']
            for b in P['bearing'] for r in np.arange(lo, hi + 1e-9, st)]
    t0 = time.time()
    with ProcessPoolExecutor(workers) as ex:
        rows = list(ex.map(grasp_job, jobs, chunksize=4))
    summ = {}
    for r in rows:
        k = f"{r['mode']}|{r['item']}|f{r['frac']}|phi{r['phi']}|b{r['bearing']}"
        s = summ.setdefault(k, dict(ok_r=[], reasons={}))
        if r['ok']: s['ok_r'].append(r['r'])
        else:
            for x in ([r['reason']] if 'reason' in r else r['fails']): s['reasons'][x] = s['reasons'].get(x, 0) + 1
    out.write_text(json.dumps(dict(schema=SCHEMA + '_grasp', script_sha256=sha(__file__), n=len(jobs), summary=summ, rows=rows,
                                   elapsed_s=round(time.time() - t0, 1)), indent=1))
    print(json.dumps({k: (v['ok_r'][:1] + v['ok_r'][-1:], len(v['ok_r'])) for k, v in summ.items() if 'b0.0' in k}, indent=0)[:6000])
    print('elapsed', round(time.time() - t0))


# ---------------------------------------------------------------- carry K2' and D5
def carry_job(a):
    item, frac, phi = a; P = PREREG['carry']; it = C1.PREREG['items'][item]
    import drive_pose_contract_v2 as D2
    c0 = list(D2.CENTER_LOGICAL); worst = {}
    for o in P['j1_offsets']:
        q = [c0[0] + o] + c0[1:]
        T = C1.ee_T(q) @ C1.item_local(it, 'standing', phi, frac, P['depth_m'])
        r = C1.fcl(q, C1.PREREG['drop']['grip_closed'], [('item', C1.item_block('item', it, T))])
        for k, v in r.items():
            if k == 'item_robot' or k.startswith('lidar'):
                if k not in worst or v['min_m'] < worst[k]['min_m']: worst[k] = dict(v, j1=round(q[0], 4))
    return dict(item=item, frac=frac, phi=phi, worst=worst, ok=all(v['min_m'] >= P['pass_m'] for v in worst.values()))


def d5_job(a):
    item, frac, phi, d = a; P = PREREG['d5']
    c = combo(item, phi, frac); k = dict(front_x=P['front_x'], d=d, psi=P['psi'], e=P['e'])
    best, reasons = C2.solve(c, 'F', k)
    if not best: return dict(item=item, frac=frac, phi=phi, d=d, ok=False, reasons=reasons)
    r = C2.fcl_eval(c, 'F', k, best['x_c'], best['y_c'])
    return dict(item=item, frac=frac, phi=phi, d=d, ok=bool(r.get('passed')), best=best,
                worst={kk: v['min_m'] for kk, v in r.get('worst', {}).items()})


def stage_carry(run, workers=22):
    check_run(run); P = PREREG
    jobs = [(it, f, p) for it in P['items'] for f in P['frac'] if frac_ok(it, f) for p in P['phi']]
    with ProcessPoolExecutor(workers) as ex:
        rows = list(ex.map(carry_job, jobs))
    (Path(run) / 'carry.json').write_text(json.dumps(dict(schema=SCHEMA + '_carry', script_sha256=sha(__file__), rows=rows), indent=1))
    print(sum(r['ok'] for r in rows), '/', len(rows))


def stage_d5(run, workers=22):
    check_run(run); P = PREREG; lo, hi, st = P['d5']['d_m']; t0 = time.time()
    jobs = [(it, f, p, round(float(d), 3)) for it in P['items'] for f in P['frac'] if frac_ok(it, f) for p in P['phi']
            for d in np.arange(lo, hi + 1e-9, st)]
    with ProcessPoolExecutor(workers) as ex:
        rows = list(ex.map(d5_job, jobs))
    (Path(run) / 'd5.json').write_text(json.dumps(dict(schema=SCHEMA + '_d5', script_sha256=sha(__file__), rows=rows,
                                                      elapsed_s=round(time.time() - t0, 1)), indent=1))
    s = {}
    for r in rows:
        if r['ok']: s.setdefault(f"{r['item']}|f{r['frac']}|phi{r['phi']}", []).append(r['d'])
    print(json.dumps(s, indent=0)[:5000]); print('elapsed', round(time.time() - t0))


# ---------------------------------------------------------------- select (iv) + Q2
def intervals(rs, step):
    rs = sorted(rs); out = []
    for r in rs:
        if out and r - out[-1][1] <= step + 1e-9: out[-1][1] = r
        else: out.append([r, r])
    return out


def select(grasp, carry, d5):
    P = PREREG; st = P['r_m'][2]
    g = {}
    for r in grasp['rows']:
        if r['ok']: g.setdefault((r['mode'], r['item'], r['frac'], r['phi'], r['bearing']), []).append(r)
    cy = {(r['item'], r['frac'], r['phi']): r['ok'] for r in carry['rows']}
    dd = {}
    for r in d5['rows']:
        if r['ok']: dd.setdefault((r['item'], r['frac'], r['phi']), []).append(r['d'])
    res = {}
    for item in P['items']:
        per = {}
        for mode in P['approach_modes']:
            per[mode] = one(mode, item, g, cy, dd, P, st)
        chosen = next((m for m in P['approach_modes'] if per[m]['available']), None)
        res[item] = dict(chosen_mode=chosen, **(per[chosen] if chosen else dict(available=False)), modes=per)
    return res


def one(mode, item, g, cy, dd, P, st):
    best = None
    for f in [f for f in P['frac'] if frac_ok(item, f)]:
        rows = g.get((mode, item, f, 0., 0.), [])
        if not rows: continue
        iv = max(intervals([r['r'] for r in rows], st), key=lambda x: x[1] - x[0])
        fmin = min(r['worst'].get('floor', dict(min_m=9))['min_m'] for r in rows if iv[0] - 1e-9 <= r['r'] <= iv[1] + 1e-9)
        keyv = (round(iv[1] - iv[0], 3), fmin, -f)
        if best is None or keyv > best[0]: best = (keyv, f, iv)
    if best is None: return dict(available=False, reason='no frac feasible at phi 0 bearing 0')
    _, f, iv = best; width = round(iv[1] - iv[0], 3)
    bear_ok = all(g.get((mode, item, f, 0., b)) for b in P['bearing'])
    tol = None; detail = {}
    for t in (.10, .05, .03):
        ph = [p for p in P['phi'] if abs(p) <= t + 1e-9]
        chk = {p: dict(grasp=bool(g.get((mode, item, f, p, 0.))), carry=bool(cy.get((item, f, p))), d5=sorted(dd.get((item, f, p), []))) for p in ph}
        detail[str(t)] = chk
        if all(v['grasp'] and v['carry'] and v['d5'] for v in chk.values()):
            tol = t; break
    return dict(available=tol is not None, frac=f, r_interval=iv, r_width=width,
                q2='robust' if (width >= .06 - 1e-9 and bear_ok) else 'nominal feasible, execution uncertain',
                bearing_all_ok=bear_ok, phi_tol=tol, detail=detail, gripper_opening='B4 unmeasured (nominal URDF)')


def stage_select(run):
    check_run(run); R = Path(run)
    res = select(*(json.loads((R / f).read_text()) for f in ('grasp.json', 'carry.json', 'd5.json')))
    (R / 'select.json').write_text(json.dumps(dict(schema=SCHEMA + '_select', rule=PREREG['SELECT'], q2_rule=PREREG['q2'], result=res), indent=1))
    print(json.dumps({k: {kk: v.get(kk) for kk in ('chosen_mode', 'available', 'frac', 'r_interval', 'q2', 'phi_tol')} for k, v in res.items()}, indent=1))
    print(json.dumps({k: {m: (x['available'], x.get('frac'), x.get('r_interval'), x.get('phi_tol')) for m, x in v['modes'].items()} for k, v in res.items()}, indent=1))


def stage_prereg(run):
    run = Path(run)
    if run.exists(): raise SystemExit('run folder exists')
    run.mkdir(parents=True)
    import arm_ik, drive_pose_contract_v2 as D2
    from capture_limits_fcl import URDF, BIN
    rec = dict(PREREG, prereg_sha256=prereg_sha(), script_sha256=sha(__file__), d5v2_sha256=sha(C2.__file__), d5v1_sha256=sha(C1.__file__),
               urdf_sha256=sha(URDF), fcl_binary_sha256=sha(BIN), lim_r6=arm_ik.LIM_R6,
               drive_contract=dict(id=D2.CONTRACT_ID, sha=D2.contract_sha()), written_unix=time.time(), operational=False)
    (run / 'prereg.json').write_text(json.dumps(rec, indent=1)); print('prereg', rec['prereg_sha256'][:12])


if __name__ == '__main__':
    run, stage = sys.argv[1], sys.argv[2]
    dict(prereg=stage_prereg, grasp=stage_grasp, carry=stage_carry, d5=stage_d5, select=stage_select)[stage](run)
