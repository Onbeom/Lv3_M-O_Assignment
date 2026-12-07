#!/usr/bin/env python3
"""run5 (Lv3 L3-40 M1 W1~W6, M3): stage-2 floor visibility from "drive_v2 centre OR a pre-registered look pose",
all visibility checks with the carried item's occlusion. Calculation only, operational=False.
This file is the RULE FILE of run5: its SHA goes into RUN5/prereg.json before `look`/`path`. Editing it after the
prereg closes run5 (new run folder). run3 / run4 / v1~v3 files are read only.

Inputs (by SHA, not recomputed): run3 d5/ik.json, d5/fcl.json (rows with release targets x_c/y_c, J3 tolerances),
run3 m3/envelopes_v2p.json; the path planner is run4's bin_aligned lattice (d5_drop_path_v3.job, unchanged).

Rules (fixed here):
  item mask (M3)   every visibility test (tag corners, stage-2 floor, stage-1 floor) masks the robot (URDF collision,
                   grip .01) AND the carried item (convex hull of its surface points, rigid w.r.t. the wrist camera).
  look grid (W2)   q = drive_v2 centre + (dj1, 0, 0, dj4), dj1 in [-1.0, 1.0] step .05 (carry rule centre +-1.0),
                   dj4 in {0, +.05}; order: dj4 0 first, then |dj1| ascending, negative first on ties; dj4 within the
                   drive contract limit LIM_OMX (LIM_R6 does not apply to drive poses: validate_arm_for_drive, L3-25 R1;
                   reported), static current x1.5 <= 900 mA (existing receipt cap) and reported against the centre.
  look pass (W1,W4) floor 4 corners visible (in image 40 px inset, not wall-blocked, not robot/item-occluded) AND
                   FCL >= .01 on: the look pose, the swing centre -> look (joint-linear <= .05 rad) and look -> q_in
                   (joint-linear <= .05; T/TL: tool-angle path as run3) with robot + carried item + tutor bin boxes +
                   lidar 75/83/91. Categories gated: arm, arm_bin, item_bin, item_robot (= K2'), lidarNN.
                   item_fingers (held item) is not gated; body_bin is reported (the base does not move; docking path
                   checks it). The rest of the drop sequence (q_in onward) is run3's, already passed.
                   FCL is tried on at most LOOK_FCL_MAX visibility-passing candidates per row, in the order above; the
                   first passing candidate is the row's look pose.
  stage 2 (strict) tag both depths (item mask) AND (centre floor visible with item mask OR look pass) AND J3 (run3)
                   AND IK/FCL neighbours (run3) AND stage-1 floor visible (item mask) at d1 snapped to .02.
  variants         strict (rule above), strict_centre (centre only, item mask: separates the look effect from M3),
                   no_tag and direct_ref as run4 (direct_ref with the item-masked tag).
  runtime (W3, design only, not computed): the floor frame comes from the same stop after docking; base motion 0
                   between that frame and the release; R2 freshness and D1~D4 invalidation apply; a new lidar obstacle
                   during look -> drop transition stops the arm.
Run: python3 d5_drop_look_v1.py prereg RUN3_DIR RUN4_DIR RUN5_DIR MAPS_DIR
     python3 d5_drop_look_v1.py look RUN5_DIR
     python3 d5_drop_look_v1.py path RUN5_DIR
"""
import hashlib, json, math, sys, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE / 'nav_cfg/real_maps'))
import d5_drop_contract_v1 as C1
import d5_drop_contract_v2 as C2
import drive_pose_contract_v2 as D2

DJ1 = [round(-1.0 + .05 * i, 2) for i in range(41)]
DJ4 = [0., .05]
LOOK_FCL_MAX = 8
CURRENT_CAP_MA = 900.
GATED = ('arm', 'arm_bin', 'item_bin', 'item_robot', 'lidar75', 'lidar83', 'lidar91')
RULE = dict(schema='d5_drop_look_rule_v1', dj1=[-1.0, 1.0, .05], dj4=DJ4, order='dj4 0 first, |dj1| asc, negative first',
            look_fcl_max=LOOK_FCL_MAX, current_cap_ma_x1p5=CURRENT_CAP_MA, fcl_pass_m=C1.PREREG['fcl_pass_m'], gated=list(GATED),
            joint_step_max_rad=C1.PREREG['drop']['joint_step_max_rad'], item_mask=True,
            variants=['strict', 'strict_centre', 'no_tag', 'direct_ref'], lattice='run4 bin_aligned (d5_drop_path_v3.job)')


def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def order():
    out = []
    for d4 in DJ4:
        for d1 in sorted(DJ1, key=lambda v: (abs(v), v)):
            if d4 == 0. and d1 == 0.: continue
            out.append((d1, d4))
    return out


def combo_dict(key):
    parts = key.split('/'); it, post, g = parts[0], parts[1], float(parts[2][1:])
    if len(parts) == 4 and parts[3].startswith('pd'):
        return dict(item=it, posture='lying', phi_g=g, frac=C2.PREREG['standing_frac'], pd=float(parts[3][2:]), mode='T')
    return next(dict(c) for c in C1.combos() if C1.ckey(c) == key)


def item_local(c):
    return C2.item_L(c) if c.get('mode') == 'T' else C1.item_local(C1.PREREG['items'][c['item']], c['posture'], c['phi_g'], c['frac'], 0.)


class Vis:
    """Visibility with robot + carried-item mask (M3)."""
    def __init__(self, c):
        import drive_pose_v2_search as V1
        self.V1, self.M = V1, V1.model(); self.c = c
        it = C2.PREREG['items'][c['item']]; self.P = C1.item_points(it, 48); self.L = item_local(c)

    def mask(self, q):
        import cv2
        T = self.M.cam(q); m = self.M.mask(q, T).copy()
        Ti = self.M.tree.transform('end_effector_link', self.M.pos(q), root='base_footprint') @ self.L
        w = self.P @ Ti[:3, :3].T + Ti[:3, 3]; u, v, z = self.V1.project(T, self.M.K, w)
        if (z > .01).sum() >= 3:
            cv2.fillPoly(m, [cv2.convexHull(np.clip(np.c_[u, v][z > .01], -4000, 4000).astype(np.int32))], 1)
        return T, m

    def pts(self, q, st, pts_bin, walls):
        V1 = self.V1; Tb = C1.base_to_bin_T(st); Bb = np.linalg.inv(Tb)
        pw = pts_bin @ Bb[:3, :3].T + Bb[:3, 3]; T, m = self.mask(q)
        u, v, z = V1.project(T, self.M.K, pw)
        inimg = bool((z > .01).all() and (u >= V1.INSET).all() and (u <= V1.W - V1.INSET).all() and (v >= V1.INSET).all() and (v <= V1.H - V1.INSET).all())
        camb = Tb @ np.r_[T[:3, 3], 1]
        blocked = any(C1._seg_hits_box(camb[:3], p, cen, size) for p in pts_bin for cen, size in walls)
        occ = inimg and bool(any(m[int(vv), int(uu)] for uu, vv in zip(u, v)))
        return dict(in_image=inimg, wall_blocked=blocked, occluded=occ, ok=bool(inimg and not blocked and not occ))

    def floor(self, q, st, xy):
        b = C1.PREREG['bin']; x0, x1, y0, y1 = xy
        pts = np.array([[x, y, b['floor_m']] for x in (x0, x1) for y in (y0, y1)])
        return self.pts(q, st, pts, [(cen, size) for n, size, cen in C1.bin_boxes() if n != 'bin_floor'])

    def tag(self, q, st):
        b = C1.PREREG['bin']; out = {}
        for depth in b['outer_depth_m']:
            s = b['tag']['size_m'] / 2; xb = depth - b['wall_m'] - 1e-3; zc = b['tag']['centre_h_m']
            corners = np.array([[xb, sy * s, zc + sz * s] for sy in (-1, 1) for sz in (-1, 1)])
            out[depth] = self.pts(q, st, corners, [(cen, size) for n, size, cen in C1.bin_boxes(depth=depth) if n != 'bin_back'])
        return out


def poses3():
    c0 = list(D2.CENTER_LOGICAL)
    return {'centre': c0, 'look+': [c0[0] + D2.LOOK_THETA_RAD] + c0[1:], 'look-': [c0[0] - D2.LOOK_THETA_RAD] + c0[1:]}


def swing_fcl(c, cand, st, q_look, q_in):
    it = C1.PREREG['items'][c['item']]; L = item_local(c); Bi = np.linalg.inv(C1.base_to_bin_T(st)); js = C1.PREREG['drop']['joint_step_max_rad']
    bins = []
    for name, size, cen in C1.bin_boxes():
        T = np.eye(4); T[:3, 3] = cen; bins.append((name, C1.box_block(name, size, Bi @ T)))
    c0 = list(D2.CENTER_LOGICAL)
    path2 = C2.joint_path_tool(q_look, q_in, C2.PREREG['cand_T']['tool_step_max_rad']) if cand in ('T', 'TL') else C1.joint_path(q_look, q_in, js)
    qs = C1.joint_path(c0, q_look, js)[1:] + path2[1:-1]           # centre and q_in themselves were checked in run3
    worst = {}
    for q in qs:
        r = C1.fcl(q, C1.PREREG['drop']['grip_closed'], bins + [('item', C1.item_block('item', it, C1.ee_T(q) @ L))])
        for k, v in r.items():
            if k not in worst or v['min_m'] < worst[k]['min_m']: worst[k] = dict(v, q=[round(x, 4) for x in q])
    gate = {k: v for k, v in worst.items() if k in GATED}
    passed = all(v['min_m'] >= C1.PREREG['fcl_pass_m'] for v in gate.values())
    return dict(passed=bool(passed), n_samples=len(qs), worst=worst)


def _look_job(row):
    import drive_pose_v2_search as V1
    cand, k, key, x_c, y_c = row['cand'], row['stance'], row['combo'], row['x_c'], row['y_c']
    c = combo_dict(key); vis = Vis(c); st = C1.stance('F' if cand in ('T', 'TL') else cand, **k)
    fp = row['footprint']; xy = (fp['xmin'], fp['xmax'], fp['ymin'], fp['ymax'])
    P = poses3(); out = dict(cand=cand, stance=k, combo=key)
    tg = {pn: vis.tag(q, st) for pn, q in P.items()}
    out['tag_ok_both_depths'] = all(any(tg[pn][d]['ok'] for pn in P) for d in C1.PREREG['bin']['outer_depth_m'])
    out['tag'] = {pn: {str(d): v for d, v in x.items()} for pn, x in tg.items()}
    out['floor_centre'] = vis.floor(P['centre'], st, xy)
    s1 = []
    lo, hi, stp = C2.PREREG['stage1']['d1_m']
    for d1 in np.round(np.arange(lo, hi + 1e-9, stp), 3):
        k1, dl = C2.stage1_stance(k, float(d1))
        if dl <= 0: continue
        st1 = C1.stance('F' if cand in ('T', 'TL') else cand, **k1)
        f = {pn: vis.floor(q, st1, xy) for pn, q in P.items()}
        s1.append(dict(d1=float(d1), floor_ok=any(v['ok'] for v in f.values()), floor=f))
    out['stage1'] = s1
    ok, why, res = C2.seq_for(c, cand, st, x_c, y_c)
    if not ok: out.update(look=None, look_reason='seq_' + why); return out
    q_in = list(res['q_in']); c0 = list(D2.CENTER_LOGICAL); lo4, hi4 = D2.LIM_OMX[3]
    cen_ma = V1.current(c0)[0]; tried = []; vis_ok = 0; look = None
    for d1, d4 in order():
        q = [c0[0] + d1, c0[1], c0[2], c0[3] + d4]
        if not lo4 <= q[3] <= hi4: continue
        f = vis.floor(q, st, xy)
        if not f['ok']: continue
        vis_ok += 1
        if len(tried) >= LOOK_FCL_MAX: continue
        ma = V1.current(q)[0]
        rec = dict(dj1=d1, dj4=d4, current_ma=round(ma), current_x1p5=round(ma * 1.5), centre_current_ma=round(cen_ma),
                   lim_r6_j4=bool(C1.arm_ik.LIM_R6[3][0] <= q[3] <= C1.arm_ik.LIM_R6[3][1]) if hasattr(C1, 'arm_ik') else None)
        if ma * 1.5 > CURRENT_CAP_MA: rec.update(passed=False, reason='current'); tried.append(rec); continue
        sw = swing_fcl(c, cand, st, q, q_in); rec.update(sw); tried.append(rec)
        if sw['passed']: look = rec; break
    out.update(look=look, look_vis_candidates=vis_ok, look_tried=tried)
    return out


def check(run5):
    run5 = Path(run5).resolve(); pre = json.loads((run5 / 'prereg.json').read_text())
    if pre['rule_sha256'] != sha(__file__): raise SystemExit('rule file changed after prereg: close run5, open a new run')
    for k, v in pre['inputs'].items():
        if sha(v['path']) != v['sha256']: raise SystemExit(f'input {k} changed after prereg')
    return run5, pre


def prereg(run3, run4, run5, maps_dir):
    run5 = Path(run5); run5.mkdir(parents=True, exist_ok=True); p = run5 / 'prereg.json'
    if p.exists(): raise SystemExit('prereg.json exists (new folder for changes)')
    import d5_drop_path_v3 as P3, drive_pose_v2_search as V1
    run3, run4 = Path(run3).resolve(), Path(run4).resolve()
    files = {'run3/d5/ik.json': run3 / 'd5/ik.json', 'run3/d5/fcl.json': run3 / 'd5/fcl.json', 'run3/m3/envelopes_v2p.json': run3 / 'm3/envelopes_v2p.json',
             'run3/prereg.json': run3 / 'prereg.json', 'run4/prereg.json': run4 / 'prereg.json', 'run4/path/path.json': run4 / 'path/path.json',
             'd5_drop_path_v3': Path(P3.__file__), 'd5_drop_path_v2': Path(P3.P2.__file__), 'd5_drop_contract_v1': Path(C1.__file__),
             'd5_drop_contract_v2': Path(C2.__file__), 'drive_pose_contract_v2': Path(D2.__file__), 'drive_pose_v2_search': Path(V1.__file__)}
    doc = dict(schema='d5_drop_look_v1_prereg', source='Lv3 L3-40 M1 (W1~W6), M3; L3-39 K1 (bin_aligned)', rule=RULE,
               rule_file=str(Path(__file__).resolve()), rule_sha256=sha(__file__), run3=str(run3), run4=str(run4),
               maps_dir=str(Path(maps_dir).resolve()), inputs={k: dict(path=str(v.resolve()), sha256=sha(v)) for k, v in files.items()},
               report=['per row: centre floor (item mask), look pose found or not, tried candidates with FCL worst and current',
                       'path summary per variant x map x bin x cand (nominal states, perturbed n/26 separate)',
                       'W6: pet / coke changes vs run4 strict (look rule and item mask separated by strict_centre)'],
               written_unix=time.time())
    p.write_text(json.dumps(doc, indent=1)); print(p, sha(p))


def stage_look(run5):
    run5, pre = check(run5); out = run5 / 'look'; out.mkdir()
    fc = json.loads((Path(pre['run3']) / 'd5/fcl.json').read_text())
    nom = lambda s: s['front_x'] == .069 and s['psi'] == 0. and s['e'] == 0.
    rows = [r for r in fc['rows'] if r.get('passed') and nom(r['stance']) and r['cand'] in ('F', 'T', 'TL')]
    t0 = time.time()
    with ProcessPoolExecutor(20) as ex: res = list(ex.map(_look_job, rows))
    summ = {}
    for r in res:
        s = summ.setdefault(f"{r['cand']}|{r['combo']}", dict(rows=0, centre_floor=0, look=0, tag=0))
        s['rows'] += 1; s['centre_floor'] += r['floor_centre']['ok']; s['look'] += r['look'] is not None; s['tag'] += r['tag_ok_both_depths']
    (out / 'look.json').write_text(json.dumps(dict(schema='d5_drop_look_v1', operational=False, prereg_sha256=sha(run5 / 'prereg.json'),
        rule_sha256=sha(__file__), summary=summ, rows=res, elapsed_s=round(time.time() - t0, 1)), indent=1))
    print(json.dumps(summ, indent=1)); print('elapsed', round(time.time() - t0))


def build(run3, look):
    ik = json.loads((run3 / 'd5/ik.json').read_text()); fc = json.loads((run3 / 'd5/fcl.json').read_text())
    nom = lambda s: s['front_x'] == .069 and s['psi'] == 0. and s['e'] == 0.
    K = lambda cand, combo, d: f'{cand}|{combo}|{d:.2f}'
    ik_ok = {K(r['cand'], r['combo'], r['stance']['d']) for r in ik['rows'] if r['best'] and nom(r['stance'])}
    fcl_ok = {K(r['cand'], r['combo'], r['stance']['d']) for r in fc['rows'] if r.get('passed') and nom(r['stance'])}
    j3_ok = {K(r['cand'], r['combo'], r['stance']['d']) for r in fc['j3'] if r['j3_tol'] and nom(r['stance'])}
    L = {K(r['cand'], r['combo'], r['stance']['d']): r for r in look['rows']}
    tag_ok = {k for k, r in L.items() if r['tag_ok_both_depths']}
    floor_c = {k for k, r in L.items() if r['floor_centre']['ok']}
    floor_l = floor_c | {k for k, r in L.items() if r['look'] is not None}
    vis = {(k, f"{x['d1']:.2f}"): x['floor_ok'] for k, r in L.items() for x in r['stage1']}
    sets = {'look': {}, 'centre': {}}
    for k in ik_ok:
        cand, combo, d = k.split('|'); d = float(d)
        if cand not in ('F', 'T', 'TL'): continue
        lo, hi = math.floor(round(d * 100) / 2) * .02, math.ceil(round(d * 100) / 2) * .02
        nbk = [K(cand, combo, v) for v in sorted({round(lo, 2), round(hi, 2)})]
        if not all(x in fcl_ok for x in nbk): continue
        for rule, fl in (('look', floor_l), ('centre', floor_c)):
            S = sets[rule]
            S.setdefault(('no_tag', cand, combo), {})[round(d, 2)] = nbk
            if all(x in tag_ok and x in j3_ok for x in nbk):
                S.setdefault(('direct_ref', cand, combo), {})[round(d, 2)] = nbk
                if all(x in fl for x in nbk): S.setdefault(('strict', cand, combo), {})[round(d, 2)] = nbk
    return sets, vis


def stage_path(run5):
    import d5_drop_path_v3 as P3
    import se2_fixture_v2 as F
    run5, pre = check(run5); out = run5 / 'path'; out.mkdir()
    look = json.loads((run5 / 'look/look.json').read_text()); run3 = Path(pre['run3'])
    sets, vis = build(run3, look)
    jv = {f'{k[0]}#{k[1]}': v for k, v in vis.items()}
    layout = json.loads(F.LAYOUT_PATH.read_text()); jobs = []
    for rule in ('look', 'centre'):
        S = {k: v for k, v in sets[rule].items() if rule == 'look' or k[0] == 'strict'}
        js = {'#'.join(k): {str(d): v for d, v in x.items()} for k, x in S.items()}
        base = dict(maps_dir=pre['maps_dir'], env_json=str(run3 / 'm3/envelopes_v2p.json'), sets=js, vis=jv, lattice='bin_aligned', rule=rule)
        for L in 'ABC':
            jobs.append(dict(base, letter=L))
            for p in F.perturbations(layout['fit_perturbations']['robust_03']):
                if p != (0., 0., 0.): jobs.append(dict(base, letter=L, pert=list(p)))
    t0 = time.time(); F.reach_table()
    with ProcessPoolExecutor(20) as ex: rows = list(ex.map(_path_job, jobs))
    summ = {}
    for rule, var in (('look', 'strict'), ('centre', 'strict'), ('look', 'no_tag'), ('look', 'direct_ref')):
        name = 'strict_centre' if rule == 'centre' else var
        summ[name] = {}
        for L in 'ABC':
            nm = next(r for r in rows if r['rule'] == rule and r['letter'] == L and not r['pert'])
            per = [r for r in rows if r['rule'] == rule and r['letter'] == L and r['pert']]
            summ[name][L] = {b: {cand: dict(nominal_states=sum(nm['bins'][b].get(var, {}).get(cand, {}).values()),
                                            nominal_modes=sorted(nm['bins'][b].get(var, {}).get(cand, {})),
                                            perturbed_any=sum(bool(r['bins'][b].get(var, {}).get(cand)) for r in per), n_pert=len(per))
                                 for cand in ('F', 'T', 'TL')} for b in ('can', 'pet', 'pack')}
    (out / 'path.json').write_text(json.dumps(dict(schema='d5_drop_look_v1_path', operational=False, prereg_sha256=sha(run5 / 'prereg.json'),
        look_sha256=sha(run5 / 'look/look.json'), allowed={r: {'#'.join(k): sorted(v) for k, v in S.items()} for r, S in sets.items()},
        summary=summ, rows=rows, elapsed_s=round(time.time() - t0, 1),
        limitations=['nominal layout fit, URDF, tutor bin; real bin pose / robot front unmeasured',
                     'look pose FCL is static sampling (<= .05 rad); item mask is the convex hull of the nominal item',
                     'W3 runtime conditions are design only']), indent=1))
    print(json.dumps(summ, indent=1))


def _path_job(j):
    import d5_drop_path_v3 as P3
    r = P3.job(j); r['rule'] = j['rule']; return r


if __name__ == '__main__':
    a = sys.argv
    if a[1] == 'prereg': prereg(*a[2:6])
    elif a[1] == 'look': stage_look(a[2])
    elif a[1] == 'path': stage_path(a[2])
    else: raise SystemExit(__doc__)
