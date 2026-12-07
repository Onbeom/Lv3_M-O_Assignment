#!/usr/bin/env python3
"""Lv3 L3-35 P1~P4 + L3-36 (run3) D5 condition 1 (path) with the two-stage check. Calculation only, operational=False.
This file is the RULE FILE of run3: its SHA is in RUN/prereg.json before ik/fcl/tag (Lv3 P4). Editing it after the
prereg closes the run (new run folder).

Two-stage rule (L3-35 §5, P1~P3):
  stage 1  a state reached by the planner with the carry envelope E1v2' (m3/envelopes_v2p.json) whose bin-frame depth
           d1 (from the URDF front .069) is in [.10, .30] and from which the drop footprint is depth-visible
           (d5/stage1.json, computed inside the run, Lv3 P3);
  docking  straight forward only (same heading) from stage 1 to the drop stance, swept with the docking envelope =
           E1v2' clipped to x <= .069 + .02 (Lv3 P1; arm/items in drive_v2 stay behind x .077), every .02 m, pad F.PAD,
           against the map raster and layout objects (bins included);
  stage 2  the drop stance (grid d .01, psi .10, e .03) is allowed only if
           - IK ok at that grid point (d5/ik.json),
           - both FCL-evaluated .02 neighbours passed (d5/fcl.json nominal rows), the tag+floor check passed there
             (d5/tag.json) and the J3 tolerance there is not None (d5/fcl.json j3, Lv3 P2),
           - psi grid 0 and e grid 0 only (stage 1 visibility and J3 tolerance are computed at nominal psi/e),
           - stage 1 visibility true at both neighbours for d1 snapped to the .02 grid.
Variants: strict (all of the above), no_tag (two-stage without tag/stage-1 visibility/J3, informational),
direct_ref (drop stance reached directly with E1v2', tag+FCL+J3, no docking: run2-like comparison).
Fits: nominal and the 26 robust_03 perturbations reported separately (Lv3 P4: perturbed-only is not evidence).
Item per bin: can <- coke250, pet <- pokeball_soda220, pack <- chocoemong190 (both cross-section orientations).
Run: python3 d5_drop_path_v2.py MAPS_DIR RUN_DIR
"""
import hashlib, json, math, sys, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parents[1]))
import se2_fixture_v2 as F
import se2_dpolicy_v1 as D

BIN_ITEM = {'can': ['coke250'], 'pet': ['pokeball_soda220'], 'pack': ['chocoemong190_50y', 'chocoemong190_37y']}
FRONT_X = .069
CANDS = ('F', 'T', 'TL')        # TL informational (Lv3 V2 counts back-wall contact as failure)
PATH_RULE = dict(schema='d5_drop_path_rule_v2', bin_item=BIN_ITEM, front_x=FRONT_X, cands=list(CANDS),
                 stage1_d1=[.10, .30, .02], docking=dict(front_x=FRONT_X, pad=.02, step=.02, straight_only=True),
                 grid=dict(d=.01, psi=.10, e=.03), nominal_only=dict(psi=0., e=0.), radius_around_bin_m=.80,
                 env='E1v2p', headings=16, fits='nominal + robust_03 (26), reported separately',
                 variants=['strict', 'no_tag', 'direct_ref'])


def r2(v, s): return round(round(v / s) * s, 3)


def clip_x(poly, xmax):
    """Convex polygon clipped to x <= xmax (Sutherland-Hodgman, one half-plane)."""
    out = []; n = len(poly)
    for i in range(n):
        p, q = poly[i], poly[(i + 1) % n]; pin, qin = p[0] <= xmax, q[0] <= xmax
        if pin: out.append(list(p))
        if pin != qin:
            t = (xmax - p[0]) / (q[0] - p[0]); out.append([xmax, p[1] + t * (q[1] - p[1])])
    return out


def docking_env(e1):
    return clip_x(e1, PATH_RULE['docking']['front_x'] + PATH_RULE['docking']['pad'])


def classify(bx, by, yb):
    psi = F.wrap(yb); d = -(bx + FRONT_X * math.cos(yb)); e = by + FRONT_X * math.sin(yb)
    return dict(d=r2(d, .01), psi=r2(psi, .10), e=r2(e, .03)), d, psi


def stance_key(cand, combo, d): return f'{cand}|{combo}|{d:.2f}'


def build(run):
    """Allowed drop d values per (variant, cand, combo) and the stage-1 visibility lookup (nominal psi/e, front .069)."""
    ik = json.loads((run / 'd5/ik.json').read_text()); fc = json.loads((run / 'd5/fcl.json').read_text())
    tg = json.loads((run / 'd5/tag.json').read_text()); s1 = json.loads((run / 'd5/stage1.json').read_text())
    nom = lambda st: st['front_x'] == FRONT_X and st['psi'] == 0. and st['e'] == 0.
    ik_ok = {stance_key(r['cand'], r['combo'], r['stance']['d']) for r in ik['rows'] if r['best'] and nom(r['stance'])}
    fcl_ok = {stance_key(r['cand'], r['combo'], r['stance']['d']) for r in fc['rows'] if r.get('passed') and nom(r['stance'])}
    tag_ok = {stance_key(r['cand'], r['combo'], r['stance']['d']) for r in tg['rows']
              if nom(r['stance']) and r['tag_ok_both_depths'] and r['floor_ok_any']}
    j3_ok = {stance_key(r['cand'], r['combo'], r['stance']['d']) for r in fc['j3'] if r['j3_tol'] and nom(r['stance'])}
    vis = {}
    for r in s1['rows']:
        if not nom(r['stance']): continue
        for x in r['stage1']:
            vis[(stance_key(r['cand'], r['combo'], r['stance']['d']), round(x['d1'], 2))] = x['floor_ok']
    sets = {}
    for k in ik_ok:
        cand, combo, d = k.split('|'); d = float(d)
        if cand not in CANDS: continue
        lo, hi = math.floor(round(d * 100) / 2) * .02, math.ceil(round(d * 100) / 2) * .02
        nb = sorted({round(lo, 2), round(hi, 2)}); nbk = [stance_key(cand, combo, v) for v in nb]
        if all(x in fcl_ok for x in nbk):
            sets.setdefault(('no_tag', cand, combo), {})[round(d, 2)] = nbk
            if all(x in tag_ok and x in j3_ok for x in nbk):
                sets.setdefault(('strict', cand, combo), {})[round(d, 2)] = nbk
                sets.setdefault(('direct_ref', cand, combo), {})[round(d, 2)] = nbk
    return sets, vis


def job(j):
    t0 = time.monotonic()
    layout = json.loads(F.LAYOUT_PATH.read_text()); envs = json.loads(Path(j['env_json']).read_text())
    meta, blocked, raw = F._map(j['maps_dir'], j['letter'])
    fit = dict(layout['fits'][j['letter']])
    if j.get('pert'): fit = F.perturbed_fit(fit, j['pert'])
    objs = D.objects(layout, {}, fit)
    w = D.World25(meta, blocked, envs['E1v2p']['poly'], objs, 16)
    wd = F.World(meta, blocked, docking_env(envs['E1v2p']['poly']), objs, 16)
    start = w.start_state(F.to_map(layout['start'][:2], fit), layout['start'][2] - math.radians(fit['deg']))
    cost, parent, status = w.dijkstra(start, max_states=D.MAX_STATES)
    sets = {tuple(k.split('#')): {float(d): v for d, v in x.items()} for k, x in j['sets'].items()}
    vis = {tuple(k.split('#')): v for k, v in j['vis'].items()}
    lo1, hi1, st1 = PATH_RULE['stage1_d1']; step = PATH_RULE['docking']['step']
    bx_, _ = layout['bin_size']['used_xy']; res = {}; dock_cache = {}
    for b, spec in layout['bins'].items():
        c = np.array(spec['centre'], float); front = np.array([c[0] - bx_ / 2, c[1]]); cm = F.to_map(c, fit); hits = {}
        def add(var, cand, mode):
            hits.setdefault(var, {}).setdefault(cand, {}).setdefault(mode, 0); hits[var][cand][mode] += 1
        for s in cost:
            x, y = w.cell_xy(s[0], s[1])
            if math.hypot(x - cm[0], y - cm[1]) > PATH_RULE['radius_around_bin_m']: continue
            lp = F.to_layout([x, y], fit); yb = w.angles[s[2]] + math.radians(fit['deg']); a = w.angles[s[2]]
            bx, by = lp[0] - front[0], lp[1] - front[1]
            g, d_c, psi = classify(bx, by, yb)
            for (var, cand, mode), ds in sets.items():
                if mode.split('/')[0] not in BIN_ITEM[b]: continue
                if var == 'direct_ref':
                    if g['psi'] == 0. and g['e'] == 0. and g['d'] in ds: add(var, cand, mode)
                    continue
                if not (lo1 - 1e-9 <= d_c <= hi1 + 1e-9) or abs(psi) > .25: continue
                d1s = r2(d_c, st1)
                for d2, nbk in ds.items():
                    if d2 >= d_c: continue
                    dl = (d_c - d2) / math.cos(psi)
                    bx2, by2 = bx + dl * math.cos(yb), by + dl * math.sin(yb)
                    g2, _, _ = classify(bx2, by2, yb)
                    if not (g2['psi'] == 0. and g2['e'] == 0. and g2['d'] == d2): continue
                    if var == 'strict' and not all(vis.get((k2, f'{d1s:.2f}'), False) for k2 in nbk): continue
                    ck = (s, round(dl, 3))
                    if ck not in dock_cache:
                        n = max(1, math.ceil(dl / step))
                        dock_cache[ck] = not any(wd.collides(x + dl * i / n * math.cos(a), y + dl * i / n * math.sin(a), a, F.PAD) for i in range(n + 1))
                    if dock_cache[ck]:
                        add(var, cand, mode); break
        res[b] = hits
    return dict(letter=j['letter'], pert=j.get('pert'), dijkstra=status, n_states=len(cost), bins=res, elapsed_s=round(time.monotonic() - t0, 1))


def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def main(maps_dir, run):
    run = Path(run).resolve(); out = run / 'path'; out.mkdir()
    sys.path.insert(0, str(HERE.parents[1]))
    import d5_drop_contract_v2 as C
    pre = C.check_run(run)
    if pre['path_rule_sha256'] != sha(__file__): raise SystemExit('path rule file changed after prereg')
    sets, vis = build(run)
    env_json = str(run / 'm3/envelopes_v2p.json')
    (out / 'path_inputs.json').write_text(json.dumps(dict(schema='d5_drop_path_inputs_v2', rule=PATH_RULE, prereg_sha256=pre['prereg_sha256'],
        path_rule_sha256=sha(__file__), envelopes_sha256=sha(env_json), ik_sha256=sha(run / 'd5/ik.json'), fcl_sha256=sha(run / 'd5/fcl.json'),
        tag_sha256=sha(run / 'd5/tag.json'), stage1_sha256=sha(run / 'd5/stage1.json'),
        allowed={'#'.join(k): sorted(v) for k, v in sets.items()}, written_unix=time.time()), indent=1))
    layout = json.loads(F.LAYOUT_PATH.read_text()); jobs = []
    js = {'#'.join(k): {str(d): v for d, v in x.items()} for k, x in sets.items()}
    jv = {f'{k[0]}#{k[1]:.2f}': v for k, v in vis.items()}
    base = dict(maps_dir=str(Path(maps_dir).resolve()), env_json=env_json, sets=js, vis=jv)
    for L in 'ABC':
        jobs.append(dict(base, letter=L))
        for p in F.perturbations(layout['fit_perturbations']['robust_03']):
            if p != (0., 0., 0.): jobs.append(dict(base, letter=L, pert=list(p)))
    t0 = time.time(); F.reach_table()
    with ProcessPoolExecutor(20) as ex:
        rows = list(ex.map(job, jobs))
    summ = {}
    for var in PATH_RULE['variants']:
        summ[var] = {}
        for L in 'ABC':
            nm = next(r for r in rows if r['letter'] == L and not r['pert']); per = [r for r in rows if r['letter'] == L and r['pert']]
            summ[var][L] = {b: {cand: dict(nominal_states=sum(nm['bins'][b].get(var, {}).get(cand, {}).values()),
                                           nominal_modes=sorted(nm['bins'][b].get(var, {}).get(cand, {})),
                                           perturbed_any=sum(bool(r['bins'][b].get(var, {}).get(cand)) for r in per), n_pert=len(per))
                                for cand in CANDS} for b in BIN_ITEM}
    (out / 'path.json').write_text(json.dumps(dict(schema='d5_drop_path_v2', operational=False, summary=summ, rows=rows, elapsed_s=round(time.time() - t0, 1),
        limitations=['nominal layout fit; real bin pose (AprilTag) and robot front (D4) unmeasured; docking envelope nominal only',
                     'states 2.5 cm / 16 headings; drop stance classified to the pre-registered grid; T post-release behaviour unmodelled']), indent=1))
    print(json.dumps(summ, indent=1))


if __name__ == '__main__':
    main(*sys.argv[1:3])
