#!/usr/bin/env python3
"""Lv3 L3-33 D5 condition 1 (path): can the robot reach a D5 drop stance (F front entrance / S side / W reference)
from the start, with the carry envelope E1v2' (m3/envelopes_v2p.json, Lv3 H1), on maps A/B/C, nominal fit and the
26 robust_03 perturbations (+-.03 m, +-1 deg) reported separately. Calculation only, operational=False.

Drop stance sets come from the same run folder (d5/ik.json, d5/fcl.json, d5/tag.json), by the rule PATH_RULE written
to RUN/path/path_prereg.json BEFORE any search:
  item per bin: can <- coke250, pet <- pokeball_soda220, pack <- chocoemong190 (both cross-section orientations)
  a stance (cand, d|s, psi, e|u) is allowed for a grasp mode if
    - IK ok in ik.json at the nearest pre-registered grid point (d/s .01, psi .10, e .03 / u .02),
    - FCL passed (nominal) at the evaluated d|s grid neighbours (every .02) and the tag+floor check passed there,
    - psi/e (F) or psi (S) away from nominal only if all FCL corners of that mode passed; otherwise |psi| <= .05,
      |e| <= .015 (F) / u within .02 of the FCL-verified u (S).
  A bin is reachable if any reached collision-free state satisfies any allowed mode of its item.
Bin frame = layout: origin at the outer front face centre (centre_x - used_x/2, centre_y), +x into the bin (layout +X).
Run: python3 d5_drop_path_v1.py MAPS_DIR RUN_DIR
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
FRONT_X = .069          # stance d is measured from the URDF front; E1v2' itself keeps the Nav2 front (.125 + pad)
HALF_W = .16
PATH_RULE = dict(variants=dict(strict='conditions 2,3,4 (tag+floor at the drop stance)', no_tag='conditions 2,3 only (informational: condition 4 failed at every drop stance in drive_v2)'),
                 bin_item=BIN_ITEM, front_x=FRONT_X, half_width=HALF_W, nominal_only_tol=dict(psi=.05, e=.015, u=.02),
                 grid=dict(d=.01, psi=.10, e=.03, u=.02), radius_around_bin_m=.80, env='E1v2p', headings=16,
                 fits='nominal + robust_03 (26)', note=__doc__.split('Drop stance sets')[1].split('Bin frame')[0].strip())


def r2(v, s): return round(round(v / s) * s, 3)


def build_sets(run, need_tag=True):
    ik = json.loads((run / 'd5/ik.json').read_text()); fc = json.loads((run / 'd5/fcl.json').read_text())
    tg = json.loads((run / 'd5/tag.json').read_text())
    tag_ok = {(r['cand'], r['combo'], json.dumps(r['stance'], sort_keys=True)): bool(r['tag_ok_both_depths'] and r['floor_ok_any']) for r in tg['rows']}
    fcl_ok, corners = {}, {}
    for r in fc['rows']:
        k = (r['cand'], r['combo'], json.dumps(r['stance'], sort_keys=True))
        fcl_ok[k] = bool(r.get('passed')) and (tag_ok.get(k, False) or not need_tag)
    for r in fc['corners']:
        key = (r['cand'], r['combo'], r['stance'].get('front_x', r['stance'].get('side')))
        corners.setdefault(key, []).append(bool(r.get('passed')))
    sets = {}
    for r in ik['rows']:
        if not r['best']: continue
        st = r['stance']; cand = r['cand']; mode = r['combo']
        grp = st.get('front_x', st.get('side'))
        if cand in ('F', 'W') and grp != FRONT_X: continue
        s0 = dict(st, psi=0.) if cand == 'S' else dict(st, psi=0., e=0.)
        lin = st['d'] if cand != 'S' else st['s']
        def ok_at(v):
            k = dict(s0, **({'d': v} if cand != 'S' else {'s': v}))
            if cand == 'S':   # FCL only at the best-margin u per s; find the evaluated row for this s
                rows = [kk for kk in fcl_ok if kk[0] == 'S' and kk[1] == mode and json.loads(kk[2]).get('side') == st['side']
                        and json.loads(kk[2])['s'] == v and json.loads(kk[2])['psi'] == 0.]
                return [(fcl_ok[kk], json.loads(kk[2])['u']) for kk in rows]
            kk = (cand, mode, json.dumps(k, sort_keys=True)); return [(fcl_ok[kk], None)] if kk in fcl_ok else []
        lo, hi = math.floor(round(lin * 100) / 2) * .02, math.ceil(round(lin * 100) / 2) * .02
        nb = ok_at(round(lo, 2)) + (ok_at(round(hi, 2)) if hi != lo else [])
        if not nb or not all(x for x, _ in nb): continue
        cor = corners.get((cand, mode, grp), [])
        wide = bool(cor) and all(cor) and len(cor) == (4 if cand != 'S' else 2)
        if cand == 'S':
            us = [u for _, u in nb]
            if not any(abs(st['u'] - u) <= PATH_RULE['nominal_only_tol']['u'] + 1e-9 for u in us): continue
        if not wide:
            if abs(st['psi']) > PATH_RULE['nominal_only_tol']['psi'] or abs(st.get('e', 0.)) > PATH_RULE['nominal_only_tol']['e']: continue
        sets.setdefault((cand, mode), set()).add(tuple(sorted(st.items())))
    return sets


def classify(cand, bx, by, yb):
    if cand in ('F', 'W'):
        psi = F.wrap(yb); d = -(bx + FRONT_X * math.cos(yb)); e = by + FRONT_X * math.sin(yb)
        return dict(d=r2(d, .01), psi=r2(psi, .10), e=r2(e, .03), front_x=FRONT_X)
    out = []
    for side, base in (('left', math.pi / 2), ('right', -math.pi / 2)):
        psi = F.wrap(yb - base)
        if abs(psi) <= .25:
            out.append(dict(side=side, s=r2(-bx - HALF_W, .01), u=r2(by, .02), psi=r2(psi, .10)))
    return out


def job(j):
    t0 = time.monotonic()
    layout = json.loads(F.LAYOUT_PATH.read_text()); envs = json.loads(Path(j['env_json']).read_text())
    meta, blocked, raw = F._map(j['maps_dir'], j['letter'])
    fit = dict(layout['fits'][j['letter']])
    if j.get('pert'): fit = F.perturbed_fit(fit, j['pert'])
    w = D.World25(meta, blocked, envs['E1v2p']['poly'], D.objects(layout, {}, fit), 16)
    start = w.start_state(F.to_map(layout['start'][:2], fit), layout['start'][2] - math.radians(fit['deg']))
    cost, parent, status = w.dijkstra(start, max_states=D.MAX_STATES)
    sets = {k: set(v) for k, v in j['sets'].items()}
    bx_, _ = layout['bin_size']['used_xy']; res = {}
    for b, spec in layout['bins'].items():
        c = np.array(spec['centre'], float); front = np.array([c[0] - bx_ / 2, c[1]])
        cm = F.to_map(c, fit); hits = {}
        for s in cost:
            x, y = w.cell_xy(s[0], s[1])
            if math.hypot(x - cm[0], y - cm[1]) > PATH_RULE['radius_around_bin_m']: continue
            lp = F.to_layout([x, y], fit); yb = w.angles[s[2]] + math.radians(fit['deg'])
            bx, by = lp[0] - front[0], lp[1] - front[1]
            for cand in ('F', 'S', 'W'):
                cl = classify(cand, bx, by, yb)
                for st in (cl if isinstance(cl, list) else [cl]):
                    key = tuple(sorted(st.items()))
                    for mode_key, allowed in sets.items():
                        var, mc, mode = mode_key.split('|', 2)
                        if mc != cand or mode.split('/')[0] not in BIN_ITEM[b]: continue
                        if key in allowed:
                            hits.setdefault(var, {}).setdefault(cand, {}).setdefault(mode, 0)
                            hits[var][cand][mode] += 1
        res[b] = hits
    return dict(letter=j['letter'], pert=j.get('pert'), dijkstra=status, n_states=len(cost), bins=res, elapsed_s=round(time.monotonic() - t0, 1))


def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def main(maps_dir, run):
    run = Path(run).resolve(); out = run / 'path'; out.mkdir()
    sys.path.insert(0, str(HERE.parents[1]))
    import d5_drop_contract_v1 as C
    C.check_run(run)
    variants = {v: build_sets(run, need_tag=(v == 'strict')) for v in ('strict', 'no_tag')}
    env_json = str(run / 'm3/envelopes_v2p.json')
    (out / 'path_prereg.json').write_text(json.dumps(dict(schema='d5_drop_path_prereg_v1', rule=PATH_RULE, run_prereg_sha256=C.prereg_sha(),
        script_sha256=sha(__file__), envelopes_sha256=sha(env_json), ik_sha256=sha(run / 'd5/ik.json'), fcl_sha256=sha(run / 'd5/fcl.json'),
        tag_sha256=sha(run / 'd5/tag.json'), allowed_counts={v: {f'{k[0]}|{k[1]}': len(x) for k, x in ss.items()} for v, ss in variants.items()},
        written_unix=time.time()), indent=1))
    layout = json.loads(F.LAYOUT_PATH.read_text()); jobs = []
    jsets = {f'{v}|{k[0]}|{k[1]}': [tuple(tuple(x) for x in t) for t in x] for v, ss in variants.items() for k, x in ss.items()}
    for L in 'ABC':
        jobs.append(dict(maps_dir=str(Path(maps_dir).resolve()), env_json=env_json, letter=L, sets=jsets))
        for p in F.perturbations(layout['fit_perturbations']['robust_03']):
            if p != (0., 0., 0.): jobs.append(dict(maps_dir=str(Path(maps_dir).resolve()), env_json=env_json, letter=L, pert=list(p), sets=jsets))
    t0 = time.time(); F.reach_table()
    with ProcessPoolExecutor(20) as ex:
        rows = list(ex.map(job, jobs))
    summ = {}
    for var in ('strict', 'no_tag'):
        summ[var] = {}
        for L in 'ABC':
            nom = next(r for r in rows if r['letter'] == L and not r['pert']); per = [r for r in rows if r['letter'] == L and r['pert']]
            summ[var][L] = {}
            for b in BIN_ITEM:
                summ[var][L][b] = {}
                for cand in ('F', 'S', 'W'):
                    nm = nom['bins'][b].get(var, {}).get(cand, {})
                    summ[var][L][b][cand] = dict(nominal_states=sum(nm.values()), nominal_modes=sorted(nm),
                                                 perturbed_any=sum(bool(r['bins'][b].get(var, {}).get(cand)) for r in per), n_pert=len(per))
    (out / 'path.json').write_text(json.dumps(dict(schema='d5_drop_path_v1', operational=False, summary=summ, rows=rows,
        elapsed_s=round(time.time() - t0, 1), limitations=['nominal layout fit and E1v2p (Nav2 front .125 + pad); real bin pose (AprilTag) and front (D4) unmeasured',
                                                          'states 2.5 cm / 16 headings; drop stance classified to the pre-registered IK grid']), indent=1))
    print(json.dumps(summ, indent=1))


if __name__ == '__main__':
    main(*sys.argv[1:3])
