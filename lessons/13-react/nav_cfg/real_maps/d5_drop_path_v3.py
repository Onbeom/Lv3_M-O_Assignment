#!/usr/bin/env python3
"""Lv3 L3-37 J2(a) / L3-38 K3: run4 = D5 path only, with the heading lattice aligned to the bin front. Calculation only,
operational=False. This is the RULE FILE of run4: its SHA is written into RUN4/prereg.json by `prereg`, before `path`.
Editing it (or any input whose SHA is in the prereg) after the prereg closes run4 (new run folder).

Why: in run3 the 16-heading lattice lives in the map frame. Map A's layout fit is rotated 4.0 deg, so the smallest
bin-frame heading error is .0698 rad > .05 and the pre-registered psi grid (.10) never reaches 0 -> map A had 0 drop
states for a lattice reason, not a geometry reason (L3-37 sec 1.4).

What changes (only this):
  lattice 'bin_aligned': the state grid (2.5 cm) and the 16 lattice headings are laid in the LAYOUT frame of the map's
  NOMINAL fit (bins' entrance direction is layout -x for all three bins, so heading 0 faces every bin front). States
  are converted to map coordinates for the raster/object collision checks, exactly as before. Perturbed fits
  (robust_03, +-.03 m, +-1 deg) keep the NOMINAL lattice: the robot plans with its estimate, the world is perturbed.
  lattice 'map': the run3 lattice, recomputed in run4 as a reproduction check (must equal run3 path.json summary).
What does NOT change: all tolerances (|psi| grid .10 -> psi 0 needs |psi| < .05, e grid .03, d grid .01), stage 1
  d1 [.10,.30], docking straight-only with E1v2' clipped to x <= .089 pad F.PAD, the strict/no_tag/direct_ref
  variants, nominal and 26 perturbations reported separately, the run3 d5 inputs (ik/fcl/tag/stage1/envelopes) read
  from run3 by SHA (no recomputation). The rules themselves are imported from d5_drop_path_v2 (unchanged file).
Run:  python3 d5_drop_path_v3.py prereg MAPS_DIR RUN3_DIR RUN4_DIR   (refuses if RUN4/prereg.json exists)
      python3 d5_drop_path_v3.py path   RUN4_DIR
"""
import hashlib, json, math, sys, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parents[1]))
import se2_fixture_v2 as F
import se2_dpolicy_v1 as D
import d5_drop_path_v2 as P2

LATTICES = ('map', 'bin_aligned')
RULE = dict(schema='d5_drop_path_rule_v3', base_rule=P2.PATH_RULE, lattices=list(LATTICES),
            bin_aligned='state grid .025 m and 16 lattice headings in the layout frame of the NOMINAL fit; '
                        'perturbed fits keep the nominal lattice',
            map='run3 lattice (reproduction check: summary must equal run3 path.json)',
            tolerances_changed=False, inputs='run3 d5/ik.json fcl.json tag.json stage1.json m3/envelopes_v2p.json by SHA')


def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()


class World25Aligned(D.World25):
    """World25 whose state lattice (cells and 16 headings) is axis-aligned with the layout frame of `fit`.
    cell_xy/pose return MAP coordinates and MAP yaw, so every collision check is the inherited one."""
    def __init__(self, meta, blocked, envelope, objs, headings, fit):
        super().__init__(meta, blocked, envelope, objs, headings)
        self.fit = dict(fit); th = math.radians(fit['deg'])
        self.angles = [F.wrap(a - th) for a in self.angles]           # layout lattice angle -> map yaw
        corners = np.array([[0, 0], [self.w, 0], [0, self.h], [self.w, self.h]], float) * self.res + self.origin
        lc = F.to_layout(corners, self.fit)
        self.lorigin = np.floor(lc.min(0) / self.sres) * self.sres
        span = lc.max(0) - self.lorigin
        self.sw = int(math.ceil(span[0] / self.sres)) + 1; self.sh = int(math.ceil(span[1] / self.sres)) + 1

    def layout_xy(self, ix, iy):
        return self.lorigin + (np.array([ix, iy]) + .5) * self.sres

    def cell_xy(self, ix, iy):
        return F.to_map(self.layout_xy(ix, iy), self.fit)

    def start_state(self, xy, yaw):
        ix, iy = np.floor((F.to_layout(xy, self.fit) - self.lorigin) / self.sres).astype(int)
        h = min(range(self.n_h), key=lambda k: abs(F.wrap(self.angles[k] - yaw)))
        return (int(ix), int(iy), h)


def make_world(lattice, meta, blocked, env, objs, nominal_fit):
    if lattice == 'map': return D.World25(meta, blocked, env, objs, 16)
    if lattice == 'bin_aligned': return World25Aligned(meta, blocked, env, objs, 16, nominal_fit)
    raise ValueError(lattice)


def job(j):
    """Same body as d5_drop_path_v2.job; only the planner world differs (make_world)."""
    t0 = time.monotonic()
    layout = json.loads(F.LAYOUT_PATH.read_text()); envs = json.loads(Path(j['env_json']).read_text())
    meta, blocked, raw = F._map(j['maps_dir'], j['letter'])
    nominal = dict(layout['fits'][j['letter']]); fit = dict(nominal)
    if j.get('pert'): fit = F.perturbed_fit(fit, j['pert'])
    objs = D.objects(layout, {}, fit)
    w = make_world(j['lattice'], meta, blocked, envs['E1v2p']['poly'], objs, nominal)
    wd = F.World(meta, blocked, P2.docking_env(envs['E1v2p']['poly']), objs, 16)
    start = w.start_state(F.to_map(layout['start'][:2], fit), layout['start'][2] - math.radians(fit['deg']))
    cost, parent, status = w.dijkstra(start, max_states=D.MAX_STATES)
    sets = {tuple(k.split('#')): {float(d): v for d, v in x.items()} for k, x in j['sets'].items()}
    vis = {tuple(k.split('#')): v for k, v in j['vis'].items()}
    R = P2.PATH_RULE; lo1, hi1, st1 = R['stage1_d1']; step = R['docking']['step']
    bx_, _ = layout['bin_size']['used_xy']; res = {}; dock_cache = {}; psi_min = {}
    for b, spec in layout['bins'].items():
        c = np.array(spec['centre'], float); front = np.array([c[0] - bx_ / 2, c[1]]); cm = F.to_map(c, fit); hits = {}
        pm = math.inf
        def add(var, cand, mode):
            hits.setdefault(var, {}).setdefault(cand, {}).setdefault(mode, 0); hits[var][cand][mode] += 1
        for s in cost:
            x, y = w.cell_xy(s[0], s[1])
            if math.hypot(x - cm[0], y - cm[1]) > R['radius_around_bin_m']: continue
            lp = F.to_layout([x, y], fit); yb = w.angles[s[2]] + math.radians(fit['deg']); a = w.angles[s[2]]
            bx, by = lp[0] - front[0], lp[1] - front[1]
            g, d_c, psi = P2.classify(bx, by, yb); pm = min(pm, abs(psi))
            for (var, cand, mode), ds in sets.items():
                if mode.split('/')[0] not in P2.BIN_ITEM[b]: continue
                if var == 'direct_ref':
                    if g['psi'] == 0. and g['e'] == 0. and g['d'] in ds: add(var, cand, mode)
                    continue
                if not (lo1 - 1e-9 <= d_c <= hi1 + 1e-9) or abs(psi) > .25: continue
                d1s = P2.r2(d_c, st1)
                for d2, nbk in ds.items():
                    if d2 >= d_c: continue
                    dl = (d_c - d2) / math.cos(psi)
                    bx2, by2 = bx + dl * math.cos(yb), by + dl * math.sin(yb)
                    g2, _, _ = P2.classify(bx2, by2, yb)
                    if not (g2['psi'] == 0. and g2['e'] == 0. and g2['d'] == d2): continue
                    if var == 'strict' and not all(vis.get((k2, f'{d1s:.2f}'), False) for k2 in nbk): continue
                    ck = (s, round(dl, 3))
                    if ck not in dock_cache:
                        n = max(1, math.ceil(dl / step))
                        dock_cache[ck] = not any(wd.collides(x + dl * i / n * math.cos(a), y + dl * i / n * math.sin(a), a, F.PAD) for i in range(n + 1))
                    if dock_cache[ck]:
                        add(var, cand, mode); break
        res[b] = hits; psi_min[b] = round(pm, 4) if pm < math.inf else None
    return dict(lattice=j['lattice'], letter=j['letter'], pert=j.get('pert'), dijkstra=status, n_states=len(cost), bins=res,
                psi_min_within_radius=psi_min, elapsed_s=round(time.monotonic() - t0, 1))


def summarise(rows, lattice):
    summ = {}
    for var in P2.PATH_RULE['variants']:
        summ[var] = {}
        for L in 'ABC':
            nm = next(r for r in rows if r['lattice'] == lattice and r['letter'] == L and not r['pert'])
            per = [r for r in rows if r['lattice'] == lattice and r['letter'] == L and r['pert']]
            summ[var][L] = {b: {cand: dict(nominal_states=sum(nm['bins'][b].get(var, {}).get(cand, {}).values()),
                                           nominal_modes=sorted(nm['bins'][b].get(var, {}).get(cand, {})),
                                           perturbed_any=sum(bool(r['bins'][b].get(var, {}).get(cand)) for r in per), n_pert=len(per))
                                for cand in P2.CANDS} for b in P2.BIN_ITEM}
    return summ


def input_files(maps_dir, run3):
    run3 = Path(run3); maps_dir = Path(maps_dir)
    files = {'run3/prereg.json': run3 / 'prereg.json', 'run3/d5/ik.json': run3 / 'd5/ik.json', 'run3/d5/fcl.json': run3 / 'd5/fcl.json',
             'run3/d5/tag.json': run3 / 'd5/tag.json', 'run3/d5/stage1.json': run3 / 'd5/stage1.json',
             'run3/m3/envelopes_v2p.json': run3 / 'm3/envelopes_v2p.json', 'run3/path/path.json': run3 / 'path/path.json',
             'layout': F.LAYOUT_PATH, 'rule_v2': Path(P2.__file__), 'se2_fixture_v2': Path(F.__file__), 'se2_dpolicy_v1': Path(D.__file__)}
    for L in 'ABC':
        files[f'map_{L}.yaml'] = maps_dir / f'p3_{L}.yaml'
        import yaml
        files[f'map_{L}.image'] = maps_dir / yaml.safe_load((maps_dir / f'p3_{L}.yaml').read_text())['image']
    return {k: str(Path(v).resolve()) for k, v in files.items()}


def prereg(maps_dir, run3, run4):
    run4 = Path(run4); run4.mkdir(parents=True, exist_ok=True); p = run4 / 'prereg.json'
    if p.exists(): raise SystemExit('prereg.json exists: run4 is pre-registered already (new folder for changes)')
    files = input_files(maps_dir, run3)
    doc = dict(schema='d5_drop_path_v3_prereg', source='Lv3 L3-37 J2(a), L3-38 K3 (no tolerance relaxation, A original/aligned '
               'side by side, B/C rerun, prereg first)', rule=RULE, rule_file=str(Path(__file__).resolve()), rule_sha256=sha(__file__),
               maps_dir=str(Path(maps_dir).resolve()), run3=str(Path(run3).resolve()),
               inputs={k: dict(path=v, sha256=sha(v)) for k, v in files.items()},
               report=['per lattice x variant x map x bin x cand: nominal_states, nominal_modes, perturbed_any/26 (separate)',
                       'map lattice summary == run3 path.json summary (reproduction check; mismatch -> stop, report)',
                       'psi_min within .80 m of each bin per lattice/map (nominal)'],
               decision_rule='bin_aligned results are evidence for the path condition only under the same run3 d5 inputs; '
                             'nominal and perturbed reported separately (perturbed-only is not evidence, Lv3 P4)',
               written_unix=time.time())
    p.write_text(json.dumps(doc, indent=1)); print(p, sha(p))


def run_path(run4):
    run4 = Path(run4).resolve(); pre = json.loads((run4 / 'prereg.json').read_text())
    if pre['rule_sha256'] != sha(__file__): raise SystemExit('rule file changed after prereg: close run4, open a new run')
    for k, v in pre['inputs'].items():
        if sha(v['path']) != v['sha256']: raise SystemExit(f'input {k} changed after prereg')
    out = run4 / 'path'; out.mkdir()
    run3 = Path(pre['run3'])
    sets, vis = P2.build(run3)
    env_json = str(run3 / 'm3/envelopes_v2p.json')
    layout = json.loads(F.LAYOUT_PATH.read_text())
    js = {'#'.join(k): {str(d): v for d, v in x.items()} for k, x in sets.items()}
    jv = {f'{k[0]}#{k[1]:.2f}': v for k, v in vis.items()}
    base = dict(maps_dir=pre['maps_dir'], env_json=env_json, sets=js, vis=jv); jobs = []
    for lat in LATTICES:
        for L in 'ABC':
            jobs.append(dict(base, lattice=lat, letter=L))
            for p in F.perturbations(layout['fit_perturbations']['robust_03']):
                if p != (0., 0., 0.): jobs.append(dict(base, lattice=lat, letter=L, pert=list(p)))
    t0 = time.time(); F.reach_table()
    with ProcessPoolExecutor(20) as ex:
        rows = list(ex.map(job, jobs))
    summ = {lat: summarise(rows, lat) for lat in LATTICES}
    run3_summ = json.loads((run3 / 'path/path.json').read_text())['summary']
    repro = summ['map'] == run3_summ
    psi = {lat: {L: next(r for r in rows if r['lattice'] == lat and r['letter'] == L and not r['pert'])['psi_min_within_radius']
                 for L in 'ABC'} for lat in LATTICES}
    (out / 'path.json').write_text(json.dumps(dict(schema='d5_drop_path_v3', operational=False, prereg_sha256=sha(run4 / 'prereg.json'),
        reproduction_map_equals_run3=repro, psi_min=psi, summary=summ, rows=rows, elapsed_s=round(time.time() - t0, 1),
        limitations=['nominal layout fit; real bin pose (AprilTag) and robot front (D4) unmeasured; docking envelope nominal only',
                     'run3 d5 inputs reused (tutor bin model, URDF); T post-release behaviour unmodelled',
                     'bin_aligned assumes the robot knows the nominal bin heading when it plans (fit estimate), not the perturbed one']), indent=1))
    print(json.dumps(dict(reproduction_map_equals_run3=repro, psi_min=psi), indent=1))
    if not repro: raise SystemExit('map lattice does not reproduce run3: stop and report')


if __name__ == '__main__':
    if sys.argv[1] == 'prereg': prereg(*sys.argv[2:5])
    elif sys.argv[1] == 'path': run_path(sys.argv[2])
    else: raise SystemExit(__doc__)
