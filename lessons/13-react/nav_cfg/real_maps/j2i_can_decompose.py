#!/usr/bin/env python3
"""Lv3 L3-30 J2(i): why is the can-bin drop pose unreachable (D1: 0 in all three maps)? Calculation only.

No ROS, no device, operational=False. se2_fixture_v2.py / se2_dpolicy_v1.py / layout / maps / envelopes are imported
or read, never modified. Output folder must be new.

One factor at a time from the D1 baseline (2.5 cm state grid, 16 headings, native 5 cm raster, unknown blocked, E1,
nominal fit, drop definition: face +X layout within .20 rad, |y - bin_y| <= .06, front gap 0..12 cm with front =
base + .125). For each variant and map:
  pose_free   = number of drop-pose states whose envelope is collision free (pose only, no path)
  reached     = drop pose reachable from the start (Dijkstra, same edge checks as D1)
  blockers    = for drop-pose states, which component hits the envelope (occupied raster / unknown raster / bin
                polygon / out of map), counted per state (a state can have several)
Variants
  base          D1 baseline
  unknown_free  raster unknown cells treated as free (occupied only)
  layout_walls  raster replaced by the nominal layout walls (2 cm thick) drawn on the same 5 cm grid (map frame via fit)
  E0            Nav2 footprint E0 instead of E1 (arm/carry outline removed)
  def_wide      drop definition widened: heading .35 rad, |dy| <= .10, gap 0..20 cm
  fit_r03_*     the 27 layout-fit perturbations of robust_03 (+-.03 m, +-1 deg); summarised as any/all
Also: pocket geometry (layout) — free width between I1 and the can-bin front vs the E1 rotation disk.
Run: python3 j2i_can_decompose.py MAPS_DIR ENVELOPE_JSON OUT_DIR
"""
import hashlib, json, math, sys, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import se2_fixture_v2 as F
import se2_dpolicy_v1 as D

DEF0 = dict(head=F.BEARING_TOL, lat=.06, gap_lo=0., gap_hi=.12)
DEF_WIDE = dict(head=.35, lat=.10, gap_lo=0., gap_hi=.20)
FRONT = .125
WALL_HALF = .01


def drop_ok(layout, fit, binname, pose, d):
    bc = np.array(layout['bins'][binname]['centre']); bx, _ = layout['bin_size']['used_xy']
    lay_yaw = pose[2] + math.radians(fit['deg'])
    if abs(F.wrap(lay_yaw)) > d['head']: return False
    lp = F.to_layout([pose[0], pose[1]], fit)
    front = lp + FRONT * np.array([math.cos(lay_yaw), math.sin(lay_yaw)])
    if abs(lp[1] - bc[1]) > d['lat']: return False
    gap = (bc[0] - bx / 2) - front[0]
    return d['gap_lo'] <= gap <= d['gap_hi']


def layout_raster(meta, shape, layout, fit):
    res = float(meta['resolution']); origin = np.array(meta['origin'][:2], float); h, w = shape
    blk = np.zeros(shape, bool)
    yy, xx = np.mgrid[0:h, 0:w]; cen = origin + (np.stack([xx, yy], -1) + .5) * res
    for a, b in layout['walls'].values():
        a, b = F.to_map(np.array(a, float), fit), F.to_map(np.array(b, float), fit)
        ab = b - a; t = np.clip(((cen - a) @ ab) / (ab @ ab), 0, 1)
        d = np.linalg.norm(cen - (a + t[..., None] * ab), axis=-1)
        blk |= d <= WALL_HALF + res / 2 * math.sqrt(2)          # any part of the 5 cm cell within the wall band
    outside = np.zeros(shape, bool)
    lo, hi = np.array([.075, .045]), np.array([2.325, 1.955])    # outside the arena box = blocked
    lp = np.stack([F.to_layout(c, fit) for c in cen.reshape(-1, 2)]).reshape(h, w, 2)
    outside = (lp[..., 0] < lo[0]) | (lp[..., 0] > hi[0]) | (lp[..., 1] < lo[1]) | (lp[..., 1] > hi[1])
    return blk | outside


def job(j):
    t0 = time.monotonic()
    layout = json.loads(F.LAYOUT_PATH.read_text()); envs = json.loads(Path(j['env_json']).read_text())
    meta, blocked0, raw = F._map(j['maps_dir'], j['letter'])
    fit = dict(layout['fits'][j['letter']])
    if j.get('pert'): fit = F.perturbed_fit(fit, j['pert'])
    occ, unk = raw == 0, raw == 205
    blocked = {'base': blocked0, 'unknown_free': occ, 'layout_walls': None}.get(j['raster'], blocked0)
    if j['raster'] == 'layout_walls': blocked = layout_raster(meta, blocked0.shape, layout, fit)
    env = j['env']; d = j['def']
    objs = D.objects(layout, {}, fit)
    w = D.World25(meta, blocked, envs[env]['poly'], objs, 16)
    # drop-pose states (pose-level), restricted to a box around the bin
    bc_map = F.to_map(np.array(layout['bins'][j['bin']]['centre'], float), fit)
    cand = []
    for ix in range(w.sw):
        for iy in range(w.sh):
            x, y = w.cell_xy(ix, iy)
            if math.hypot(x - bc_map[0], y - bc_map[1]) > .70: continue
            for h in range(w.n_h):
                p = (float(x), float(y), w.angles[h])
                if drop_ok(layout, fit, j['bin'], p, d): cand.append(((ix, iy, h), p))
    # component blockers with separate rasters
    comps = dict(occupied=D.World25(meta, occ, envs[env]['poly'], [], 16), unknown=D.World25(meta, unk, envs[env]['poly'], [], 16))
    blk = dict(occupied=0, unknown=0, bin=0, any=0); free = []
    for s, p in cand:
        hit_any = False
        if j['raster'] == 'base':
            for k, ww in comps.items():
                if ww.raster_hit(F.place(ww.env, *p), F.PAD): blk[k] += 1
        poly = F.place(w.env, *p)
        if any(F.poly_hits_poly(poly, op, F.PAD) for n, op, _, _ in w.objs): blk['bin'] += 1
        if w.collides(*p, F.PAD): blk['any'] += 1
        else: free.append(s)
    start = w.start_state(F.to_map(layout['start'][:2], fit), layout['start'][2] - math.radians(fit['deg']))
    cost, parent, status = w.dijkstra(start, max_states=D.MAX_STATES)
    reached = [s for s in free if s in cost]
    best = min(reached, key=cost.get) if reached else None
    # nearest reached state to the drop region (how close the search gets)
    near = None
    if not reached and cost:
        cx = np.array([p[0] for _, p in cand] or [bc_map[0]]).mean(); cy = np.array([p[1] for _, p in cand] or [bc_map[1]]).mean()
        sbest = min(cost, key=lambda s: math.hypot(w.cell_xy(s[0], s[1])[0] - cx, w.cell_xy(s[0], s[1])[1] - cy))
        sx, sy = w.cell_xy(sbest[0], sbest[1]); near = dict(dist_to_drop_region_centre_m=round(float(math.hypot(sx - cx, sy - cy)), 3),
                                                             layout_xy=[round(float(v), 3) for v in F.to_layout([sx, sy], fit)])
    return dict(letter=j['letter'], bin=j['bin'], variant=j['variant'], env=env, raster=j['raster'], pert=j.get('pert'), def_=d,
                n_drop_states=len(cand), pose_free=len(free), blockers=blk, dijkstra=status, n_states=len(cost),
                reached=len(reached), best_cost=None if best is None else round(cost[best], 3),
                best_layout=None if best is None else [round(float(v), 3) for v in F.to_layout(list(w.pose(best)[:2]), fit)],
                nearest_reached=near, elapsed_s=round(time.monotonic() - t0, 1))


def pocket(layout, envs):
    bx, by = layout['bin_size']['used_xy']; c = layout['bins']['can']['centre']
    i1 = layout['walls']['I1']; e1 = np.array(envs['E1']['poly']); e0 = np.array(envs['E0']['poly'])
    return dict(can_bin_front_x=c[0] - bx / 2, can_bin_y=[c[1] - by / 2, c[1] + by / 2], I1_x=i1[0][0], I1_y_top=i1[1][1],
                free_x_between_I1_and_bin_front=round(c[0] - bx / 2 - i1[0][0], 3),
                E1_rotation_diameter=round(2 * envs['E1']['disk_radius_m'], 3), E0_rotation_diameter=round(2 * envs['E0']['disk_radius_m'], 3),
                E1_length_x=round(float(e1[:, 0].max() - e1[:, 0].min()), 3), E1_half_width=round(float(e1[:, 1].max()), 3),
                E0_length_x=round(float(e0[:, 0].max() - e0[:, 0].min()), 3),
                drop_centre_x_range=[round(c[0] - bx / 2 - DEF0['gap_hi'] - FRONT, 3), round(c[0] - bx / 2 - DEF0['gap_lo'] - FRONT, 3)],
                E1_rear_x_range_at_drop=[round(c[0] - bx / 2 - DEF0['gap_hi'] - FRONT + float(e1[:, 0].min()), 3),
                                         round(c[0] - bx / 2 - DEF0['gap_lo'] - FRONT + float(e1[:, 0].min()), 3)],
                E1_y_range_at_drop=[round(c[1] - DEF0['lat'] - float(e1[:, 1].max()), 3), round(c[1] + DEF0['lat'] + float(e1[:, 1].max()), 3)],
                note='robot at the drop pose overlaps the I1 y-range (y <= I1_y_top) when its lower edge is below I1_y_top; '
                     'it must then be east of I1 on arrival, so it cannot pass I1 sideways at that y')


def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def main(maps_dir, env_json, out):
    out = Path(out); out.mkdir(parents=True, exist_ok=False)
    maps_dir = str(Path(maps_dir).resolve()); env_json = str(Path(env_json).resolve())
    layout = json.loads(F.LAYOUT_PATH.read_text()); envs = json.loads(Path(env_json).read_text())
    jobs = []
    for L in 'ABC':
        base = dict(maps_dir=maps_dir, env_json=env_json, letter=L, bin='can', env='E1', raster='base', def_=None)
        for v, kw in (('base', {}), ('unknown_free', dict(raster='unknown_free')), ('layout_walls', dict(raster='layout_walls')),
                      ('E0', dict(env='E0')), ('def_wide', dict(def_=DEF_WIDE)), ('E0+def_wide', dict(env='E0', def_=DEF_WIDE)),
                      ('layout_walls+E0', dict(raster='layout_walls', env='E0'))):
            j = {**base, **kw, 'variant': v}; j['def'] = j.pop('def_') or DEF0; jobs.append(j)
        for k, p in enumerate(F.perturbations(layout['fit_perturbations']['robust_03'])):
            if p == (0., 0., 0.): continue
            j = {**base, 'variant': f'fit_r03_{k}', 'pert': list(p)}; j.pop('def_'); j['def'] = DEF0; jobs.append(j)
        for b in ('pet', 'pack'):                                   # reference: same baseline for the reachable bins
            j = {**base, 'bin': b, 'variant': f'ref_{b}'}; j.pop('def_'); j['def'] = DEF0; jobs.append(j)
    (out / 'prereg.json').write_text(json.dumps(dict(schema='j2i_can_decompose_prereg_v1', def0=DEF0, def_wide=DEF_WIDE, wall_half_m=WALL_HALF,
                                                     n_jobs=len(jobs), script_sha256=sha(__file__), fixture_sha256=sha(F.__file__),
                                                     dpolicy_sha256=sha(D.__file__), layout_sha256=sha(F.LAYOUT_PATH), envelopes_sha256=sha(env_json)), indent=1))
    t0 = time.monotonic(); F.reach_table()
    with ProcessPoolExecutor(12) as ex:
        rows = list(ex.map(job, jobs))
    summ = {}
    for L in 'ABC':
        r = {x['variant']: x for x in rows if x['letter'] == L}
        fits = [x for k, x in r.items() if k.startswith('fit_r03_')]
        summ[L] = {k: dict(pose_free=x['pose_free'], reached=x['reached'], n_drop_states=x['n_drop_states'], blockers=x['blockers'])
                   for k, x in r.items() if not k.startswith('fit_r03_')}
        summ[L]['fit_r03'] = dict(n=len(fits), any_pose_free=sum(x['pose_free'] > 0 for x in fits), any_reached=sum(x['reached'] > 0 for x in fits))
    rep = dict(schema='j2i_can_decompose_v1', operational=False, pocket=pocket(layout, envs), summary=summ, rows=rows,
               elapsed_s=round(time.monotonic() - t0, 1),
               limitations=['nominal layout fit and nominal envelopes; real bin position (AprilTag) and robot front (D4) unmeasured',
                            'maps/layout/fixture unchanged; layout_walls is a drawn 2 cm wall model, not a map edit',
                            'reach = approach_r6.reachable_nominal not evaluated here (pose/path only)'])
    (out / 'decompose.json').write_text(json.dumps(rep, indent=1))
    print(json.dumps(dict(pocket=rep['pocket'], summary=summ), indent=1))


if __name__ == '__main__':
    main(*sys.argv[1:4])
