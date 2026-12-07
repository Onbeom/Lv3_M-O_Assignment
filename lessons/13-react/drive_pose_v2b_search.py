"""Drive pose v2b search = prereg v2 (Lv3 L3-29 conditions E3/E4, R1/R2/R3). Model only: no ROS, no device, no execution.

Reuses the geometry/visibility model of drive_pose_v2_search.py (imported, byte unchanged). Only the pre-registered
hard filters and the ranking change; PREREG_V2 is written with this file's SHA before any search.

Changes from prereg v1 (approved in L3-29):
  H3' robust front x (max over centre, 16 hold corners (+/-.03) and 6 extrinsic +/-2 deg cases) <= .30 m (rotation
      circle radius). The runtime start rule E1 (front rectangle seen_clear before moving) covers the gap .125..front.
  H4  removed from the hard filters (R2); min corridor is a ranking key only.
  H6  folded into H3' (extrinsic cases are part of the robust front x).
  Coverage (E4, ranking only): rotation-circle target cells seen by history (straight drive of HIST_M before the
      stop, frames shifted on a flat floor, depth trust 1.0 m) + current view + look poses + cells the body itself
      passed (body rectangle swept back by HIST_M). Runtime E4 still requires 100 % seen_clear before any in-place turn.
  Ranking (E3, chosen before the run): option B "current within 10 %": tier = passing rows whose max current
      <= 1.10 x the minimum max current of all passing rows; inside the tier sort by robust front x ascending, then
      coverage descending, min corridor descending, self-occlusion ascending; rows outside the tier follow, sorted by
      max current, then the same keys.
  S3 budget: S1/S2 survivors (cheap filter: centre front <= .30, no corridor filter) sorted by centre current, the
      first S3_CAP are evaluated (ranking is current-tiered, so the low-current end is the relevant one).
  E2 record: min straight visible band length along x over rows |y| <= E1 half width + .01, centre and corners;
      motion per frame at .08 m/s for 15 fps and for the .5 s image-stale limit must be shorter (recorded, not a filter).
Run: python3 drive_pose_v2b_search.py ../../artifacts/drive_pose_v2b_run1
"""
import hashlib, itertools, json, math, sys, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np

import drive_pose_v2_search as V1

HERE = Path(__file__).resolve().parent
ENVELOPES = HERE.parents[1] / 'artifacts/p3_se2_fixture_v2/envelopes.json'
PREREG_V2 = dict(
    schema='drive_pose_v2_prereg_v2', base_prereg='drive_pose_v2_prereg_v1', base_script='drive_pose_v2_search.py',
    lv3='L3-29 conditional approval E1..E4, R1..R3 (2026-12-05)',
    front_max_m=.30, hist_m=.30, frame_hz=15., stale_s=.5, v_max=.08, current_tier=1.10, s3_cap=6000, top_n=5,
    e1_half_width_m=None,                                   # filled from envelopes.json E1 (outline half width + .01)
    hard_filters=['H1 centre, 16 hold corners (+/-.03) and look poses inside OM-X - .05 (unchanged)',
                  'H2 FCL non-adjacent and lidar housing >= .010 m, no contact, lidar 75/83/91 mm (unchanged)',
                  "H3' robust front x <= .30: max over centre, 16 corners and 6 extrinsic cases of the nearest visible floor x for |y|<=.15",
                  'H5 image self-occlusion <= .10 at centre (unchanged)',
                  'H7 arm frames x <= .069 and z >= .20, centre and corners (unchanged)'],
    ranking='option B: tier max_current <= 1.10 x min; in tier robust_front_x asc, coverage_hist desc, min corridor desc, occlusion asc',
    coverage_rule='target = rotation circle r .30 minus body+pad (v1 sweep_targets); seen = union of current view shifted back '
                  'by 0..hist_m (history of a straight approach), look poses at the stop, and the body rectangle swept back by hist_m',
    e2_rule='band = min over rows |y| <= e1_half_width of the contiguous visible run along x (centre + corners); '
            'require v_max/frame_hz < band and v_max*stale_s < band (recorded)')


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def e1_half_width():
    e = json.loads(ENVELOPES.read_text())['E1']['poly']
    return round(max(abs(p[1]) for p in e) + .01, 4)


def history_cov(vis, look_vis, xs, ys, pre):
    """E4 coverage with history. vis/look_vis bool (len(xs), len(ys)); floor flat so earlier frames are shifts in x."""
    step = float(xs[1] - xs[0]); k = int(round(pre['hist_m'] / step))
    seen = vis.copy()
    for s in range(1, k + 1):
        seen[:-s] |= vis[s:]                    # a cell seen at x+d from the earlier pose is now at x
    for lv in look_vis:
        seen |= lv
    (bx0, bx1), (_, by1) = V1.PREREG['body_rect_m']
    X, Y = np.meshgrid(xs, ys, indexing='ij')
    seen |= (X >= bx0 - pre['hist_m']) & (X <= bx1) & (np.abs(Y) <= by1)      # cells the body itself passed
    tgt = V1.sweep_targets(xs, ys, V1.PREREG)
    return float((seen & tgt).sum() / tgt.sum()), int((tgt & ~seen).sum())


def band_len(vis, xs, ys, half):
    """Shortest contiguous visible run along x (rows |y| <= half); rows with no visible cell -> 0."""
    step = float(xs[1] - xs[0]); worst = math.inf
    for j, y in enumerate(ys):
        if abs(y) > half + 1e-9: continue
        col = vis[:, j]; best = run = 0
        for v in col:
            run = run + 1 if v else 0; best = max(best, run)
        worst = min(worst, best * step)
    return worst


def cheap2(q0):
    M = V1.model(); m = V1.PREREG['omx_margin_rad'] + V1.PREREG['hold_tol_rad']
    q = V1.centre_j1(q0)
    if q is None or not V1.in_omx(q, m) or not M.frames_ok(q): return None
    T = M.cam(q); u, v, z = V1.project(T, M.K, M.pts)
    slant = np.linalg.norm(M.pts - T[:3, 3], axis=1)
    vis = ((z > .01) & (u >= V1.INSET) & (u <= V1.W - V1.INSET) & (v >= V1.INSET) & (v <= V1.H - V1.INSET)
           & (slant <= V1.PREREG['depth_trust_slant_m'])).reshape(len(M.xs), len(M.ys))
    fg = V1.front_gap(vis, M.xs, M.ys, V1.PREREG['front_rows_abs_y_m'])
    if fg > PREREG_V2['front_max_m']: return None
    import capture_move_plan as CMP
    L, R = V1.corridor(vis, M.xs, M.ys)
    return dict(q=[round(x, 4) for x in q], cur=round(max(CMP.gravity(q)[1].values()), 1), L=L, R=R, front=fg)


def full2(q, pre=None):
    pre = pre or PREREG_V2; p1 = V1.PREREG; M = V1.model(); r = dict(q=[round(x, 5) for x in q], fail=[])
    corners_ = V1.hold_corners(q, p1['hold_tol_rad'])
    if not all(V1.in_omx(x, p1['omx_margin_rad']) for x in [q] + corners_): r['fail'].append('H1')
    if not all(M.frames_ok(x) for x in [q] + corners_): r['fail'].append('H7')
    vis_c, occ = M.visible(q); r['self_occlusion'] = round(occ, 4)
    if occ > p1['self_occlusion_max']: r['fail'].append('H5')
    rows, bands = [], []
    for x in [q] + corners_:
        v = vis_c if x is q else M.visible(x)[0]
        L, R = V1.corridor(v, M.xs, M.ys); rows.append((L, R, V1.front_gap(v, M.xs, M.ys, p1['front_rows_abs_y_m'])))
        bands.append(band_len(v, M.xs, M.ys, pre['e1_half_width_m']))
    r['corridor_L'], r['corridor_R'], r['front_x'] = rows[0]
    r['corners_min_corridor'] = round(min(min(a, b) for a, b, _ in rows), 4); r['corners_max_front'] = round(max(c for *_, c in rows), 4)
    ext = []
    for ax, s in itertools.product((0, 1, 2), (-1, 1)):
        v = M.visible(q, (ax, s * p1['extrinsic_perturb_deg']))[0]; L, R = V1.corridor(v, M.xs, M.ys)
        ext.append((min(L, R), V1.front_gap(v, M.xs, M.ys, p1['front_rows_abs_y_m'])))
    r['extrinsic_min_corridor'] = round(min(a for a, _ in ext), 4); r['extrinsic_max_front'] = round(max(b for _, b in ext), 4)
    r['robust_front_x'] = round(max(r['corners_max_front'], r['extrinsic_max_front']), 4)
    if not r['robust_front_x'] <= pre['front_max_m'] + 1e-9: r['fail'].append("H3'")
    r['min_corridor'] = round(min(r['corners_min_corridor'], r['extrinsic_min_corridor']), 4)
    r['band_min_m'] = round(min(bands), 4)
    r['e2'] = dict(per_frame_m=round(pre['v_max'] / pre['frame_hz'], 4), per_stale_m=round(pre['v_max'] * pre['stale_s'], 4),
                   ok=bool(pre['v_max'] / pre['frame_hz'] < r['band_min_m'] and pre['v_max'] * pre['stale_s'] < r['band_min_m']))
    best = None
    for th in p1['look_theta_candidates_rad']:
        lp = V1.look_poses(q, th)
        if not all(V1.in_omx(x, p1['omx_margin_rad']) for x in lp): continue
        lv = [M.visible(x)[0] for x in lp]
        cov, miss = history_cov(vis_c, lv, M.xs, M.ys, pre)
        cov0, _ = history_cov(vis_c, lv, M.xs, M.ys, dict(pre, hist_m=0.))
        cand = dict(theta=th, coverage_hist=round(cov, 4), unseen_cells=miss, coverage_no_hist=round(cov0, 4),
                    poses=[[round(a, 5) for a in x] for x in lp])
        if best is None or cov > best['coverage_hist'] + 1e-9: best = cand
        if miss == 0: best = cand; break
    r['look'] = best
    if best is None: r['fail'].append('H1')
    cmax, cc = V1.current(q); r['max_current_ma'] = round(cmax); r['centre_current_ma'] = cc
    r['max_current_ma_x1p5'] = round(cmax * p1['current_sensitivity'])
    return r


def rank_rows(rows, tier=None):
    """Option B (pre-registered). Returns rows in rank order with 'tier' flag."""
    if not rows: return []
    lo = min(r['max_current_ma'] for r in rows); lim = (tier or PREREG_V2['current_tier']) * lo
    key = lambda r: (r['robust_front_x'], -(r['look'] or {}).get('coverage_hist', 0), -r['min_corridor'], r['self_occlusion'])
    a = sorted([r for r in rows if r['max_current_ma'] <= lim + 1e-9], key=key)
    b = sorted([r for r in rows if r['max_current_ma'] > lim + 1e-9], key=lambda r: (r['max_current_ma'],) + key(r))
    for r in a: r['tier'] = True
    for r in b: r['tier'] = False
    return a + b


def fcl_rows(r, ex):
    qs = [r['q']] + V1.hold_corners(r['q'], V1.PREREG['hold_tol_rad']) + ((r['look'] or {}).get('poses') or [])
    res = list(ex.map(V1.fcl, [qs[i::6] for i in range(6)]))
    return {n: dict(min_m=min(x[n]['min_m'] for x in res), lidar_min_m=min(x[n]['lidar_min_m'] for x in res),
                    contacts=sorted({c for x in res for c in x[n]['contacts']})) for n in V1.LIDAR_URDFS}


def main():
    out = Path(sys.argv[1])
    if out.exists(): raise SystemExit('output folder exists; use a new folder')
    out.mkdir(parents=True)
    PREREG_V2['e1_half_width_m'] = e1_half_width()
    (out / 'prereg.json').write_text(json.dumps(dict(PREREG_V2, script_sha256=sha(__file__), base_script_sha256=sha(V1.__file__),
                                                     base_prereg=V1.PREREG, envelopes_sha256=sha(ENVELOPES), written_unix=time.time()), indent=1))
    import capture_lidar_measured as LM, drive_pose_contract as D
    from capture_limits_fcl import URDF, BIN
    for mm in V1.PREREG['lidar_cases_mm']:
        p = out / f'robot_lidar_{int(mm)}mm.urdf'; LM.make_urdf(p, mm / 1000); V1.LIDAR_URDFS[f'lidar_{int(mm)}mm'] = p
    t0 = time.time(); m = V1.PREREG['omx_margin_rad'] + V1.PREREG['hold_tol_rad']
    rng = [np.round(np.arange(lo + m, hi - m + 1e-9, .05), 4) for lo, hi in V1.LIM_OMX[1:]]
    g1 = [(0., a, b, c) for a, b, c in itertools.product(*rng)]
    with ProcessPoolExecutor(20) as ex:
        s1 = sorted([r for r in ex.map(cheap2, g1, chunksize=500) if r], key=lambda r: r['cur'])
        seeds = s1[:40]
        g2 = {tuple(np.round([0., r['q'][1] + a, r['q'][2] + b, r['q'][3] + c], 4)) for r in seeds
              for a, b, c in itertools.product(np.arange(-.04, .041, .02), repeat=3)}
        s2 = sorted([r for r in ex.map(cheap2, sorted(g2), chunksize=100) if r], key=lambda r: r['cur'])
        uniq, seen = [], set()
        for r in sorted(s2 + s1, key=lambda r: r['cur']):
            k = tuple(np.round(r['q'][1:], 2))
            if k not in seen: seen.add(k); uniq.append(r)
        evaluated = uniq[:PREREG_V2['s3_cap']]
        s3 = list(ex.map(full2, [r['q'] for r in evaluated], chunksize=4))
        refs = dict(read3=list(D.CENTER_LOGICAL), read3_centred=V1.centre_j1(list(D.CENTER_LOGICAL)), P1_scratch=[-.123, -.7, -.7, 1.9],
                    Q1_run3=[-.1112, -.7407, -.7125, 1.9293], Q2_run3=[-.0989, -.7207, -.7625, 1.9093])
        ref_rows = dict(zip(refs, ex.map(full2, list(refs.values()))))
    passing = rank_rows([r for r in s3 if not r['fail']])
    chosen = []
    with ProcessPoolExecutor(6) as ex:
        for r in passing:
            r['fcl'] = fcl_rows(r, ex)
            ok = all(v['min_m'] >= V1.PREREG['fcl_pass_m'] and v['lidar_min_m'] >= V1.PREREG['fcl_pass_m'] and not v['contacts']
                     for v in r['fcl'].values())
            if not ok: r['fail'].append('H2'); continue
            chosen.append(r)
            if len(chosen) >= PREREG_V2['top_n']: break
        for k, r in ref_rows.items():
            r['fcl'] = fcl_rows(r, ex)
    tally = {}
    for r in s3:
        for h in r['fail']: tally[h] = tally.get(h, 0) + 1
    keys = ('q', 'fail', 'tier', 'max_current_ma', 'max_current_ma_x1p5', 'robust_front_x', 'front_x', 'min_corridor', 'corridor_L',
            'corridor_R', 'band_min_m', 'self_occlusion')
    rep = dict(schema='drive_pose_v2b_search_v1', execution_allowed=False, physical_pose_certified=False,
               counts=dict(s1_grid=len(g1), s1_pass=len(s1), s2_grid=len(g2), s2_pass=len(s2), unique=len(uniq), s3_evaluated=len(s3),
                           s3_pass_non_fcl=len(passing), fcl_checked=sum(1 for r in passing if 'fcl' in r), chosen=len(chosen)),
               s3_fail_tally=tally, chosen=chosen, references=ref_rows,
               rank_head=[{k: r.get(k) for k in keys} | dict(look=r.get('look')) for r in passing[:40]],
               s3_rows=[{k: r.get(k) for k in keys} | dict(coverage_hist=(r.get('look') or {}).get('coverage_hist'),
                                                          look_theta=(r.get('look') or {}).get('theta')) for r in s3],
               elapsed_s=round(time.time() - t0, 1),
               sources=dict(script_sha256=sha(__file__), base_script_sha256=sha(V1.__file__), urdf_sha256=sha(URDF), fcl_binary_sha256=sha(BIN)),
               limitations=['nominal URDF/K; real D435 extrinsics, intrinsics, cable and sag not modelled',
                            'current is a static gravity estimate; real load was larger than this model before (0-BS) -> compare only',
                            'history coverage assumes a straight approach of hist_m on a flat floor; runtime E4 uses the real history',
                            'FCL samples centre, 16 hold corners and look poses only; motion into the pose is not checked',
                            f"S3 evaluates the {PREREG_V2['s3_cap']} lowest-current survivors only (pre-registered budget)"])
    (out / 'search.json').write_text(json.dumps(rep, indent=1))
    print(json.dumps(dict(counts=rep['counts'], tally=tally, elapsed=rep['elapsed_s'],
                          chosen=[{k: r.get(k) for k in keys} | dict(look=r['look'], fcl=r['fcl'], e2=r['e2']) for r in chosen],
                          refs={k: {kk: r.get(kk) for kk in keys} for k, r in ref_rows.items()}), ensure_ascii=False)[:8000])


if __name__ == '__main__':
    main()
