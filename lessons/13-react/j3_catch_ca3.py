"""C-A3 addendum: j3 catch near raw 3505-3513 during the from-present unfold (model only, PC only, no device).

Same FCL model / pair rule as capture_move_plan_v2.check_pose (nominal R6 meshes, floor z=0, lidar box 75/83/91 mm via
capture_lidar_measured.make_urdf, relevant = non-adjacent pairs with an arm link + arm~floor), but the gripper opening
is a parameter (check_pose fixes .01 m). Gripper tick -> m as opencr_readonly.py: (t-2048)*pi/2048 * -0.015.
 (1) full pair list returned by the probe at the held pose, with the checker's keep/ignore class;
 (2) j3 3531 -> 3420 every 4 ticks (+3420), j2 715, j1 {2589, 2782} x j4 {2513, 2441} x grip x lidar;
 (3) first-move candidates from the held pose [2589,715,3509,2513] (<= 4-tick samples), then the rest of
     path_from_present (v13o, <= 1 deg samples as the plan checker).
Run: python3 j3_catch_ca3.py <out_dir (exists, e.g. artifacts/comp_sweep_ca3_v1)> [--workers N]
"""
import argparse, json, math, subprocess, sys, tempfile, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import capture_limits_fcl as F
import capture_lidar_measured as LV1
import capture_move_plan as P1
import capture_move_plan_v2 as P2
import comp_sweep_ca3 as C
from camera_surface_audit import export_geometry
import numpy as np
from scipy.spatial import ConvexHull
import capture_pose_v2_geometry as G

HELD = [2589, 715, 3509, 2513]
MORNING_START = [2782, 713, 3550, 2439]
GRIPS = {'checker_.010': .01, 'tick1911_.0032': round(-.015 * (1911 - 2048) * math.pi / 2048, 4),
         'tick1167_.0203->.019(urdf max)': .019}
J3_SWEEP = list(range(3531, 3419, -4)) + [3420]
MIN_CLEAR = .010
SELF = {'link2', 'link3', 'link4', 'link5', 'gripper_left_link', 'gripper_right_link', 'wrist_bracket', 'camera_link'}


PEN_PAIRS = [('link2', x) for x in ('link4', 'link5', 'wrist_bracket', 'gripper_left_link', 'gripper_right_link', 'camera_link')] + \
            [('link3', 'link5'), ('link3', 'gripper_left_link'), ('link3', 'gripper_right_link'), ('link3', 'wrist_bracket')]


def verts(q, grip):
    """capture_pose_v2_geometry.arm_vertices with the gripper opening as a parameter."""
    tree, meshes, _, _ = G._cache()
    pos = dict(zip(('joint1', 'joint2', 'joint3', 'joint4'), q))
    pos.update(gripper_left_joint=grip, gripper_right_joint=grip, wheel_left_joint=0., wheel_right_joint=0.)
    out = {}
    for n, parts in meshes.items():
        t = tree.transform(n, pos, root='base_footprint')
        out[n] = np.vstack([v @ (t @ o)[:3, :3].T + (t @ o)[:3, 3] for o, v in parts])
    return out


def hull_depth(pts, hull_pts):
    """Max depth (m) of pts inside the CONVEX HULL of hull_pts (0 = none inside). Proxy only: hulls of non-convex
    links (U brackets) are larger than the real solid, so depth is over-estimated; use it as a trend along j3."""
    eq = ConvexHull(hull_pts).equations
    s = pts @ eq[:, :3].T + eq[:, 3]
    d = -s.max(axis=1)
    return float(max(d.max(), 0.))


def self_pen(q, grip):
    v = verts(q, grip); out = {}
    for a, b in (sorted(x) for x in PEN_PAIRS):
        out[f'{a}~{b}'] = dict(b_in_hull_a_mm=round(hull_depth(v[b], v[a]) * 1000, 2),
                                             a_in_hull_b_mm=round(hull_depth(v[a], v[b]) * 1000, 2))
    return out


def logical(t):
    return [P1.to_raw(a) - o for a, o in zip(t, P2.OFFSETS)]


def probe(args):
    """All probe pairs (min distance per link pair) + the checker's relevant subset + lidar vertex penetration."""
    urdf, ticks, grip = args
    q = logical(ticks)
    data, _ = export_geometry(str(urdf), str(F.REPO), q, grip)
    n, rest = data.split('\n', 1)
    data = f'{int(n) + 1}\n{rest}{P1.FLOOR}'
    with tempfile.TemporaryDirectory(prefix='p3-j3c-') as t:
        p = Path(t) / 'g.txt'; p.write_text(data)
        r = subprocess.run([str(F.BIN), str(p)], text=True, capture_output=True, timeout=60, check=True)
    allp, rel = {}, {}
    for x in json.loads(r.stdout)['pairs']:
        a, b = x['a'][0], x['b'][0]
        k = '~'.join(sorted((a, b))); allp[k] = min(allp.get(k, 9.), x['min_distance_m'])
        if F.relevant(a, b) or ('floor' in (a, b) and (a in F.ARM or b in F.ARM)):
            rel[k] = min(rel.get(k, 9.), x['min_distance_m'])
    pen = P2.penetration(urdf, q)   # penetration() ignores the gripper opening (arm_vertices at its own default)
    pen['_self_hull_proxy'] = self_pen(q, grip)
    return allp, rel, pen


def _init(geo):
    P2._URDF_GEO.update(geo)


def mm(v):
    return round(v * 1000, 2)


def is_self(k):
    a, b = k.split('~')
    return a in SELF and b in SELF


def seg(cur, j, t, step):
    out = []; cur = list(cur)
    while cur[j] != t:
        d = t - cur[j]; cur[j] += max(-step, min(step, d)); out.append(list(cur))
    return out


def classify_pairs(allp):
    rows = []
    for k in sorted(allp):
        a, b = k.split('~')
        if 'floor' in (a, b):
            cls = 'kept: arm~floor' if (a in F.ARM or b in F.ARM) else 'ignored: floor vs non-arm'
        elif a == b:
            cls = 'ignored: same link'
        elif frozenset((a, b)) in F.ADJ:
            cls = 'ignored: adjacent (ADJ list)'
        elif a in F.ARM or b in F.ARM:
            cls = 'kept: arm self-collision' if is_self(k) else 'kept: arm vs body/lidar/link1'
        else:
            cls = 'ignored: body-internal (no arm link)'
        rows.append(dict(pair=k, cls=cls))
    return rows


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('out_dir'); ap.add_argument('--workers', type=int, default=8)
    a = ap.parse_args(); out = Path(a.out_dir); out.mkdir(parents=True, exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix='p3-j3c-urdf-'))
    urdfs = {}
    for v in P2.LIDAR_MM:
        u = work / f'robot_lidar_{int(v)}mm.urdf'; geo = LV1.make_urdf(u, v / 1000)
        P2._URDF_GEO[str(u)] = P2.lidar_geometry(geo); urdfs[f'lidar_{int(v)}mm'] = u
        assert C.sha(u) == C.sha(C.REPO / f'artifacts/capture_pose_v2/move_plan_v1/robot_lidar_{int(v)}mm.urdf')
    ns, code = C.extract_tool(C.REL_O / 'r6_capture_move.py')
    target = json.loads(C.UNFOLD.read_text())['target_ticks']
    t0 = time.time()
    res = dict(schema='j3_catch_ca3_v1', model_only=True, execution_allowed=False, held_pose=HELD, morning_start=MORNING_START,
               grips_m=GRIPS, gripper_tick_to_m='opencr_readonly.py: (t-2048)*pi/2048 * -0.015 (1167 -> .0203 > urdf upper .019, clamped)',
               source_sha256=C.sha(__file__), plan_checker_sha256=C.sha(C.HERE / 'capture_move_plan_v2.py'),
               urdf_link_collision_note='link1 collision = 0.05 m box (not a mesh); link2..link4 = OM-X meshes; '
                                        'link5 = project3_link5 mesh; wrist_bracket/camera_link = project3 mount meshes; '
                                        'gripper_left/right = OM-X gripper meshes; base_scan = lidar box variant')
    with ProcessPoolExecutor(a.workers, initializer=_init, initargs=(dict(P2._URDF_GEO),)) as ex:
        # (1) pair list at the held pose
        allp, rel, _ = probe((urdfs['lidar_83mm'], HELD, .01))
        res['pairs_at_held_pose_83mm'] = [dict(r, d_mm=mm(allp[r['pair']])) for r in classify_pairs(allp)]
        # (2) j3 sweep
        cases = [(j1, j4, g, lid) for j1 in (2589, 2782) for j4 in (2513, 2441) for g in GRIPS for lid in urdfs]
        jobs = [(urdfs[lid], [j1, 715, j3, j4], GRIPS[g]) for j1, j4, g, lid in cases for j3 in J3_SWEEP]
        outs = list(ex.map(probe, jobs, chunksize=4))
        sweep = []; i = 0
        for j1, j4, g, lid in cases:
            rows = outs[i:i + len(J3_SWEEP)]; i += len(J3_SWEEP)
            samples = []
            for j3, (allp, rel, pen) in zip(J3_SWEEP, rows):
                wk = min(rel, key=lambda k: (rel[k], k)); selfp = {k: v for k, v in rel.items() if is_self(k)}
                ws = min(selfp, key=lambda k: (selfp[k], k))
                samples.append(dict(j3=j3, min_pair=wk, min_mm=mm(rel[wk]), min_self_pair=ws, min_self_mm=mm(selfp[ws]),
                                    below_10mm={k: mm(v) for k, v in sorted(rel.items()) if v < MIN_CLEAR},
                                    lidar_pen_mm={k: round(v * 1000, 2) for k, v in pen.items() if k[0] != '_' and v > 0},
                                    self_hull_proxy_mm=pen['_self_hull_proxy']))
            # pairs whose distance has a local minimum / closes in 3500..3520 (any pair < 30 mm there)
            trend = {}
            keys = sorted(set().union(*[r[1].keys() for r in rows]))
            for k in keys:
                ds = [r[1].get(k, 9.) for r in rows]
                near = [d for j3, d in zip(J3_SWEEP, ds) if 3500 <= j3 <= 3520]
                if min(near) < .03:
                    trend[k] = dict(d_3531_mm=mm(ds[0]), min_3500_3520_mm=mm(min(near)), d_3420_mm=mm(ds[-1]),
                                    closing_into_3510=min(near) < min(ds[0], ds[-1]) - .0005)
            sweep.append(dict(j1=j1, j4=j4, grip=g, lidar=lid, samples=samples, pairs_under_30mm_near_3510=trend))
        res['j3_sweep'] = sweep
        print('sweep done', round(time.time() - t0), flush=True)
        # (3) candidates
        pre = int(round((math.radians(ns['FP_PRE_Q3_DEG']) + P2.OFFSETS[2]) * 4096 / (2 * math.pi) + 2048))
        cand = {'a_j4_to_2441_then_j3': [(3, 2441), (2, pre)], 'b_j1_to_2782_then_j3': [(0, 2782), (2, pre)],
                'c_path_from_present_j3_first': [(2, pre)], 'd_j4_to_2585_then_j3': [(3, 2585), (2, pre)]}
        cres = {}
        for name, moves in cand.items():
            first = [list(HELD)]
            for j, t in moves:
                first += seg(first[-1], j, t, 4)
            rest_wps = ns['path_from_present'](first[-1], target, P2.OFFSETS)
            rr = C.runs(first[-1], rest_wps)
            rest_s, _ = P1.path_samples(first[-1], [(j, rest_wps[b][j]) for j, a_, b, d in rr])
            rest = [s[1] for s in rest_s[1:]]
            cres[name] = dict(first_moves=[[j + 1, t] for j, t in moves], first_n=len(first), rest_runs=[[j + 1, rest_wps[b]] for j, a_, b, d in rr],
                              rest_n=len(rest), first=[], rest={})
            for g in GRIPS:
                for lid, u in urdfs.items():
                    rows = list(ex.map(probe, [(u, p, GRIPS[g]) for p in first], chunksize=4))
                    cres[name]['first'].append(dict(grip=g, lidar=lid, **summarise(first, rows)))
            for lid, u in urdfs.items():
                rows = list(ex.map(probe, [(u, p, .01) for p in [first[-1]] + rest], chunksize=4))
                cres[name]['rest'][lid] = summarise([first[-1]] + rest, rows)
            print(name, 'done', round(time.time() - t0), flush=True)
        res['candidates'] = cres
        res['pre80_tick'] = pre
    (out / 'path_candidates.json').write_text(json.dumps(res, indent=1))
    sec = section(res)
    (out / 'TABLE_path_candidates.md').write_text(sec)
    tm = out / 'TABLE.md'
    if tm.exists() and '## j3 catch' not in tm.read_text():
        tm.write_text(tm.read_text() + '\n' + sec)
    print('done', round(time.time() - t0), C.sha(out / 'path_candidates.json'))


def summarise(poses, rows):
    d0, _, p0 = rows[0][1], None, rows[0][2]
    eng = {k for k, v in d0.items() if v < MIN_CLEAR}
    worst = (9., None, None); worst_ne = (9., None, None); closing = {}; deeper = {}; new_c = set()
    c0 = {k for k, v in d0.items() if v <= 0}
    for p, (allp, rel, pen) in zip(poses, rows):
        for k, v in rel.items():
            if v < worst[0]:
                worst = (v, k, p)
            if k not in eng and v < worst_ne[0]:
                worst_ne = (v, k, p)
            if k in eng and (v > 0 or d0[k] > 0) and v < d0[k] - (P2.MONO_TOL if P2.lidar_pair(k) else .001):
                closing.setdefault(k, (mm(d0[k]), mm(v), p))
            if v <= 0 and k not in c0:
                new_c.add(k)
        for k, v in pen.items():
            if k[0] == '_':
                continue
            if v > p0.get(k, 0.) + P2.MONO_TOL:
                deeper.setdefault(k, (round(p0.get(k, 0.) * 1000, 2), round(v * 1000, 2), p))
    sp0 = rows[0][2]['_self_hull_proxy']; hull = {}
    for k in sp0:
        for side in ('b_in_hull_a_mm', 'a_in_hull_b_mm'):
            vals = [r[2]['_self_hull_proxy'][k][side] for r in rows]
            if max(vals) > 0:
                i = int(np.argmax(vals))
                hull[f'{k}:{side}'] = dict(start=vals[0], max=vals[i], max_at=poses[i], end=vals[-1], increase=round(vals[i] - vals[0], 2))
    return dict(self_hull_proxy=hull, min_all_mm=mm(worst[0]), min_all_pair=worst[1], min_all_at=worst[2],
                min_not_engaged_mm=mm(worst_ne[0]), min_not_engaged_pair=worst_ne[1], min_not_engaged_at=worst_ne[2],
                engaged_at_start={k: mm(d0[k]) for k in sorted(eng)}, engaged_closing=closing, lidar_penetration_deeper=deeper,
                new_contacts=sorted(new_c), pass_10mm_not_engaged=worst_ne[0] >= MIN_CLEAR and not new_c and not closing and not deeper)


def section(res):
    L = ['## j3 catch (held pose [2589,715,3509,2513]) — model check', '',
         'Pair rule = capture_move_plan_v2.check_pose (arm self-collision non-adjacent pairs ARE included; adjacent pairs '
         '(link2~link3, link3~link4, link4~link5, link5~gripper/bracket/camera, base_link~link1, link1~link2 ...) are NOT). '
         'Full list: path_candidates.json `pairs_at_held_pose_83mm`.', '',
         '### j3 3531 -> 3420 (j2 715), min over kept pairs, lidar 83 mm, grip .010 (checker)', '',
         '| j1 | j4 | j3=3531 | 3519 | 3511 | 3507 | 3499 | 3479 | 3451 | 3420 | pairs < 30 mm closing into 3500..3520 |', '|---|---|---|---|---|---|---|---|---|---|---|']
    for s in res['j3_sweep']:
        if s['lidar'] != 'lidar_83mm' or s['grip'] != 'checker_.010':
            continue
        by = {x['j3']: x for x in s['samples']}
        cells = [f"{by[j]['min_mm']} {by[j]['min_pair']}" for j in (3531, 3519, 3511, 3507, 3499, 3479, 3451, 3420)]
        cl = ', '.join(f"{k} {v['d_3531_mm']}->{v['min_3500_3520_mm']}->{v['d_3420_mm']}" for k, v in s['pairs_under_30mm_near_3510'].items() if v['closing_into_3510']) or 'none'
        L.append(f"| {s['j1']} | {s['j4']} | " + ' | '.join(cells) + f' | {cl} |')
    L += ['', '### self-contact depth PROXY along j3 (arm-vertex depth inside the other link\'s CONVEX HULL, mm; over-estimates, trend only)', '',
          '| j1 | j4 | grip | pair:side | 3531 | 3519 | 3511 | 3507 | 3499 | 3479 | 3451 | 3420 |', '|---|---|---|---|---|---|---|---|---|---|---|---|']
    for s in res['j3_sweep']:
        if s['lidar'] != 'lidar_83mm':
            continue
        by = {x['j3']: x['self_hull_proxy_mm'] for x in s['samples']}
        for k in ('link2~link5', 'link2~link4', 'link3~link5', 'gripper_left_link~link2', 'link2~wrist_bracket'):
            for side in ('b_in_hull_a_mm', 'a_in_hull_b_mm'):
                vals = [by[j][k][side] for j in (3531, 3519, 3511, 3507, 3499, 3479, 3451, 3420)]
                if max(vals) > 0:
                    a_, b_ = k.split('~'); lab = f'{b_} in hull({a_})' if side.startswith('b') else f'{a_} in hull({b_})'
                    L.append(f"| {s['j1']} | {s['j4']} | {s['grip']} | {lab} | " + ' | '.join(str(v) for v in vals) + ' |')
    L += ['', '### candidates from the held pose (first moves at <= 4 ticks; rest = path_from_present at <= 1 deg, grip .010)', '',
          '| cand | grip | lidar | first: min not-engaged mm (pair) | engaged closing / deeper / new contacts | link5 in hull(link2) start/max/end | rest min not-engaged | pass first / rest |', '|---|---|---|---|---|---|---|---|']
    for n, c in res['candidates'].items():
        for f in c['first']:
            r = c['rest'][f['lidar']]
            bad = ', '.join(list(f['engaged_closing']) + [k + ' deeper' for k in f['lidar_penetration_deeper']] + [k + ' NEW' for k in f['new_contacts']]) or '-'
            h = f['self_hull_proxy'].get('link2~link5:b_in_hull_a_mm'); hs = f"{h['start']}/{h['max']}/{h['end']}" if h else '0'
            L.append(f"| {n} | {f['grip']} | {f['lidar']} | {f['min_not_engaged_mm']} ({f['min_not_engaged_pair']}) | {bad} | {hs} | "
                     f"{r['min_not_engaged_mm']} ({r['min_not_engaged_pair']}) | {'ok' if f['pass_10mm_not_engaged'] else 'FAIL'} / {'ok' if r['pass_10mm_not_engaged'] else 'FAIL'} |")
    return '\n'.join(L) + '\n'


if __name__ == '__main__':
    sys.exit(main())
