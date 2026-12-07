"""L3-14 C5: folded start (actual read6 snapshot) -> side capture pose B-left, and the exact reverse fold (model only).

capture_move_plan.py (v1, read3 target, bound by SHA in v13c) is kept byte-identical; this file imports its helpers.
Phases (Lv3 C5 + user answer "rotating while folded hits motor 3 on the lidar"): (1) unfold j2..j4 with joint1 held at
its start value, (2) rotate joint1 to B, (3) align (only if the unfold target differs from B's j2..j4).
Every <=1 deg sample is checked with FCL (nominal arm meshes, floor z=0) on THREE lidar variants: user-measured
83 +- 8 mm (75/83/91 mm, housing 38.5 mm square + 3 mm, height 41 + 3 mm). A plan is ok only if all three pass:
- support pairs engaged at the start (contact or < 10 mm, not involving base_scan): may only separate (v1 rule,
  1 mm tolerance) until >= 10 mm, then stay >= 10 mm.
- lidar pairs engaged at the start (START-CONTACT EXCEPTION, L3-15 separate approval item, NOT self-approved here):
  only base_scan~link5 / base_scan~gripper_left_link; FCL distance non-decreasing and vertex penetration depth
  non-increasing at every sample (0.1 mm numeric tolerance); all must reach >= 10 mm before the first joint1 sample.
- every other pair >= 10 mm at every sample; no new contacts; final pose >= 10 mm everywhere, inside LIM_CAPTURE_V2.
- static expected current <= 540 mA at every sample (v1 gravity model).
Run: python3 capture_move_plan_v2.py <snapshot.json> <new out_dir> [--workers N]
"""
import argparse, hashlib, json, math, sys, tempfile, time, subprocess
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np
import capture_limits as CL
import capture_limits_v2 as CL2
import capture_limits_fcl as F
import capture_lidar_measured as LV1
import capture_move_plan as P1
import capture_pose_v2_geometry as G
from camera_surface_audit import export_geometry

OFFSETS = P1.OFFSETS
LIDAR_MM = (75., 83., 91.)
# Start-contact exception scope: lidar pairs IN CONTACT in the model at the actual read6 start (data-derived per lidar
# case and recorded). Try 1 hard-coded {link5, gripper_left_link} from the min-pair report and was rejected at sample 0
# because base_scan~gripper_right_link also overlaps (move_plan_try1_fixed_pairs/). Lidar pairs only < 10 mm (not in
# contact) at the start get no exception: they must stay >= their start distance and reach 10 mm before joint1 as well.
# Lv3 L3-15 (1): the exception is approved for exactly these three base_scan pairs, and only when already engaged
# (< 10 mm) at the start sample. Any other lidar pair engaged at the start is refused; new contacts after the start
# are refused by the generic new_contacts rule.
LIDAR_EXCEPTION_PAIRS = frozenset({'base_scan~link5', 'base_scan~gripper_left_link', 'base_scan~gripper_right_link'})
MONO_TOL = 1e-4
_URDF_GEO = {}


def lidar_pair(k):
    return 'base_scan' in k.split('~')


def check_pose(args):
    """Relevant pair distances (FCL, -1 = contact) + vertex penetration depth of arm links into the lidar box."""
    urdf, q = args
    data, _ = export_geometry(str(urdf), str(F.REPO), q, .01)
    n, rest = data.split('\n', 1)
    data = f'{int(n) + 1}\n{rest}{P1.FLOOR}'
    with tempfile.TemporaryDirectory(prefix='p3-plan2-') as t:
        p = Path(t) / 'g.txt'; p.write_text(data)
        r = subprocess.run([str(F.BIN), str(p)], text=True, capture_output=True, timeout=60, check=True)
    rel = {}
    for x in json.loads(r.stdout)['pairs']:
        a, b = x['a'][0], x['b'][0]
        if F.relevant(a, b) or ('floor' in (a, b) and (a in F.ARM or b in F.ARM)):
            k = '~'.join(sorted((a, b))); rel[k] = min(rel.get(k, 9.), x['min_distance_m'])
    return rel, penetration(urdf, q)


def penetration(urdf, q):
    """Max depth (m) of any arm collision-mesh vertex inside the lidar box, per arm link (0 = no vertex inside).
    Vertex proxy: edges/faces crossing the box without a vertex inside are not measured (FCL contact flag covers them)."""
    geo = _URDF_GEO[str(urdf)]
    c = np.array(geo['box_center']); half = np.array(geo['box']) / 2
    out = {}
    for link, v in G.arm_vertices(q).items():
        d = half - np.abs(v - c)
        inside = np.all(d > 0, axis=1)
        out['base_scan~' + link if 'base_scan' < link else link + '~base_scan'] = float(d[inside].min(axis=1).max()) if inside.any() else 0.
    return out


def lidar_geometry(geo):
    """Box centre in base_footprint for a capture_lidar_measured.make_urdf variant (scan joint moved along x only)."""
    _, _, scan, _ = G._cache()
    centre = scan[:3, 3].copy(); centre[0] += geo['scan_joint_x'] - geo['urdf_x_was']; centre[2] += geo['box_center_z_rel']
    return dict(box_center=centre.tolist(), box=list(geo['box']))


def evaluate(samples, rows, first_j1):
    """rows[k] = (fcl pair distances, lidar penetration). first_j1 = index of the first sample that moves joint1."""
    d0, p0 = rows[0]
    c0 = {k for k, d in d0.items() if d <= 0}
    engaged = {k for k, d in d0.items() if d < CL.MIN_CLEAR_M}
    lidar_eng = {k for k in engaged if lidar_pair(k)}
    problems = []
    if lidar_eng - LIDAR_EXCEPTION_PAIRS:
        problems.append(dict(sample=0, ticks=samples[0][1], lidar_start_pair_not_approved=sorted(lidar_eng - LIDAR_EXCEPTION_PAIRS)))
    released = set(); prev_c = set(c0); prev_d = dict(d0); prev_p = dict(p0)
    for idx, ((seg, ticks, _), (rel, pen)) in enumerate(zip(samples[1:], rows[1:]), start=1):
        if idx == first_j1:   # state of the last sample BEFORE joint1 moves
            pending = sorted(k for k in lidar_eng if k not in released)
            if pending:
                problems.append(dict(sample=idx - 1, ticks=samples[idx - 1][1], lidar_not_released_before_joint1=pending))
        contacts = {k for k, d in rel.items() if d <= 0}
        if not contacts <= prev_c:
            problems.append(dict(sample=idx, ticks=ticks, segment=seg, new_contacts=sorted(contacts - prev_c)))
        closing, near, deeper = [], [], []
        for k, d in rel.items():
            if k in engaged and k not in released:
                if d >= CL.MIN_CLEAR_M:
                    released.add(k)
                elif lidar_pair(k):
                    if (d > 0 or prev_d.get(k, d) > 0) and d < prev_d.get(k, d) - MONO_TOL:
                        closing.append(k)
                    if pen.get(k, 0.) > prev_p.get(k, 0.) + MONO_TOL:
                        deeper.append(k)
                elif d < prev_d.get(k, d) - .001:
                    closing.append(k)
            elif d < CL.MIN_CLEAR_M:
                near.append(k)
        if closing:
            problems.append(dict(sample=idx, ticks=ticks, segment=seg, engaged_pair_closing=sorted(closing)))
        if deeper:
            problems.append(dict(sample=idx, ticks=ticks, segment=seg, lidar_penetration_increasing=sorted(deeper)))
        if near:
            problems.append(dict(sample=idx, ticks=ticks, segment=seg, below_clearance=sorted(near)))
        prev_c, prev_d, prev_p = contacts, rel, pen
    last = rows[-1][0]
    if any(d < CL.MIN_CLEAR_M for d in last.values()):
        problems.append(dict(ticks=samples[-1][1], final_pose_not_clear=sorted(k for k, d in last.items() if d < CL.MIN_CLEAR_M)))
    return sorted(c0), sorted(engaged), problems


def candidates(start, target):
    q3 = lambda deg: P1.to_tick(math.radians(deg) + OFFSETS[2])
    rot = [(0, target[0])]
    rest = [(1, target[1]), (2, target[2]), (3, target[3])]
    out = {f'q3_split{d}': [(2, q3(d))] + rest + rot for d in (60, 70, 50, 80)}
    out['q3_first'] = [(2, target[2]), (1, target[1]), (3, target[3])] + rot
    out['q2_first'] = rest + rot
    out['q4_first'] = [(3, target[3]), (2, target[2]), (1, target[1])] + rot
    # try 1: q4_first failed only because the first j4 degrees push link5 slightly deeper / closer to the lidar.
    for d in (90, 85, 80, 75):
        out[f'q3_pre{d}_q4'] = [(2, q3(d)), (3, target[3]), (2, target[2]), (1, target[1])] + rot
    q2 = lambda deg: P1.to_tick(math.radians(deg) + OFFSETS[1])
    for d in (-115, -110):
        out[f'q2_pre{-d}_q4'] = [(1, q2(d)), (3, target[3]), (2, target[2]), (1, target[1])] + rot
    return out


def analyse(start, specs, urdfs, ex):
    samples, segs = P1.path_samples(start, specs)
    qs = [[P1.to_raw(t) - o for t, o in zip(ticks, OFFSETS)] for _, ticks, _ in samples]
    first_j1 = next((i for i, (_, t, _) in enumerate(samples) if i and t[0] != start[0]), len(samples))
    per = {}
    for name, u in urdfs.items():
        rows = list(ex.map(check_pose, [(u, q) for q in qs], chunksize=4))
        c0, eng, problems = evaluate(samples, rows, first_j1)
        lid = [min((d for k, d in r.items() if lidar_pair(k)), default=9.) for r, _ in rows]
        per[name] = dict(ok=not problems, start_contacts=c0, start_engaged=eng, n_problems=len(problems), problems=problems[:30],
                         final_min_clearance_m=min(rows[-1][0].values()),
                         lidar_min_after_release_m=min(lid[first_j1:]) if first_j1 < len(lid) else None,
                         min_floor_distance_m=min(d for r, _ in rows for k, d in r.items() if 'floor' in k),
                         start_lidar_penetration_m={k: v for k, v in rows[0][1].items() if v > 0})
    load = P1.load_summary(samples)
    over = load['max_expected_current_ma'] > P1.CURRENT_PLAN_LIMIT_MA
    ok = all(v['ok'] for v in per.values()) and not over
    return dict(order=[[j + 1, t] for j, t in specs], ok=ok, n_samples=len(samples), first_joint1_sample=first_j1,
                lidar_cases=per, current_over_limit=over, load=load, segments=segs), samples


def header(kind, start, target, waypoints, res, ok, spread=None):
    h = P1.header(kind, start, target, waypoints, res, ok, spread)
    h.update(envelope_id=CL2.ENVELOPE_ID_V2, envelope_sha256=CL.limits_sha(CL2.LIM_CAPTURE_V2), source_sha256=F.sha(__file__),
             plan_version='capture_side_v2_B_left', capture_side='left',
             limitations=h['limitations'] + ['lidar at 75/83/91 mm (user eyeball 83 +- 8); model overlaps the lidar at read6 although the real '
                                             'gripper does not touch it -> lidar height / folded approximation differ from the real robot',
                                             'start-contact exception for base_scan pairs needs separate Lv3 approval (L3-15)'])
    return h


def plan(snapshot, out_dir, workers, only=None):
    folded, spread = P1.start_from_snapshot(snapshot)
    target = [P1.to_tick(q + o) for q, o in zip(CL2.B_LEFT_LOGICAL, OFFSETS)]
    tl = [P1.to_raw(t) - o for t, o in zip(target, OFFSETS)]
    if not all(lo <= v <= hi for v, (lo, hi) in zip(tl, CL2.LIM_CAPTURE_V2)):
        raise ValueError('target tick rounding left LIM_CAPTURE_V2')
    urdfs, geos = {}, {}
    for mm in LIDAR_MM:
        u = out_dir / f'robot_lidar_{int(mm)}mm.urdf'
        geo = LV1.make_urdf(u, mm / 1000)
        _URDF_GEO[str(u)] = lidar_geometry(geo)
        urdfs[f'lidar_{int(mm)}mm'] = u
        geos[f'lidar_{int(mm)}mm'] = dict(geo, urdf_sha256=F.sha(u), **_URDF_GEO[str(u)])
    results, chosen, keep = {}, None, None
    with ProcessPoolExecutor(workers, initializer=_init, initargs=(dict(_URDF_GEO),)) as ex:
        cands = candidates(folded, target)
        for name in (only or list(cands)):
            specs = cands[name]
            res, samples = analyse(folded, specs, urdfs, ex)
            results[name] = res
            print(name, res['ok'], {k: (v['n_problems'], v['problems'][:1]) for k, v in res['lidar_cases'].items()},
                  'current', res['load']['max_expected_current_ma'], flush=True)
            if res['ok'] and chosen is None:
                chosen, keep = name, (res, samples)
    if chosen:
        res, samples = keep
        unfold_wp = [c for s in res['segments'] for c in s['commits']]
        rev = samples[::-1]
        fold_wp = [list(t) for k, (_, t, c) in enumerate(rev) if k > 0 and (c or k == len(rev) - 1)]
        ok = True
    else:
        res, unfold_wp, fold_wp, ok = None, [], [], False
    u = header('unfold', folded, target, unfold_wp, res, ok, spread)
    u.update(chosen_order=chosen, orders=results, lidar_geometry=geos)
    f = header('fold', target, folded, fold_wp, res, ok)
    f.update(chosen_order=('reverse_of_' + chosen) if chosen else None, lidar_geometry=geos,
             note='exact time reverse of the unfold samples: joint1 back first, then the folded support is re-engaged last')
    return u, f


def _init(geo):
    _URDF_GEO.update(geo)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('snapshot'); ap.add_argument('out_dir')
    ap.add_argument('--workers', type=int, default=8)
    ap.add_argument('--only', nargs='*', help='candidate names to try, in this order (default: all)')
    a = ap.parse_args()
    out = Path(a.out_dir); out.mkdir(parents=True, exist_ok=False)
    t = time.time(); u, f = plan(json.loads(Path(a.snapshot).read_text()), out, a.workers, a.only)
    for r in (u, f):
        r['elapsed_s'] = round(time.time() - t, 1); r['snapshot_sha256'] = F.sha(a.snapshot); r['snapshot_file'] = str(Path(a.snapshot))
    (out / 'move_plan_fold_B.json').write_text(json.dumps(f, indent=1))
    u['fold_plan_sha256'] = F.sha(out / 'move_plan_fold_B.json')
    (out / 'move_plan_unfold_B.json').write_text(json.dumps(u, indent=1))
    for n in ('move_plan_unfold_B.json', 'move_plan_fold_B.json'):
        print(n, hashlib.sha256((out / n).read_bytes()).hexdigest())
    print('chosen', u['chosen_order'], 'ok', u['ok'], 'waypoints', len(u['waypoints']), len(f['waypoints']), 'current', u['max_expected_current_ma'])
    return 0 if u['ok'] else 1


if __name__ == '__main__':
    sys.exit(main())
