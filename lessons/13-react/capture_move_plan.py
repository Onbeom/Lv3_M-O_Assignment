"""PC-side plan: folded start pose (measured snapshot) -> capture pose (LIM_CAPTURE center), one joint at a time.

File/model only (no ROS, serial or device). Output JSON is the ONLY input r6_capture_move.py executes; the Pi
re-checks its start against fresh present ticks and refuses on mismatch (re-plan needed).
FCL rule (nominal R6 URDF + floor plane at z=0, every <=1 deg sample along the actual single-joint path):
  see evaluate(): start-engaged pairs may only separate; all other pairs >= MIN_CLEAR_M (10 mm) always;
  no contact appears or reappears; final pose contact-free with >= 10 mm and inside LIM_CAPTURE.
Orders tried (first passing wins): q3 partly to 60/70/50 deg (off the support) -> q2 -> q3 rest -> q4 -> q1;
q3 fully first; q2 first. A candidate passes only with the FCL rule AND expected static current <= 540 mA.
Also writes the FOLD plan (capture -> folded, exact reverse order, same FCL rule applied backwards in time) and a
static gravity torque / expected current estimate per sample; expected current > 540 mA or a failed fold plan
makes the unfold plan not ok (never leave the support without a verified way back).
Run: python3 capture_move_plan.py <snapshot.json> <out_unfold.json> <out_fold.json> [--workers 6]
"""
import argparse, hashlib, json, math, statistics, subprocess, sys, tempfile, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import capture_limits as CL
import capture_limits_fcl as F
from camera_surface_audit import export_geometry

OFFSETS = (.7563, .0245, .6243, .0276)   # saved front + offsets; preserved, never re-zeroed here
TICK = 2048 / math.pi
COMMIT_STEP_DEG = 5.
FLOOR = 'floor 0 B 4 4 0.1\n1 0 0 0 0 1 0 0 0 0 1 -0.05\n'


def to_tick(raw):
    return int(round(raw * TICK + 2048))


def to_raw(tick):
    return (tick - 2048) / TICK


def start_from_snapshot(d):
    rows = d['read']['samples'] if 'read' in d else d['samples']
    key = 'joint_ticks' if 'joint_ticks' in rows[0] else 'present_ticks'   # r6_pose_operator snapshot / opencr_current_snapshot
    ticks = [int(statistics.median(r[key][j] for r in rows)) for j in range(4)]
    spread = max(max(r[key][j] for r in rows) - min(r[key][j] for r in rows) for j in range(4))
    return ticks, spread


def check_pose(q, grip=.01):
    data, _ = export_geometry(str(F.URDF), str(F.REPO), q, grip)
    n, rest = data.split('\n', 1)
    data = f'{int(n) + 1}\n{rest}{FLOOR}'
    with tempfile.TemporaryDirectory(prefix='p3-plan-') as t:
        p = Path(t) / 'g.txt'; p.write_text(data)
        r = subprocess.run([str(F.BIN), str(p)], text=True, capture_output=True, timeout=60, check=True)
    rel = {}
    for x in json.loads(r.stdout)['pairs']:
        a, b = x['a'][0], x['b'][0]
        if F.relevant(a, b) or ('floor' in (a, b) and (a in F.ARM or b in F.ARM)):
            k = '~'.join(sorted((a, b))); rel[k] = min(rel.get(k, 9.), x['min_distance_m'])
    return rel


def path_samples(start_ticks, specs):
    """specs: [(joint_index, target_tick), ...]; single-joint segments, samples <= 1 deg, commits <= COMMIT_STEP_DEG."""
    cur = list(start_ticks); samples = [(0, list(cur), False)]; segs = []
    for j, b in specs:
        a = cur[j]
        if a == b:
            continue
        n = max(1, math.ceil(abs(b - a) / (TICK * math.radians(1.))))
        every = max(1, round(COMMIT_STEP_DEG)); commits = []
        for s in range(1, n + 1):
            cur[j] = b if s == n else int(round(a + (b - a) * s / n))
            is_commit = s == n or s % every == 0
            samples.append((len(segs) + 1, list(cur), is_commit))
            if is_commit:
                commits.append(list(cur))
        segs.append(dict(joint=j + 1, from_tick=a, to_tick=b, n_samples=n, commits=commits))
    return samples, segs


def candidate_specs(capture):
    """Unfold orders, most preferred first. 'split' = unfold q3 only partly (off the support), lift q2, finish q3."""
    q3 = lambda deg: to_tick(math.radians(deg) + OFFSETS[2])
    rest = [(1, capture[1]), (2, capture[2]), (3, capture[3]), (0, capture[0])]
    out = {f'q3_split{d}': [(2, q3(d))] + rest for d in (60, 70, 50)}
    out['q3_first'] = [(2, capture[2]), (1, capture[1]), (3, capture[3]), (0, capture[0])]
    out['q2_first'] = [(1, capture[1]), (2, capture[2]), (3, capture[3]), (0, capture[0])]
    return out


def evaluate(samples, rels):
    """Start-engaged pairs (contact or < MIN_CLEAR_M at the measured start) may only separate (distance
    non-decreasing, 1 mm tolerance) until they reach MIN_CLEAR_M, then must stay >= MIN_CLEAR_M.
    Every other pair must stay >= MIN_CLEAR_M at every sample. Contacts never appear/reappear.
    The final pose must be contact-free with >= MIN_CLEAR_M everywhere."""
    d0 = rels[0]
    c0 = {k for k, d in d0.items() if d <= 0}
    engaged = {k for k, d in d0.items() if d < CL.MIN_CLEAR_M}
    released = set(); prev_c = set(c0); prev_d = dict(d0); problems = []
    for (seg, ticks, _), rel in zip(samples[1:], rels[1:]):
        contacts = {k for k, d in rel.items() if d <= 0}
        if not contacts <= prev_c:
            problems.append(dict(ticks=ticks, segment=seg, new_contacts=sorted(contacts - prev_c)))
        closing, near = [], []
        for k, d in rel.items():
            if k in engaged and k not in released:
                if d >= CL.MIN_CLEAR_M:
                    released.add(k)
                elif d < prev_d.get(k, d) - .001:
                    closing.append(k)
            elif d < CL.MIN_CLEAR_M:
                near.append(k)
        if closing:
            problems.append(dict(ticks=ticks, segment=seg, engaged_pair_closing=sorted(closing)))
        if near:
            problems.append(dict(ticks=ticks, segment=seg, below_clearance=sorted(near)))
        prev_c, prev_d = contacts, rel
    last = rels[-1]
    if any(d < CL.MIN_CLEAR_M for d in last.values()):
        problems.append(dict(ticks=samples[-1][1], final_pose_not_clear=sorted(k for k, d in last.items() if d < CL.MIN_CLEAR_M)))
    return c0, problems


# --- static gravity load (Lv3 L3-02 [3]c) -----------------------------------------------------------
G = 9.81
KT_NM_PER_A = 1.5      # conservative: XM430-W350 datasheet stall 4.1 N.m / 2.3 A = 1.78 at 12 V; battery is lower
I0_MA = 100.           # no-load/holding offset
MASS_FACTOR = 1.2      # screws, cable, D435 USB cable not in URDF
CURRENT_PLAN_LIMIT_MA = 540.   # 60 % of the 900 mA runtime hold limit
DOWNSTREAM = {'joint2': 'link3', 'joint3': 'link4', 'joint4': 'link5'}
CHAIN = ['link3', 'link4', 'link5', 'wrist_bracket', 'camera_link', 'gripper_left_link', 'gripper_right_link']
_TREE = None


def _inertials():
    import xml.etree.ElementTree as ET
    out = {}
    for l in ET.parse(str(F.URDF)).getroot().findall('link'):
        i = l.find('inertial')
        if i is not None and l.attrib['name'] in CHAIN:
            o = i.find('origin'); xyz = [float(v) for v in (o.attrib.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]
            out[l.attrib['name']] = (float(i.find('mass').attrib['value']), xyz)
    return out


def gravity(q, grip=.01):
    """Static joint torques [N.m] for joint2..4 (joint1 axis vertical -> 0) and estimated current [mA]."""
    import numpy as np
    global _TREE
    from camera_surface_audit import Tree
    if _TREE is None:
        _TREE = (Tree(str(F.URDF)), _inertials())
    tree, inert = _TREE
    pos = dict(zip(('joint1', 'joint2', 'joint3', 'joint4'), q)); pos.update(gripper_left_joint=grip, gripper_right_joint=grip, wheel_left_joint=0., wheel_right_joint=0.)
    T = {n: tree.transform(n, pos, root='base_footprint') for n in CHAIN}
    com = {n: T[n][:3, :3] @ np.array(inert[n][1]) + T[n][:3, 3] for n in CHAIN}
    out = {}
    for j, child in DOWNSTREAM.items():
        pj = T[child][:3, 3]; axis = T[child][:3, :3] @ np.array([0., 1., 0.])
        below = CHAIN[CHAIN.index(child):]
        tau = sum(np.dot(np.cross(com[n] - pj, [0., 0., -G * inert[n][0] * MASS_FACTOR]), axis) for n in below)
        out[j] = float(tau)
    cur = {j: I0_MA + abs(t) / KT_NM_PER_A * 1000 for j, t in out.items()}
    return out, cur


def load_summary(samples):
    rows = []
    for k, (seg, ticks, commit) in enumerate(samples):
        q = [to_raw(t) - o for t, o in zip(ticks, OFFSETS)]
        tau, cur = gravity(q)
        rows.append(dict(sample=k, segment=seg, commit=commit, ticks=ticks, torque_nm={j: round(v, 3) for j, v in tau.items()},
                         current_ma={j: round(v) for j, v in cur.items()}))
    peak = max(rows, key=lambda r: max(r['current_ma'].values()))
    return dict(model=dict(kt_nm_per_a=KT_NM_PER_A, i0_ma=I0_MA, mass_factor=MASS_FACTOR, plan_limit_ma=CURRENT_PLAN_LIMIT_MA,
                           note='static gravity only; support contact at the folded start ignored (full load assumed)'),
                max_expected_current_ma=max(peak['current_ma'].values()), peak=peak,
                per_commit=[r for r in rows if r['commit']])


def analyse(start_ticks, specs, ex):
    samples, segs = path_samples(start_ticks, specs)
    qs = [[to_raw(t) - o for t, o in zip(ticks, OFFSETS)] for _, ticks, _ in samples]
    rels = list(ex.map(check_pose, qs, chunksize=4))
    c0, problems = evaluate(samples, rels)
    load = load_summary(samples)
    if load['max_expected_current_ma'] > CURRENT_PLAN_LIMIT_MA:
        problems.append(dict(expected_current_over_limit=load['max_expected_current_ma'], at=load['peak']['ticks']))
    res = dict(order=[[j + 1, t] for j, t in specs], ok=not problems, n_samples=len(samples), engaged_contacts=sorted(c0),
               problems=problems[:40], n_problems=len(problems), clear_end_min_clearance_m=min(rels[-1].values()),
               min_floor_distance_m=min(d for r in rels for k, d in r.items() if 'floor' in k),
               engaged_near=sorted(k for k, d in rels[0].items() if 0 < d < CL.MIN_CLEAR_M),
               load=load, segments=segs)
    return res, samples, rels


def fold_from(samples, rels):
    """Exact time reverse of the unfold samples: same poses, so the same FCL/current facts hold read backwards
    (support-engaged pairs only approach at the very end). Commits = unfold commit poses reversed + folded pose."""
    rev = samples[::-1]
    commits = [list(t) for k, (_, t, c) in enumerate(rev) if k > 0 and (c or k == len(rev) - 1)]
    c0, problems = evaluate(rev[::-1], rels)   # identical to the unfold evaluation by construction (asserted)
    return commits, problems


EXCESS_MARGIN_MA = 250.   # Lv3 L3-03 C1: runtime hold if |measured| > |expected| + this, per joint


def expected_row(ticks):
    """[joint1..4] static expected current (mA) at a pose; joint1 axis vertical -> holding offset only."""
    _, cur = gravity([to_raw(t) - o for t, o in zip(ticks, OFFSETS)])
    return [round(I0_MA, 1)] + [round(cur[j], 1) for j in ('joint2', 'joint3', 'joint4')]


def header(kind, start, target, waypoints, res, ok, spread=None):
    return dict(schema='r6_capture_move_plan_v2', kind=kind, execution_allowed=False, physical_path_certified=False,
                ok=ok, order=res['order'] if res else None, offsets=list(OFFSETS), frame_profile='r6-logical-v2',
                start_ticks=start, start_logical=[to_raw(t) - o for t, o in zip(start, OFFSETS)],
                target_ticks=target, target_logical=[to_raw(t) - o for t, o in zip(target, OFFSETS)],
                start_sample_spread_ticks=spread, envelope_id=CL.ENVELOPE_ID, envelope_sha256=CL.limits_sha(),
                min_clear_m=CL.MIN_CLEAR_M, commit_step_deg=COMMIT_STEP_DEG, start_tolerance_ticks=23,
                max_expected_current_ma=res['load']['max_expected_current_ma'] if res else None,
                current_plan_limit_ma=CURRENT_PLAN_LIMIT_MA, waypoints=waypoints if ok else [],
                expected_current_ma=[expected_row(t) for t in [start] + list(waypoints)] if ok else [],
                excess_current_margin_ma=EXCESS_MARGIN_MA,
                urdf_sha256=F.sha(F.URDF), binary_sha256=F.sha(F.BIN), source_sha256=F.sha(__file__),
                limitations=['nominal meshes, floor plane z=0; no cable/support model; static gravity estimate only',
                             'servo follows a straight single-joint line only if one joint changes per commit (enforced)',
                             'start pose re-measured on the Pi right before execution (+/-23 ticks)'])


def plan(snapshot, workers=6):
    folded, spread = start_from_snapshot(snapshot)
    capture = [to_tick(q + o) for q, o in zip(CL.READ3_LOGICAL, OFFSETS)]
    if not CL.capture_inside([to_raw(t) - o for t, o in zip(capture, OFFSETS)]):
        raise ValueError('target tick rounding left LIM_CAPTURE')
    cands = candidate_specs(capture); results = {}; chosen = None; keep = None
    with ProcessPoolExecutor(workers) as ex:
        for name, specs in cands.items():
            res, samples, rels = analyse(folded, specs, ex)
            results[name] = res
            if res['ok'] and chosen is None:
                chosen, keep = name, (res, samples, rels)
    if chosen:
        res, samples, rels = keep
        unfold_wp = [c for s in res['segments'] for c in s['commits']]
        fold_wp, fold_problems = fold_from(samples, rels)
        if fold_problems != [p for p in res['problems'] if 'expected_current_over_limit' not in p]:
            raise AssertionError('fold evaluation must equal unfold evaluation')
        ok = not fold_problems
    else:
        res, unfold_wp, fold_wp, ok = None, [], [], False
    u = header('unfold', folded, capture, unfold_wp, res, ok, spread); u.update(chosen_order=chosen, orders=results)
    f = header('fold', capture, folded, fold_wp, res, ok)
    f.update(chosen_order=('reverse_of_' + chosen) if chosen else None,
             note='exact time reverse of the unfold samples; final approach re-engages the folded support contacts')
    return u, f


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('snapshot'); ap.add_argument('out_unfold'); ap.add_argument('out_fold')
    ap.add_argument('--workers', type=int, default=6)
    a = ap.parse_args()
    for o in (a.out_unfold, a.out_fold):
        if Path(o).exists():
            raise SystemExit('refusing to overwrite ' + o)
    t = time.time(); u, f = plan(json.loads(Path(a.snapshot).read_text()), a.workers)
    for r, o in ((u, a.out_unfold), (f, a.out_fold)):
        r['elapsed_s'] = round(time.time() - t, 1); r['snapshot_sha256'] = F.sha(a.snapshot)
    Path(a.out_fold).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out_fold).write_text(json.dumps(f, indent=1))
    u['fold_plan_sha256'] = F.sha(a.out_fold)
    Path(a.out_unfold).write_text(json.dumps(u, indent=1))
    for r, o in ((u, a.out_unfold), (f, a.out_fold)):
        print(json.dumps(dict(kind=r['kind'], ok=r['ok'], chosen=r['chosen_order'], waypoints=len(r['waypoints']), max_current_ma=r['max_expected_current_ma'])))
        print(r['kind'], 'sha256', hashlib.sha256(Path(o).read_bytes()).hexdigest())
    for k, v in u['orders'].items():
        print(k, v['ok'], v['n_problems'], round(v['load']['max_expected_current_ma']), v['problems'][:2])
    return 0 if u['ok'] and f['ok'] else 1


if __name__ == '__main__':
    sys.exit(main())
