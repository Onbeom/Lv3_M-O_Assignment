"""Lv3 condition C-A3: stall-compensation bias sweep at every run end (model only, PC only).

r6_capture_move.py (v13m / v13o, --operator-watch) may leave a joint's goal up to OPERATOR_COMP_MAX = 56 ticks past the
end of a run (run = consecutive waypoints that move only one joint in one direction); after a load release the joint
can physically travel there. For every run end of
  - the fold plan (artifacts/pi_capture_release_v13o/move_plan_fold_B.json, executed as r6_capture_move.runs() does), and
  - the unfold-from-present path (path_from_present, extracted byte-for-byte from the v13o tool and checked equal to
    v13m) for the read6 folded start, the 12-04 stopped pose and the 12-04 boot snapshot,
only the run's joint is swept over end + s, s in [-56, +56] step 4 (other joints at their plan values), and every pose
is checked with the SAME FCL model / pair set as capture_move_plan_v2.check_pose (nominal R6 meshes, floor z=0,
relevant non-adjacent arm pairs + arm~floor, lidar box variants 75/83/91 mm from capture_lidar_measured.make_urdf).

Pair classes per run end (nothing is dropped; every class is written to result.json):
  - normal: must be >= 10 mm at every sweep point (the C-A3 pass rule).
  - start-contact exception (engaged = < 10 mm at the folded anchor of the path: path start for unfold, path end for
    fold) and still pending (never >= 10 mm between the anchor and this run end along the <= 1 deg nominal path):
      lidar pairs in capture_move_plan_v2.LIDAR_EXCEPTION_PAIRS (Lv3 L3-15) -> 'lidar_exception';
      lidar pairs outside it -> NOT excepted (counted as normal);
      non-lidar support pairs (v1 support rule) -> 'support_exception'.
    Exception pairs are judged only at OFF-PATH sweep points (past the run end, or before the run start when the run is
    shorter than the sweep): they may not get worse than at the run end (support: distance -1 mm tol; lidar: distance
    -0.1 mm tol and vertex penetration +0.1 mm tol). On-path points are the already traversed nominal path.
The nominal <= 1 deg path of every evaluated path is also run through capture_move_plan_v2.evaluate() (informational:
the from-present path was never FCL-checked per the 12-04 user decision).
Proposed comp_max for a failing run end: largest multiple of 4 that passes (symmetric |s| <= L, and forward-only
0 <= s*dir <= L).
Run: python3 comp_sweep_ca3.py <new out_dir> [--workers N]
"""
import argparse, ast, hashlib, json, math, sys, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import capture_limits as CL
import capture_lidar_measured as LV1
import capture_move_plan as P1
import capture_move_plan_v2 as P2

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
REL_O = REPO / 'artifacts/pi_capture_release_v13o'
REL_M = REPO / 'artifacts/pi_capture_release_v13m'
FOLD = REL_O / 'move_plan_fold_B.json'
UNFOLD = REL_O / 'move_plan_unfold_B.json'
READ6_PLAN = REPO / 'artifacts/capture_pose_v2/move_plan_v1/move_plan_unfold_B.json'   # start_ticks = read6 median
EXPECT_SHA = {FOLD: '8b762293b6f9091001eb89845990b4178f2230b5ee78babc1163546b2f19b49e',
              UNFOLD: '313c2737f840d548a5c07bd174310d4dfc226895d2132493cd411da7f7a92fb8'}
EXTRA_STARTS = {'stopped_20261204': [2573, 715, 3499, 2484],   # real stopped pose 12-04 (caller)
                'boot_20261204': [2497, 692, 3545, 2464]}       # real boot snapshot 12-04 (caller; = fold plan target)
COMP_MAX = 56
SWEEP = list(range(-COMP_MAX, COMP_MAX + 1, 4))
MIN_CLEAR = CL.MIN_CLEAR_M
TOL_SUPPORT, TOL_LIDAR = .001, P2.MONO_TOL


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def extract_tool(path):
    """path_from_present + its constants, taken from the tool source (no serial imports)."""
    src = Path(path).read_text(); tree = ast.parse(src); keep = []
    for n in tree.body:
        if isinstance(n, ast.FunctionDef) and n.name == 'path_from_present':
            keep.append(ast.get_source_segment(src, n))
        elif isinstance(n, ast.Assign) and any(getattr(t, 'id', '') in ('FP_STEP', 'FP_PRE_Q3_DEG', 'OPERATOR_COMP_MAX') for t in n.targets):
            keep.append(ast.get_source_segment(src, n))
    ns = {'math': math}; code = '\n'.join(keep); exec(code, ns)
    return ns, code


def runs(start, wps):
    """Same as r6_capture_move.runs(): (joint, first index, last index, dir)."""
    out = []; prev = list(start)
    for i, w in enumerate(wps):
        moved = [k for k in range(4) if w[k] != prev[k]]
        assert len(moved) == 1, 'single-joint waypoints expected'
        j = moved[0]; d = 1 if w[j] > prev[j] else -1
        if out and out[-1][0] == j and out[-1][3] == d:
            out[-1][2] = i
        else:
            out.append([j, i, i, d])
        prev = list(w)
    return [tuple(r) for r in out]


def logical(t):
    return [P1.to_raw(a) - o for a, o in zip(t, P2.OFFSETS)]


def work(args):
    urdf, ticks = args
    rel, pen = P2.check_pose((urdf, logical(ticks)))
    return rel, pen


def eval_all(ex, urdfs, poses):
    """{lidar: [ (rel, pen) per pose ]}, deterministic order."""
    return {name: list(ex.map(work, [(u, p) for p in poses], chunksize=2)) for name, u in urdfs.items()}


def path_case(name, start, wps, anchor_at_start, fold_plan, ex, urdfs):
    rr = runs(start, wps)
    specs = [(j, wps[b][j]) for j, a, b, d in rr]
    samples, segs = P1.path_samples(start, specs)
    # sample index of each run end (= last sample of segment r+1)
    end_idx = [max(i for i, s in enumerate(samples) if s[0] == r + 1) for r in range(len(rr))]
    for r, (j, a, b, d) in enumerate(rr):
        assert samples[end_idx[r]][1] == list(wps[b]), (name, r)
    fine = eval_all(ex, urdfs, [s[1] for s in samples])
    # nominal path check with the existing rule (anchor = folded pose first)
    nominal = {}
    for lid, rows in fine.items():
        sm, rw = (samples, rows) if anchor_at_start else (samples[::-1], rows[::-1])
        fj1 = next((i for i, (_, t, _) in enumerate(sm) if i and t[0] != sm[0][1][0]), len(sm))
        c0, eng, problems = P2.evaluate(sm, rw, fj1)
        nominal[lid] = dict(ok=not problems, n_problems=len(problems), first_problems=problems[:3],
                            anchor_contacts=c0, anchor_engaged=eng)
    # sweep poses
    sweep_poses, keys = [], []
    for r, (j, a, b, d) in enumerate(rr):
        for s in SWEEP:
            if s == 0:
                continue
            t = list(wps[b]); t[j] += s; sweep_poses.append(t); keys.append((r, s))
    sw = eval_all(ex, urdfs, sweep_poses)
    folded = start if anchor_at_start else wps[-1]
    out_runs = []
    for r, (j, a, b, d) in enumerate(rr):
        end = list(wps[b]); run_start_tick = (start if a == 0 else wps[a - 1])[j]
        run_len = abs(end[j] - run_start_tick)
        support_zone = bool(fold_plan) and all(abs(x - y) <= 120 for x, y in zip(end, folded))
        row = dict(run=r + 1, joint=j + 1, dir=d, run_start_tick=run_start_tick, run_end_ticks=end, run_len_ticks=run_len,
                   waypoint_index=[a, b], fold_support_zone_comp_disabled=support_zone, lidar={})
        for lid in urdfs:
            rows = fine[lid]; ie = end_idx[r]
            anchor_i = 0 if anchor_at_start else len(samples) - 1
            d_anchor, _ = rows[anchor_i]
            engaged = {k for k, v in d_anchor.items() if v < MIN_CLEAR}
            span = range(0, ie + 1) if anchor_at_start else range(ie, len(samples))
            pending = {k for k in engaged if all(rows[i][0].get(k, 9.) < MIN_CLEAR for i in span)}
            lid_exc = {k for k in pending if P2.lidar_pair(k) and k in P2.LIDAR_EXCEPTION_PAIRS}
            lid_not_appr = sorted(k for k in pending if P2.lidar_pair(k) and k not in P2.LIDAR_EXCEPTION_PAIRS)
            sup_exc = {k for k in pending if not P2.lidar_pair(k)}
            exc = lid_exc | sup_exc
            d_end, p_end = rows[ie]
            pts = [(0, d_end, p_end)] + [(s, sw[lid][keys.index((r, s))][0], sw[lid][keys.index((r, s))][1]) for s in SWEEP if s]
            pts.sort(key=lambda x: x[0])
            per_s = []
            for s, rel, pen in pts:
                offpath = s * d > 0 or (s * d < 0 and abs(s) > run_len)
                normal = {k: v for k, v in rel.items() if k not in exc}
                wk = min(normal, key=lambda k: (normal[k], k))
                bad_exc = []
                if offpath:
                    for k in sorted(exc):
                        tol = TOL_LIDAR if k in lid_exc else TOL_SUPPORT
                        de, dn = d_end.get(k, 9.), rel.get(k, 9.)
                        if (de > 0 or dn > 0) and dn < min(de, MIN_CLEAR) - tol:
                            bad_exc.append(k)
                        elif k in lid_exc and pen.get(k, 0.) > p_end.get(k, 0.) + TOL_LIDAR:
                            bad_exc.append(k)
                per_s.append(dict(s=s, side='fwd' if s * d > 0 else ('back' if s else 'end'), off_path=offpath,
                                  min_normal_mm=round(normal[wk] * 1000, 2), worst_normal_pair=wk,
                                  normal_below_10mm=sorted(k for k, v in normal.items() if v < MIN_CLEAR),
                                  exception_worse=bad_exc,
                                  exception_mm={k: round(rel.get(k, 9.) * 1000, 2) for k in sorted(exc)},
                                  lidar_pen_mm={k: round(pen.get(k, 0.) * 1000, 2) for k in sorted(lid_exc)},
                                  ok=normal[wk] >= MIN_CLEAR and not bad_exc))
            def lim(pred):
                L = 0
                for m in range(4, COMP_MAX + 1, 4):
                    if all(x['ok'] for x in per_s if pred(x['s'], m)):
                        L = m
                    else:
                        break
                return L if all(x['ok'] for x in per_s if x['s'] == 0) else None
            sym = lim(lambda s, m: abs(s) <= m)
            fwd = lim(lambda s, m: 0 <= s * d <= m)
            allok = all(x['ok'] for x in per_s)
            worst = min(per_s, key=lambda x: (x['min_normal_mm'], x['s']))
            fails = [x for x in per_s if not x['ok']]
            row['lidar'][lid] = dict(
                pass_=allok, min_normal_mm=worst['min_normal_mm'], worst_pair=worst['worst_normal_pair'], worst_s=worst['s'],
                end_min_normal_mm=next(x['min_normal_mm'] for x in per_s if x['s'] == 0),
                failing_s=[x['s'] for x in fails], failing_only_on_path=bool(fails) and all(not x['off_path'] for x in fails),
                proposed_comp_max_sym=None if allok else sym, proposed_comp_max_fwd=None if allok else fwd,
                excluded_pairs=dict(lidar_exception=sorted(lid_exc), support_exception=sorted(sup_exc),
                                    lidar_engaged_not_approved_counted_as_normal=lid_not_appr),
                exception_worse_at=[(x['s'], x['exception_worse']) for x in per_s if x['exception_worse']],
                sweep=per_s)
        row['pass_all_lidar'] = all(v['pass_'] for v in row['lidar'].values())
        out_runs.append(row)
    return dict(name=name, start_ticks=list(start), anchor='start' if anchor_at_start else 'end', n_waypoints=len(wps),
                n_fine_samples=len(samples), nominal_path_check=nominal, runs=out_runs)


def _init(geo):
    P2._URDF_GEO.update(geo)


def table(res):
    L = ['# C-A3 comp sweep (model only) — run ends ±56 tick, FCL 10 mm', '',
         f"generated by `lessons/13-react/comp_sweep_ca3.py`, sweep {SWEEP[0]}..{SWEEP[-1]} step 4 (29 pts), "
         "min = normal pairs (start-contact exception pairs excluded, listed in result.json). "
         "fwd = past the run end in the run direction. comp_max proposals only for failing rows (sym / fwd-only).", '',
         '| path | run | joint | dir | run-end ticks | len | 75 mm min (pair @s) | 83 mm | 91 mm | pass | comp_max sym/fwd (75/83/91) | excluded (75 mm) |',
         '|---|---|---|---|---|---|---|---|---|---|---|---|']
    for p in res['paths']:
        for r in p['runs']:
            cells = []
            for lid in ('lidar_75mm', 'lidar_83mm', 'lidar_91mm'):
                v = r['lidar'][lid]
                cells.append(f"{v['min_normal_mm']:.1f} ({v['worst_pair']} @{v['worst_s']:+d})" + ('' if v['pass_'] else ' FAIL'))
            cm = ' / '.join('-' if r['lidar'][l]['pass_'] else f"{r['lidar'][l]['proposed_comp_max_sym']}/{r['lidar'][l]['proposed_comp_max_fwd']}"
                            for l in ('lidar_75mm', 'lidar_83mm', 'lidar_91mm'))
            ex = r['lidar']['lidar_75mm']['excluded_pairs']
            exs = ', '.join(ex['lidar_exception'] + ex['support_exception']) or '-'
            if ex['lidar_engaged_not_approved_counted_as_normal']:
                exs += ' | NOT approved: ' + ', '.join(ex['lidar_engaged_not_approved_counted_as_normal'])
            if r['fold_support_zone_comp_disabled']:
                exs += ' [fold support zone: tool clears bias]'
            L.append(f"| {p['name']} | {r['run']} | j{r['joint']} | {'+' if r['dir'] > 0 else '-'} | {r['run_end_ticks']} | {r['run_len_ticks']} | "
                     + ' | '.join(cells) + f" | {'PASS' if r['pass_all_lidar'] else 'FAIL'} | {cm} | {exs} |")
    L += ['', '## nominal path (existing evaluate() rule, informational)', '']
    for p in res['paths']:
        L.append(f"- {p['name']}: " + ', '.join(f"{k} {'ok' if v['ok'] else 'NOT ok (' + str(v['n_problems']) + ')'}"
                                               for k, v in p['nominal_path_check'].items()))
    return '\n'.join(L) + '\n'


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('out_dir'); ap.add_argument('--workers', type=int, default=16)
    a = ap.parse_args()
    out = Path(a.out_dir); out.mkdir(parents=True, exist_ok=False)
    for p, h in EXPECT_SHA.items():
        if sha(p) != h:
            raise SystemExit(f'sha mismatch {p}')
    ns_o, code_o = extract_tool(REL_O / 'r6_capture_move.py')
    ns_m, code_m = extract_tool(REL_M / 'r6_capture_move.py')
    if code_o != code_m:
        raise SystemExit('path_from_present / FP constants / OPERATOR_COMP_MAX differ between v13o and v13m')
    assert ns_o['OPERATOR_COMP_MAX'] == COMP_MAX
    fold = json.loads(FOLD.read_text()); unfold = json.loads(UNFOLD.read_text())
    off = unfold['offsets']; assert tuple(off) == tuple(P2.OFFSETS) == tuple(fold['offsets'])
    target = unfold['target_ticks']; assert target == fold['start_ticks']
    starts = {'read6_v1': json.loads(READ6_PLAN.read_text())['start_ticks']}; starts.update(EXTRA_STARTS)
    urdfs, geos = {}, {}
    for mm in P2.LIDAR_MM:
        u = out / f'robot_lidar_{int(mm)}mm.urdf'
        geo = LV1.make_urdf(u, mm / 1000)
        P2._URDF_GEO[str(u)] = P2.lidar_geometry(geo)
        urdfs[f'lidar_{int(mm)}mm'] = u
        ref = REPO / f'artifacts/capture_pose_v2/move_plan_v1/robot_lidar_{int(mm)}mm.urdf'
        geos[f'lidar_{int(mm)}mm'] = dict(geo, urdf_sha256=sha(u), same_as_move_plan_v1=sha(u) == sha(ref), **P2._URDF_GEO[str(u)])
    t0 = time.time(); paths = []
    with ProcessPoolExecutor(a.workers, initializer=_init, initargs=(dict(P2._URDF_GEO),)) as ex:
        paths.append(path_case('fold_B_v13o', fold['start_ticks'], fold['waypoints'], False, True, ex, urdfs))
        print('fold done', round(time.time() - t0), flush=True)
        for n, s in starts.items():
            wps = ns_o['path_from_present'](s, target, off)
            paths.append(path_case(f'unfold_from_present:{n}', s, wps, True, False, ex, urdfs))
            print(n, 'done', round(time.time() - t0), flush=True)
    res = dict(schema='comp_sweep_ca3_v1', model_only=True, execution_allowed=False,
               sweep_ticks=SWEEP, comp_max_tool=COMP_MAX, min_clear_m=MIN_CLEAR,
               tolerances=dict(support_m=TOL_SUPPORT, lidar_m=TOL_LIDAR, lidar_penetration_m=TOL_LIDAR),
               lidar_exception_pairs=sorted(P2.LIDAR_EXCEPTION_PAIRS),
               inputs={str(p.relative_to(REPO)): sha(p) for p in (FOLD, UNFOLD, READ6_PLAN, REL_O / 'r6_capture_move.py', REL_M / 'r6_capture_move.py')},
               source_sha256=sha(__file__), plan_checker_sha256=sha(HERE / 'capture_move_plan_v2.py'),
               path_from_present_source=code_o, starts=starts, target_ticks=target, lidar_geometry=geos,
               conversion='logical = (tick - 2048) * pi / 2048 - offsets (capture_move_plan.to_raw / r6_capture_move.tick_to_raw)',
               any_fail=any(not r['pass_all_lidar'] for p in paths for r in p['runs']), paths=paths)
    (out / 'result.json').write_text(json.dumps(res, indent=1))
    (out / 'TABLE.md').write_text(table(res))
    print('any_fail', res['any_fail'], 'elapsed', round(time.time() - t0, 1))
    print(sha(out / 'result.json'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
