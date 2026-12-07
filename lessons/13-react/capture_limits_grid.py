"""Interior check of LIM_CAPTURE (Lv3 L3-02 [2]a): full 4-D grid, <=2.5 deg per joint (9 points/joint = 6561 poses).
Same pair rule as capture_limits_fcl.check (non-adjacent pairs involving an arm part). File/model only.
Run: python3 capture_limits_grid.py ../../artifacts/capture_limits_v1/fcl_grid.json [--workers 12]
"""
import argparse, itertools, json, math, sys, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import capture_limits as CL
import capture_limits_fcl as F

N = 9


def grid(limits=None, n=N):
    lim = limits or CL.LIM_CAPTURE
    axes = [[lo + (hi - lo) * i / (n - 1) if i < n - 1 else hi for i in range(n)] for lo, hi in lim]
    return [list(q) for q in itertools.product(*axes)], max(math.degrees(hi - lo) / (n - 1) for lo, hi in lim)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('out'); ap.add_argument('--workers', type=int, default=12)
    a = ap.parse_args()
    if Path(a.out).exists():
        raise SystemExit('refusing to overwrite ' + a.out)
    poses, step = grid(); t = time.time()
    with ProcessPoolExecutor(a.workers) as ex:
        rows = list(ex.map(F.check, poses, chunksize=16))
    bad = [r for r in rows if r['contacts'] or r['min_distance_m'] < CL.MIN_CLEAR_M]
    worst = sorted(rows, key=lambda r: r['min_distance_m'])[:10]
    out = dict(schema='capture_limits_grid_v1', execution_allowed=False, physical_pose_certified=False,
               envelope_id=CL.ENVELOPE_ID, limits_sha256=CL.limits_sha(), points_per_joint=N, max_step_deg=step,
               n_poses=len(rows), passed=not bad, n_failed=len(bad), failed=bad[:50], worst=worst,
               min_distance_m=worst[0]['min_distance_m'], min_clear_m=CL.MIN_CLEAR_M, elapsed_s=round(time.time() - t, 1),
               urdf_sha256=F.sha(F.URDF), binary_sha256=F.sha(F.BIN), source_sha256=F.sha(__file__),
               pair_rule_sha256=F.sha(F.__file__), limits_module_sha256=F.sha(CL.__file__),
               limitations=['nominal meshes, gripper 0.01 m, no cable/tolerance model',
                            'between grid points (<=1.25 deg per joint from the nearest point) only the distance margin above 10 mm covers motion'])
    Path(a.out).write_text(json.dumps(out, indent=1))
    print(json.dumps({k: out[k] for k in ('passed', 'n_poses', 'n_failed', 'min_distance_m', 'max_step_deg', 'elapsed_s')}))
    return 0 if not bad else 1


if __name__ == '__main__':
    sys.exit(main())
