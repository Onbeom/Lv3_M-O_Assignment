#!/usr/bin/env python3
"""Lv3 (stage-1 stop) 3): FCL of the B unfold/fold path with j2/j3 displaced by up to +-40 ticks (gravity sag, or
the incremental compensation overshooting the other way). Lidar 75/83/91 mm. Model only.

Rule per sample: every pair that is >= 10 mm in the undisplaced plan must stay >= 10 mm when displaced
(violation otherwise). Pairs already < 10 mm in the plan (folded support / lidar start exception) are reported with
their displaced minimum, not judged here (they are the support region: see arrived_on_support in r6_capture_move).
The fold path is the exact time reverse of the same samples, so one check covers both.

    python3 capture_sag_geometry.py artifacts/capture_pose_v2/move_plan_v1 artifacts/capture_pose_v2/sag_geometry_v1
"""
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import capture_move_plan_v2 as P2
import capture_limits as CL

P1 = P2.P1
# v2: the reachable off-path displacement is bounded by the tool, not by the 40-tick bias cap: a stationary joint holds
# beyond STATIONARY_TOL=12 from its plan position, and the moving joint holds if it passes its target by > ARRIVE_TOL=12.
# Lag of the moving joint stays ON its own path (already checked). So j2/j3 +-12 (all 8 neighbours) is the real envelope.
# The partial +-40 sweep (v1, stopped) is kept in sag_geometry_v1_partial.log for reference.
import os
D = int(os.environ.get("SAG_D", "12"))
DELTAS = [(d2, d3) for d2 in (-D, 0, D) for d3 in (-D, 0, D) if (d2, d3) != (0, 0)]


def main(plan_dir, out_dir, workers=20):
    plan_dir, out = Path(plan_dir), Path(out_dir); out.mkdir(parents=True, exist_ok=False)
    u = json.loads((plan_dir / 'move_plan_unfold_B.json').read_text())
    specs = [(j - 1, t) for j, t in u['orders'][u['chosen_order']]['order']]
    samples, _ = P1.path_samples(u['start_ticks'], specs)
    base_q = [[P1.to_raw(t) - o for t, o in zip(ticks, P2.OFFSETS)] for _, ticks, _ in samples]
    urdfs = {}
    for mm in P2.LIDAR_MM:
        p = out / f'robot_lidar_{int(mm)}mm.urdf'
        geo = P2.LV1.make_urdf(p, mm / 1000); P2._URDF_GEO[str(p)] = P2.lidar_geometry(geo); urdfs[int(mm)] = p
    t0 = time.time(); report = dict(schema='sag_geometry_v2', plan_unfold_sha256=P2.F.sha(plan_dir / 'move_plan_unfold_B.json'),
                                   deltas_ticks=DELTAS, n_samples=len(samples), min_clear_m=CL.MIN_CLEAR_M, cases={})
    tick = 2 * 3.141592653589793 / 4096
    with ProcessPoolExecutor(workers, initializer=P2._init, initargs=(dict(P2._URDF_GEO),)) as ex:
        for mm, urdf in urdfs.items():
            base = [r for r, _ in ex.map(P2.check_pose, [(urdf, q) for q in base_q], chunksize=4)]
            for d2, d3 in DELTAS:
                qs = [[q[0], q[1] + d2 * tick, q[2] + d3 * tick, q[3]] for q in base_q]
                rows = [r for r, _ in ex.map(P2.check_pose, [(urdf, q) for q in qs], chunksize=4)]
                viol, worst_free, support = [], 9., {}
                for k, (b, r) in enumerate(zip(base, rows)):
                    for pair, d in r.items():
                        if b.get(pair, 9.) >= CL.MIN_CLEAR_M:
                            worst_free = min(worst_free, d)
                            if d < CL.MIN_CLEAR_M:
                                viol.append(dict(sample=k, ticks=samples[k][1], pair=pair, base_m=b[pair], displaced_m=d,
                                                 lidar_start_exception_pair=pair in P2.LIDAR_EXCEPTION_PAIRS or
                                                 '~'.join(pair.split('~')[::-1]) in P2.LIDAR_EXCEPTION_PAIRS))
                        else:
                            support[pair] = min(support.get(pair, 9.), d)
                report['cases'][f'lidar_{mm}mm_j2{d2:+d}_j3{d3:+d}'] = dict(
                    ok=not viol, n_violations=len(viol), violations=viol[:10], min_free_pair_m=worst_free, support_pairs_min_m=support)
                print(mm, d2, d3, 'ok' if not viol else f'VIOL {len(viol)} {viol[0]}', round(worst_free * 1000, 1), flush=True)
    report['all_ok'] = all(c['ok'] for c in report['cases'].values())
    report['elapsed_s'] = round(time.time() - t0, 1)
    report['b_envelope_note'] = ('B +-12 ticks (1.05 deg) on j2/j3 is inside LIM_CAPTURE_V2 (+-5 deg = +-57 ticks); the B envelope FCL '
                                 '(C2, lidar_measured_v2) already covers j2~4 +-5 deg with >= 13.69 mm')
    (out / 'report.json').write_text(json.dumps(report, indent=1))
    print('all_ok', report['all_ok'], report['elapsed_s'], 's')
    return 0 if report['all_ok'] else 1


if __name__ == '__main__':
    sys.exit(main(*sys.argv[1:3]))
