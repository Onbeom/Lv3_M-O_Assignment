#!/usr/bin/env python3
"""Lv3 L3-17 (3): sag geometry at +-D ticks on j2/j3 (all 8 neighbours), lidar 75/83/91 mm, judged by the L3-17 criteria.
Model only. Every pair of every sample is kept (no truncation).

Criteria (per lidar size, over all samples and all 8 displacements):
  (1) new contact 0: no pair that is >= 0 in the undisplaced plan becomes < 0.
  (2) lidar: only the 3 approved start-exception pairs may be < 10 mm, and their penetration must not grow
      (displaced >= min(base, 0)). Any other base_scan pair < 10 mm fails.
  (3) self pairs (non-lidar) that are >= 10 mm in the plan must stay >= 8.0 mm.
  (4) self pairs already < 10 mm in the plan (folded support contacts) are reported: they must not lose more than 0.5 mm.
  (5) from the first sample where j1 moves, the 3 lidar pairs are >= 10 mm with the displacement.
Also reported: for each sample with a (3)-type pair < 10 mm, whether it lies in the near-fold zone (all joints within
120 ticks of the folded start) - L3-17 (1).

    SAG_D=6 python3 capture_sag_criteria.py artifacts/capture_pose_v2/move_plan_v1 artifacts/capture_pose_v2/sag_criteria_d6
"""
import json
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import capture_move_plan_v2 as P2
import capture_limits as CL

P1 = P2.P1
D = int(os.environ.get('SAG_D', '6'))
DELTAS = [(d2, d3) for d2 in (-D, 0, D) for d3 in (-D, 0, D) if (d2, d3) != (0, 0)]
SELF_MIN_M, SUPPORT_LOSS_M, NEAR_FOLD = .008, .0005, 120


def is_lidar(pair):
    return 'base_scan' in pair.split('~')


def approved(pair):
    a, b = pair.split('~')
    return pair in P2.LIDAR_EXCEPTION_PAIRS or f'{b}~{a}' in P2.LIDAR_EXCEPTION_PAIRS


def judge(samples, base, disp, start):
    """base[k] / disp[(d2,d3)][k] = {pair: m}. Returns a dict of findings."""
    j1_first = next((k for k, (_, t, _) in enumerate(samples) if t[0] != start[0]), len(samples))
    f = dict(new_contact=[], lidar_bad=[], self_below_8mm=[], support_loss=[], lidar_after_j1_below_10=[], self_below_10mm=[])
    for dd, rows in disp.items():
        for k, (b, r) in enumerate(zip(base, rows)):
            ticks = samples[k][1]
            for pair, d in r.items():
                b0 = b.get(pair, 9.)
                row = dict(sample=k, ticks=ticks, delta=dd, pair=pair, base_m=round(b0, 5), displaced_m=round(d, 5))
                if b0 >= 0 and d < 0:
                    f['new_contact'].append(row)
                if is_lidar(pair):
                    if d < CL.MIN_CLEAR_M and (not approved(pair) or d < min(b0, 0.)):
                        f['lidar_bad'].append(row)
                    if k >= j1_first and d < CL.MIN_CLEAR_M:
                        f['lidar_after_j1_below_10'].append(row)
                    continue
                if b0 >= CL.MIN_CLEAR_M:
                    if d < CL.MIN_CLEAR_M:
                        row['near_fold'] = all(abs(a - c) <= NEAR_FOLD for a, c in zip(ticks, start))
                        f['self_below_10mm'].append(row)
                    if d < SELF_MIN_M:
                        f['self_below_8mm'].append(row)
                elif d < b0 - SUPPORT_LOSS_M:
                    f['support_loss'].append(row)
    out = {k: dict(n=len(v), worst=sorted(v, key=lambda r: r['displaced_m'])[:5]) for k, v in f.items()}
    out['self_below_10mm_samples'] = sorted({r['sample'] for r in f['self_below_10mm']})
    out['self_below_10mm_outside_near_fold'] = sorted({r['sample'] for r in f['self_below_10mm'] if not r['near_fold']})
    out['j1_first_sample'] = j1_first
    out['ok'] = not (f['new_contact'] or f['lidar_bad'] or f['self_below_8mm'] or f['lidar_after_j1_below_10'] or f['support_loss'])
    return out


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
    tick = 2 * 3.141592653589793 / 4096; t0 = time.time()
    report = dict(schema='sag_criteria_v1', d_ticks=D, deltas=DELTAS, n_samples=len(samples),
                  plan_unfold_sha256=P2.F.sha(plan_dir / 'move_plan_unfold_B.json'), lidar={})
    with ProcessPoolExecutor(workers, initializer=P2._init, initargs=(dict(P2._URDF_GEO),)) as ex:
        for mm, urdf in urdfs.items():
            base = [r for r, _ in ex.map(P2.check_pose, [(urdf, q) for q in base_q], chunksize=4)]
            disp = {}
            for d2, d3 in DELTAS:
                qs = [[q[0], q[1] + d2 * tick, q[2] + d3 * tick, q[3]] for q in base_q]
                disp[f'j2{d2:+d}_j3{d3:+d}'] = [r for r, _ in ex.map(P2.check_pose, [(urdf, q) for q in qs], chunksize=4)]
                print(mm, d2, d3, round(time.time() - t0), flush=True)
            report['lidar'][f'{mm}mm'] = j = judge(samples, base, disp, u['start_ticks'])
            print(mm, 'ok' if j['ok'] else 'FAIL', {k: v['n'] for k, v in j.items() if isinstance(v, dict)}, flush=True)
    report['all_ok'] = all(v['ok'] for v in report['lidar'].values())
    report['elapsed_s'] = round(time.time() - t0, 1)
    (out / 'report.json').write_text(json.dumps(report, indent=1))
    print('all_ok', report['all_ok'], report['elapsed_s'])
    return 0 if report['all_ok'] else 1


if __name__ == '__main__':
    sys.exit(main(*sys.argv[1:3]))
