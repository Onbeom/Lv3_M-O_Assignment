#!/usr/bin/env python3
"""Lv3 (load under-estimate, 2026-12-04) stage 1 of 2: a LOAD PROBE plan for r6_capture_move --kind probe.

From the boot-2 read-only snapshot (arm on its support, all currents 0): lift ONLY j3 by <= 20 ticks with a model
feed-forward bias (factor x model current / K, toward the lift), dwell 3 s, return to the start on a support leg
(bias 0, arrived_on_support allowed). Writes move_plan_probe_j3.json + geometry report.

Geometry (model): gripper at the measured tick (2636 -> -0.0135 m, clamped to the URDF lower limit -0.010) and at the
old 0.010 m, lidar 75/83/91 mm, j3 over [lift end - 6, start + 6] every 2 ticks, j2 692 +-6. Rule: no NEW contact
(any pair in contact must already be in contact at the start pose), lidar contacts only among the 3 approved pairs.

    python3 capture_probe_plan.py artifacts/pi_snapshot_20261204_boot2/20261204T062801Z-current-snapshot.json artifacts/capture_pose_v2/probe_plan_v1
"""
import json
import math
import statistics
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import capture_move_plan as P1
import capture_move_plan_v2 as P2
import capture_pose_v2_geometry as G
import capture_limits_fcl as F
from camera_surface_audit import export_geometry

FACTOR = 1.33            # Lv3: >= measured 654 mA / model 491 mA at 3517 (upper bound unknown -> this probe measures it)
K = 16.                  # mA per tick (P-servo), from the stage-1 stop
LIFT, DWELL_S, BIAS_MARGIN, BIAS_CAP_MAX = 20, 3., 8, 60
J = 2                    # joint3
GRIP_LOWER = -.010
_GRIP = {'v': .01}


def grip_m(tick):
    return -.015 * (tick - 2048) * 2 * math.pi / 4096


def _verts(q):
    tree, meshes, _, _ = G._cache()
    pos = dict(zip(('joint1', 'joint2', 'joint3', 'joint4'), q))
    pos.update(gripper_left_joint=_GRIP['v'], gripper_right_joint=_GRIP['v'], wheel_left_joint=0., wheel_right_joint=0.)
    out = {}
    for n, parts in meshes.items():
        t = tree.transform(n, pos, root='base_footprint')
        out[n] = __import__('numpy').vstack([v @ (t @ o)[:3, :3].T + (t @ o)[:3, 3] for o, v in parts])
    return out


def check(args):
    urdf, q, grip = args
    _GRIP['v'] = grip
    data, _ = export_geometry(str(urdf), str(F.REPO), q, grip)
    n, rest = data.split('\n', 1)
    data = f'{int(n) + 1}\n{rest}{P1.FLOOR}'
    with tempfile.TemporaryDirectory(prefix='p3-probe-') as t:
        p = Path(t) / 'g.txt'; p.write_text(data)
        r = subprocess.run([str(F.BIN), str(p)], text=True, capture_output=True, timeout=60, check=True)
    rel = {}
    for x in json.loads(r.stdout)['pairs']:
        a, b = x['a'][0], x['b'][0]
        if F.relevant(a, b) or ('floor' in (a, b) and (a in F.ARM or b in F.ARM)):
            k = '~'.join(sorted((a, b))); rel[k] = min(rel.get(k, 9.), x['min_distance_m'])
    return rel, P2.penetration(urdf, q)


def _init(geo):
    P2._URDF_GEO.update(geo)
    G.arm_vertices = _verts


def main(snapshot, out_dir, workers=22):
    snap = json.loads(Path(snapshot).read_text())
    rows = snap['samples']
    start = [int(statistics.median(r['present_ticks'][j] for r in rows)) for j in range(4)]
    grip_tick = int(statistics.median(r['gripper_tick'] for r in rows))
    if any(any(c != 0 for c in r['current_units']) for r in rows):
        raise SystemExit('snapshot currents not all 0: not resting on the support')
    out = Path(out_dir); out.mkdir(parents=True, exist_ok=False)
    up = list(start); up[J] -= LIFT                          # unfold lift of j3 = decreasing ticks (3536 -> 3365 in plan v2)
    q = lambda t: [P1.to_raw(x) - o for x, o in zip(t, P2.OFFSETS)]
    _, cur_up = P1.gravity(q(up)); _, cur_s = P1.gravity(q(start))
    model_j3 = cur_up['joint3']
    ff = int(round(FACTOR * model_j3 / K))
    cap = min(ff + BIAS_MARGIN, BIAS_CAP_MAX)
    exp_row = lambda c: [100.] + [round(FACTOR * c[k], 1) for k in ('joint2', 'joint3', 'joint4')]
    plan = dict(schema='r6_capture_move_plan_v2', kind='probe', ok=True, execution_allowed=False, chosen_order='probe_j3_lift20',
                offsets=list(P2.OFFSETS), frame_profile='r6-logical-v2', start_ticks=start, target_ticks=start,
                gripper_tick_at_snapshot=grip_tick, waypoints=[up, list(start)],
                ff_bias_ticks=[[0, 0, -ff, 0], [0, 0, 0, 0]], support_leg=[False, True], dwell_s=[DWELL_S, 0.],
                bias_cap_ticks=cap, expected_current_ma=[exp_row(cur_s), exp_row(cur_up), exp_row(cur_s)],
                excess_current_margin_ma=250., start_tolerance_ticks=12, fold_plan_sha256=None,
                calibration=dict(factor=FACTOR, k_ma_per_tick=K, model_j3_ma_at_lift=round(model_j3), ff_bias_ticks=ff,
                                 bias_cap=f'min({ff}+{BIAS_MARGIN}, {BIAS_CAP_MAX}) = {cap}',
                                 basis='654 mA measured at 3517 without motion vs model 491 mA -> factor >= 1.33'),
                snapshot_file=str(snapshot), snapshot_sha256=P2.F.sha(snapshot), source_sha256=P2.F.sha(__file__))
    plan['max_expected_current_ma'] = max(max(r) for r in plan['expected_current_ma'])
    # geometry
    urdfs = {}
    for mm in P2.LIDAR_MM:
        u = out / f'robot_lidar_{int(mm)}mm.urdf'
        geo = P2.LV1.make_urdf(u, mm / 1000); P2._URDF_GEO[str(u)] = P2.lidar_geometry(geo); urdfs[int(mm)] = u
    grips = sorted({max(grip_m(grip_tick), GRIP_LOWER), .01})
    j3s = list(range(up[J] - 18, start[J] + 7, 2))   # past the lift end: 6 (hold rule) + 12 (detection latency at 125 ticks/s)
    if start[J] not in j3s:
        j3s.append(start[J])
    jobs, meta = [], []
    for mm, u in urdfs.items():
        for g in grips:
            for d2 in (-6, 0, 6):
                for t3 in j3s:
                    t = list(start); t[1] += d2; t[J] = t3
                    jobs.append((u, q(t), g)); meta.append((mm, g, d2, t3))
    t0 = time.time()
    with ProcessPoolExecutor(workers, initializer=_init, initargs=(dict(P2._URDF_GEO),)) as ex:
        res = list(ex.map(check, jobs, chunksize=2))
    geo_rep = {}
    for (mm, g, d2, t3), (rel, pen) in zip(meta, res):
        key = f'lidar_{mm}mm_grip{g:+.4f}'
        geo_rep.setdefault(key, dict(rows={}))['rows'][f'{d2:+d}_{t3}'] = rel
    ok = True
    for key, v in geo_rep.items():
        c0 = {k for k, d in v['rows'][f'+0_{start[J]}'].items() if d < 0}
        new, lid_bad, near = [], [], {}
        for pose, rel in v['rows'].items():
            for k, d in rel.items():
                if d < 0 and k not in c0:
                    new.append((pose, k))
                if d < 0 and 'base_scan' in k.split('~') and k not in P2.LIDAR_EXCEPTION_PAIRS:
                    lid_bad.append((pose, k))
                if 0 <= d < .01:
                    near[k] = min(near.get(k, 9.), d)
        v.update(start_contacts=sorted(c0), new_contacts=new[:20], n_new_contacts=len(new), lidar_not_approved=lid_bad[:20],
                 start_lidar_contacts_ok=all(k in P2.LIDAR_EXCEPTION_PAIRS for k in c0 if 'base_scan' in k.split('~')),
                 pairs_below_10mm_min_m={k: round(d, 5) for k, d in sorted(near.items())})
        v['ok'] = not new and not lid_bad and v['start_lidar_contacts_ok']
        ok &= v['ok']
        del v['rows']
    plan['geometry'] = dict(grip_m_tested=grips, grip_tick=grip_tick, grip_m_measured=round(grip_m(grip_tick), 5),
                            note='measured gripper is beyond the URDF lower limit; clamped to -0.010 (and 0.010 tested)',
                            j3_ticks=j3s, j2_delta=[-6, 0, 6], cases=geo_rep, all_ok=ok, elapsed_s=round(time.time() - t0, 1))
    plan['ok'] = bool(ok)
    (out / 'move_plan_probe_j3.json').write_text(json.dumps(plan, indent=1))
    print(json.dumps(dict(start=start, up=up, ff_bias=ff, cap=cap, model_j3=round(model_j3), expected=plan['expected_current_ma'],
                          geometry_ok=ok, cases={k: (v['ok'], v['start_contacts'], v['n_new_contacts']) for k, v in geo_rep.items()}), indent=1))
    print('sha256', P2.F.sha(out / 'move_plan_probe_j3.json'))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main(*sys.argv[1:3]))
