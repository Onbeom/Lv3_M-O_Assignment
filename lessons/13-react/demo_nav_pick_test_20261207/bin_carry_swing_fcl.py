#!/usr/bin/env python3
"""Lv3 DEMO-FRONT-SMOOTH-01 B1 (C) 계산(PC 모형만): 든 자세(link1 x .30, 잡는 높이+.08)에서 j1 0→±40° 스윙 FCL.
검사기는 capture_move_plan_v2.check_pose(라이다 75/83/91 mm). 팔 링크끼리·차체·라이다·바닥 쌍 최소 거리 ≥10 mm를 봄.
물품 원기둥은 URDF에 없으므로 차체 모서리·라이다와의 거리를 따로 평면 계산.
사용: python3 bin_carry_swing_fcl.py <새 out_dir>
"""
import json, math, sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import capture_move_plan_v2 as P2          # noqa: E402
import capture_lidar_measured as LV1       # noqa: E402
import capture_limits_fcl as F             # noqa: E402
sys.path.insert(0, str(HERE.parent.parent.parent / 'artifacts' / 'pi_capture_release_v13o'))
import arm_ik                              # noqa: E402

ITEMS = {'coke250': (.133, .02625), 'pokeball_soda220': (.170, .0264), 'chocoemong190': (.118, .0311)}
L1Z, L1X, SCAN_X = .101, -.092, -.024
FOOT_CORNER = (.077, .155)


def main():
    out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=False)
    urdfs = {}
    for mm in P2.LIDAR_MM:
        u = out / f'robot_lidar_{int(mm)}mm.urdf'
        P2._URDF_GEO[str(u)] = P2.lidar_geometry(LV1.make_urdf(u, mm / 1000))
        urdfs[int(mm)] = u
    res = dict(source_sha256=F.sha(__file__), arm_ik_sha256=F.sha(arm_ik.__file__), items={})
    with ProcessPoolExecutor(8, initializer=P2._init, initargs=(dict(P2._URDF_GEO),)) as ex:
        for name, (top, r) in ITEMS.items():
            gz = -L1Z + top - .012
            jg, phi = arm_ik.ik(.30, 0.0, gz)
            jl = arm_ik.ik_phi(.30, 0.0, gz + .08, phi) if jg else None
            if jl is None and jg:
                jl, _ = arm_ik.ik(.30, 0.0, gz + .08)
            if jl is None:
                res['items'][name] = dict(ok=False, why='IK 없음'); continue
            item = {}
            for sgn in (1, -1):
                angs = [sgn * math.radians(d) for d in range(0, 41, 3)] + [sgn * math.radians(40)]
                qs = [[a] + list(jl[1:4]) for a in angs]
                worst = {}
                for mm, u in urdfs.items():
                    rows = list(ex.map(P2.check_pose, [(u, q) for q in qs]))
                    mins = [min(rw[0].values()) for rw in rows]
                    k = min(range(len(rows)), key=lambda i: mins[i])
                    worst[mm] = dict(min_m=round(mins[k], 4), at_deg=round(math.degrees(angs[k]), 1), pair=min(rows[k][0], key=rows[k][0].get),
                                     lidar_penetration=[rw[1] for rw in rows][k])
                # 물품 원(반지름 r) 평면 여유: 차체 앞 모서리, 라이다 중심(반지름 .04)
                corner = min(math.hypot(L1X + .30 * math.cos(a) - FOOT_CORNER[0], .30 * math.sin(a) - sgn * FOOT_CORNER[1]) - r for a in angs)
                lid = min(math.hypot(L1X + .30 * math.cos(a) - SCAN_X, .30 * math.sin(a)) - r - .04 for a in angs)
                a40 = angs[-1]; px, py = L1X + .30 * math.cos(a40), .30 * math.sin(a40)
                bearing = math.degrees(math.atan2(py, px - SCAN_X)); d = math.hypot(px - SCAN_X, py)
                half = math.degrees(math.asin((r + .02) / d))
                item['left' if sgn > 0 else 'right'] = dict(fcl=worst, ok=all(w['min_m'] >= .010 for w in worst.values()),
                                                            item_corner_clear_m=round(corner, 4), item_lidar_clear_m=round(lid, 4),
                                                            at40=dict(bearing_deg=round(bearing, 1), dist_m=round(d, 3), mask_half_deg=round(half, 1),
                                                                      edge_deg=round(abs(bearing) - half, 1)))
            res['items'][name] = dict(grasp_phi=round(phi, 3), carry_q=[round(x, 4) for x in jl], **item)
            print(name, json.dumps(item, ensure_ascii=False), flush=True)
    (out / 'result.json').write_text(json.dumps(res, indent=1, ensure_ascii=False))
    print('result', out / 'result.json', F.sha(out / 'result.json'))


if __name__ == '__main__':
    main()
