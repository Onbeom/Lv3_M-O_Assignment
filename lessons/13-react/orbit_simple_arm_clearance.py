"""Lv3 ORBIT-SIMPLE C5: 촬영 자세 B에서 팔(링크2~5·그리퍼·손목 브래킷·카메라)과 세운 대상 원기둥 사이 여유.
명목 r6 URDF 충돌 메시(camera_surface_audit.export_geometry, base_footprint 좌표) 꼭짓점 기준. 파일/모형만.
 - 원주 중(정적): 대상 축이 차체 기준 (0, ±r0)에 있을 때, 높이 ≤ h인 팔 꼭짓점의 수평 거리 − 대상 반지름.
 - 제자리 맞춤 회전 중: 대상이 차체 둘레 어느 각에나 올 수 있다고 보고(보수적), 높이 ≤ h 꼭짓점의 |ρ − r0| − 반지름.
 j1은 B ± arm_tol(.05) 세 값. 실행: python3 orbit_simple_arm_clearance.py OUT.json
"""
import json, math, sys
from pathlib import Path
import numpy as np
from camera_surface_audit import export_geometry

REPO = Path(__file__).resolve().parents[2]
URDF = REPO / 'artifacts/r6_nominal_v1/robot.urdf'
ARM = {'link2', 'link3', 'link4', 'link5', 'gripper_left_link', 'gripper_right_link', 'wrist_bracket', 'camera_link'}
B = [1.333, -0.27303, 1.10982, -0.80752]
H_OBJ, R_OBJ = 0.170, 0.030          # 가장 높은 포켓볼 h .170, 지름 52.8 mm → 반지름 .0264 올림


def arm_points(q):
    data, _ = export_geometry(str(URDF), str(REPO), q, .01)
    L = data.splitlines()
    pts, i = [], 1
    while i < len(L):
        h = L[i].split(); vals = np.array(L[i + 1].split(), float); i += 2
        if h[0] not in ARM:
            continue
        if h[2] == 'M':
            pts.append(vals.reshape(-1, 3))
        elif h[2] == 'B':
            T = vals.reshape(3, 4); ext = np.array(h[3:6], float) / 2
            c = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * ext
            pts.append(c @ T[:, :3].T + T[:, 3])
    return np.vstack(pts)


def main(out):
    res = []
    for dj in (-0.05, 0.0, 0.05):
        q = [B[0] + dj] + B[1:]
        P = arm_points(q)
        low = P[P[:, 2] <= H_OBJ]
        rho = np.hypot(low[:, 0], low[:, 1])
        for r0 in (0.30, 0.35, 0.40, 0.45, 0.50):
            static = float(np.min(np.hypot(low[:, 0], low[:, 1] - r0)) - R_OBJ)
            rotate = float(np.min(np.abs(rho - r0)) - R_OBJ)
            # 3D 거리(대상 위로 지나가는 부분 포함): 원기둥 고체까지 = hypot(수평 초과분, 윗면 위 높이)
            vert = np.maximum(P[:, 2] - H_OBJ, 0)
            st3 = np.hypot(np.maximum(np.hypot(P[:, 0], P[:, 1] - r0) - R_OBJ, 0), vert)
            ro3 = np.hypot(np.maximum(np.abs(np.hypot(P[:, 0], P[:, 1]) - r0) - R_OBJ, 0), vert)
            res.append(dict(dj1=dj, r0=r0, static_clear_m=round(static, 4), rotate_clear_m=round(rotate, 4),
                            static_3d_m=round(float(st3.min()), 4), rotate_3d_m=round(float(ro3.min()), 4),
                            rotate_3d_part=['z=%.3f rho=%.3f' % (P[int(ro3.argmin()), 2], float(np.hypot(*P[int(ro3.argmin()), :2])))]))
        res[-1]['arm_low_max_rho_m'] = round(float(rho.max()), 4)
        res[-1]['arm_min_z_m'] = round(float(P[:, 2].min()), 4)
        res[-1]['n_low_vertices'] = int(len(low))
    worst = {r0: min(x['rotate_3d_m'] for x in res if x['r0'] == r0) for r0 in (0.30, 0.35, 0.40, 0.45, 0.50)}
    doc = dict(schema='orbit_simple_arm_clearance_v1', pose_B=B, object=dict(h=H_OBJ, r=R_OBJ), rows=res,
               worst_rotate_3d_clear_by_r0=worst,
               limits=['명목 URDF 메시 꼭짓점(실물 케이블·조립 오차 없음)', '대상은 세운 원기둥으로 단순화',
                       '회전 중 값은 대상이 아무 각에나 올 수 있다는 보수 가정'])
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    Path(out).write_text(json.dumps(doc, ensure_ascii=False, indent=1))
    for x in res:
        print(x)
    print('worst rotate 3D clearance by r0:', worst)


if __name__ == '__main__':
    main(sys.argv[1])
