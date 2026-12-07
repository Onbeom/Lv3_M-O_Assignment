"""OpenMANIPULATOR-X(Waffle 장착) 해석적 IK/FK — link1 좌표계(m, rad). numpy만 사용.

URDF: link1 --joint1(z, +0.012,0,+0.017)--> link2 --joint2(y, +0.0595)--> link3
      --joint3(y, 0.024,0,0.128)--> link4 --joint4(y, 0.124,0,0)--> link5 --(0.126)--> end_effector
부호: joint2/3/4 양수 = 앞/아래로 숙임. 도구 각 phi = j2+j3+j4 (수평 아래 방향이 +).
"""
import math
import os

SHOULDER = (0.012, 0.0, 0.017 + 0.0595)   # link1 기준 joint2 축 위치
UPPER = (0.024, 0.128)                     # joint2→joint3 (앞, 위)
L1 = math.hypot(*UPPER)
B0 = math.atan2(UPPER[1], UPPER[0])        # j2=0 일 때 위팔 고도각
L2 = 0.124                                 # joint3→joint4
TOOL = 0.135                               # joint4→손가락 패드 중심 (end_effector 0.126 + 약 9 mm)
PI = math.pi
M = 0.05
# 관절 한계(URDF 실제값 기준, 여유 M). 프로젝트 3 R6(손목 D435, project3_cameras:=true, 2026-12-02 튜터 확정)에서
# joint2 상한 1.12, joint3 상한 0.25, joint4 −1.30~0.35로 좁아짐 → 기본을 R6로. 옛 기본형은 ARM_IK_LIM=classic.
LIM_CLASSIC = [(-PI * 0.9 + M, PI * 0.9 - M), (-PI * 0.57 + M, PI * 0.5 - M),
               (-PI * 0.3 + M, PI * 0.44 - M), (-PI * 0.57 + M, PI * 0.65 - M)]
LIM_R6 = [(-PI * 0.9 + M, PI * 0.9 - M), (-PI * 0.57 + M, 1.12 - M),
          (-PI * 0.3 + M, 0.25 - M), (-1.30 + M, 0.35 - M)]
LIM = LIM_CLASSIC if os.environ.get('ARM_IK_LIM', 'r6').lower() == 'classic' else LIM_R6


def fk(j):
    """관절 [j1..j4] → 패드 중심 (x, y, z), 도구 각 phi."""
    j1, j2, j3, j4 = j
    a, phi = j2 + j3, j2 + j3 + j4
    r = (UPPER[0] * math.cos(j2) + UPPER[1] * math.sin(j2)
         + L2 * math.cos(a) + TOOL * math.cos(phi))
    h = (-UPPER[0] * math.sin(j2) + UPPER[1] * math.cos(j2)
         - L2 * math.sin(a) - TOOL * math.sin(phi))
    return (SHOULDER[0] + r * math.cos(j1), SHOULDER[1] + r * math.sin(j1), SHOULDER[2] + h), phi


def ik_phi(x, y, z, phi):
    """패드 중심 목표 + 도구 각 phi → 관절 [j1..j4] 또는 None(도달 불가/한계 밖)."""
    dx, dy = x - SHOULDER[0], y - SHOULDER[1]
    j1 = math.atan2(dy, dx)
    r, h = math.hypot(dx, dy), z - SHOULDER[2]
    wr, wh = r - TOOL * math.cos(phi), h + TOOL * math.sin(phi)      # 손목(joint4) 위치
    d = (wr * wr + wh * wh - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    if abs(d) > 1:
        return None
    q = -math.acos(d)                                                # 팔꿈치 위 자세
    e1 = math.atan2(wh, wr) - math.atan2(L2 * math.sin(q), L1 + L2 * math.cos(q))
    j2 = B0 - e1
    a = -(e1 + q)
    j3 = a - j2
    j4 = phi - a
    j = [j1, j2, j3, j4]
    if any(not (lo <= v <= hi) for v, (lo, hi) in zip(j, LIM)):
        return None
    return j


def ik(x, y, z, phi_pref=(1.45, 0.2, -0.05)):
    """가장 수직(위에서 아래로)에 가까운 도구 각부터 시도해 처음 풀리는 해를 반환. (joints, phi) 또는 (None, None)."""
    start, stop, step = phi_pref
    phi = start
    while phi >= stop - 1e-9:
        j = ik_phi(x, y, z, phi)
        if j is not None:
            return j, phi
        phi += step
    return None, None


if __name__ == '__main__':
    import random
    random.seed(0)
    worst, n = 0.0, 0
    for _ in range(2000):
        j = [random.uniform(*LIM[0]) * 0.5, random.uniform(-0.8, 1.2), random.uniform(-0.5, 1.2), random.uniform(-0.5, 1.5)]
        (x, y, z), phi = fk(j)
        s = ik_phi(x, y, z, phi)
        if s is None:
            continue
        (x2, y2, z2), phi2 = fk(s)
        worst = max(worst, math.dist((x, y, z), (x2, y2, z2)), abs(phi - phi2))
        n += 1
    print(f'FK→IK→FK 왕복 {n}개, 최대 오차 {worst:.2e}')
    for p in [(0.25, 0.0, -0.06), (0.30, 0.05, -0.09), (0.20, -0.08, -0.03), (0.40, 0, -0.09)]:
        j, phi = ik(*p)
        print(p, '->', None if j is None else [round(v, 3) for v in j], phi and round(phi, 2))
