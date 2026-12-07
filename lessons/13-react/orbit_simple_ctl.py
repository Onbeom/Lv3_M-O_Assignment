"""단순 원주(orbit) 제어 계산 — ROS 없음, 시험 가능한 순수 함수만.

원리: 팔(손목 D435)은 촬영 자세 그대로 고정하고, 차체만 대상 둘레를 돈다.
  대상 T는 시작 때 깊이로 한 번 재서 odom 좌표에 고정(물품은 안 움직임).
  매 주기 odom 위치로 대상까지 거리 d와 방위 phi(차체 기준, 왼쪽 +)를 계산해
  d = r0, phi = phi0(= 대상 쪽 ±90°)로 유지하도록 회전 속도만 고친다. 원을 돌려면 대상이 정옆(±90°)이어야 하고,
  그때 팔이 고정이니 대상은 화면의 같은 자리에 계속 보인다(정중앙이 아닐 수는 있음 — 촬영 자세가 정함).
  전진 속도는 일정(v0). 원주 진행각은 대상 기준 로봇 위치 각을 누적해 잰다.
왜 이렇게: 이전 구현은 팔(joint1)을 매 주기 따라 돌리고 프레임마다 수십 가지 검사를 걸어
  작은 지연·센서 빠짐에도 정지했다. 대상이 안 움직이므로 odom만으로 원을 돌 수 있고,
  카메라는 고정 자세로 대상을 계속 본다(phi를 phi0으로 유지하면 화면 위치도 유지).
"""
import math

TWO_PI = 2 * math.pi


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def target_polar(pose, target):
    """pose=(x, y, yaw) odom, target=(tx, ty) odom → (d, phi): 거리, 차체 기준 방위(rad, 왼쪽 +)."""
    x, y, yaw = pose
    dx, dy = target[0] - x, target[1] - y
    return math.hypot(dx, dy), wrap(math.atan2(dy, dx) - yaw)


def orbit_cmd(d, phi, r0, phi0, v0, k_r=1.2, k_phi=0.8, wz_max=0.20):
    """원주 유지 명령 (vx, wz). 대상이 왼쪽(phi0>0)이면 반시계, 오른쪽이면 시계로 돈다.

    - 기본 회전 = 원을 돌기 위한 v0/r0 (부호 = 대상 쪽).
    - 거리 오차: 멀면(d>r0) 대상 쪽으로 더 꺾음.
    - 방위 오차: phi가 phi0보다 크면(대상이 더 뒤쪽) 대상 쪽으로 더 꺾어 phi를 줄임.
    phi0가 90°가 아니면 순수 원주가 아니라 아주 완만한 나선이 되지만, 거리 항이 r0로 다시 당긴다.
    """
    s = 1.0 if phi0 >= 0 else -1.0
    wz = s * v0 / max(r0, 0.05) + s * k_r * (d - r0) + k_phi * (phi - phi0)
    wz = max(-wz_max, min(wz_max, wz))
    return v0, wz


def align_cmd(phi, phi0, k=0.8, wz_min=0.05, wz_max=0.15, tol=math.radians(3)):
    """제자리 회전으로 대상 방위를 phi0에 맞춤. → (wz, 끝났나)."""
    e = wrap(phi - phi0)
    if abs(e) <= tol:
        return 0.0, True
    wz = k * e
    wz = math.copysign(min(wz_max, max(wz_min, abs(wz))), wz)
    return wz, False


class LapTracker:
    """대상 기준 로봇 위치 각을 누적(부호 있게) → 진행한 원주 각(rad)."""

    def __init__(self, pose, target):
        self.prev = math.atan2(pose[1] - target[1], pose[0] - target[0])
        self.total = 0.0

    def update(self, pose, target):
        a = math.atan2(pose[1] - target[1], pose[0] - target[0])
        self.total += wrap(a - self.prev)
        self.prev = a
        return self.total


def target_from_camera(p_cam, cam_to_odom):
    """카메라 광학 좌표 점 → odom 좌표 (x, y). cam_to_odom: 4×4 (리스트 중첩 허용)."""
    x, y, z = p_cam
    m = cam_to_odom
    return (m[0][0] * x + m[0][1] * y + m[0][2] * z + m[0][3],
            m[1][0] * x + m[1][1] * y + m[1][2] * z + m[1][3])


# ---- Pi pi_exec_cont 전방 안전 규칙 재현 (twist 모드에서 Pi는 vx만 줄이고 wz는 그대로 둔다 →
#      그대로 두면 원이 말리거나(감속) 제자리 회전(정지)이 된다. 그래서 같은 비율로 wz도 줄여 곡률을 지킨다.)
PI_SELF_FILTER = 0.22   # pi_exec_cont self_filter
PI_FRONT_HALF_DEG = 20.0
PI_STOP_DIST = 0.30
PI_SLOW_DIST = 0.70


def pi_front(ranges, angle_min, angle_inc, range_min=0.0, range_max=float('inf'),
             half_deg=PI_FRONT_HALF_DEG, self_filter=PI_SELF_FILTER):
    """pi_exec_cont.sector(0°, ±20°)와 같은 값: 3번째 최소 거리(점 3개 미만이면 inf)."""
    lo = max(range_min, self_filter)
    pts = []
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r <= lo or r > range_max:
            continue
        a = angle_min + i * angle_inc
        if abs(math.degrees(wrap(a))) <= half_deg:
            pts.append(r)
    if len(pts) < 3:
        return float('inf')
    pts.sort()
    return pts[2]


def pi_speed_factor(front, stop=PI_STOP_DIST, slow=PI_SLOW_DIST):
    """Pi가 전진 속도에 곱할 비율(0 = 정지)."""
    if front < stop:
        return 0.0
    if front < slow:
        return max(0.3, (front - stop) / (slow - stop))
    return 1.0


def project(T_cam_to_odom, K, p_odom):
    """odom 점 → 컬러 영상 픽셀 (u, v), 카메라 뒤면 None."""
    import numpy as np
    T = np.asarray(T_cam_to_odom, float)
    p = np.linalg.solve(T, [p_odom[0], p_odom[1], p_odom[2], 1.0])[:3]
    if p[2] <= 1e-6:
        return None
    return (K[0] * p[0] / p[2] + K[2], K[4] * p[1] / p[2] + K[5])


def predict_after_align(T_cam_to_odom, T_base_to_odom, K, d, phi0, z):
    """팔이 고정이니 카메라는 차체에 붙어 있다. 대상이 차체 기준 (d, phi0)에 오면 화면 어디에 보이나 → (u, v)."""
    import numpy as np
    T_bc = np.linalg.solve(np.asarray(T_base_to_odom, float), np.asarray(T_cam_to_odom, float))  # cam → base
    p_base = (d * math.cos(phi0), d * math.sin(phi0), z)
    return project(T_bc, K, p_base)


def pose_mat(x, y, yaw):
    return [[math.cos(yaw), -math.sin(yaw), 0, x], [math.sin(yaw), math.cos(yaw), 0, y], [0, 0, 1, 0], [0, 0, 0, 1]]


def push_to_center(target_xy, cam_xy, radius):
    """깊이가 잰 건 앞 표면 → 카메라에서 본 수평 방향으로 반지름만큼 밀어 물품 중심축."""
    dx, dy = target_xy[0] - cam_xy[0], target_xy[1] - cam_xy[1]
    n = math.hypot(dx, dy)
    if n < 1e-6 or radius <= 0:
        return tuple(target_xy)
    return (target_xy[0] + radius * dx / n, target_xy[1] + radius * dy / n)


# 원주 띠(Lv3 C2): 대상이 옆 ±90°일 때 차체가 쓸고 가는 범위 = 대상 기준 [r−.16, hypot(.205, r+.16)] (반폭 .16, 뒤 모서리 .205)
BODY_HALF_W = 0.16
BODY_REAR = 0.205


def ring_band(r, pad=0.05):
    """대상 기준 반경 r로 돌 때 차체가 지나갈 띠 (안쪽, 바깥) + 여유 pad."""
    return r - (BODY_HALF_W + pad), math.hypot(BODY_REAR, r + BODY_HALF_W) + pad


def ring_hits(points_xy, target, r_in, r_out, near_target=0.12):
    """띠(r_in~r_out) 안 점들 → [(대상 기준 각 rad, x, y)]. 대상 자체(near_target 안)는 뺌."""
    out = []
    for x, y in points_xy:
        dx, dy = x - target[0], y - target[1]
        d = math.hypot(dx, dy)
        if d <= near_target or not (r_in <= d <= r_out):
            continue
        out.append((math.atan2(dy, dx), x, y))
    return out


def ring_ahead(hits, robot_angle, direction, arc_lo=0.0, arc_hi=math.radians(60)):
    """진행 방향(+1 반시계/-1 시계)으로 arc_lo~arc_hi 앞의 띠 점 [(앞 각 rad, x, y)]."""
    out = []
    for a, x, y in hits:
        off = wrap(a - robot_angle) * direction
        if arc_lo <= off <= arc_hi:
            out.append((off, x, y))
    return out


# 연속성(Lv3 C3): 가는 봉(지름 2 cm)은 빔 1~2개만 맞으므로 '한 장에 3점' 대신 '여러 장에 계속 나오는 점'으로 판단
def cells_of(points_xy, size=0.05):
    return {(math.floor(x / size), math.floor(y / size)) for x, y in points_xy}


def dilate(cells):
    return {(i + di, j + dj) for i, j in cells for di in (-1, 0, 1) for dj in (-1, 0, 1)}


def persistent_cells(cell_sets, k):
    """여러 스캔의 칸 집합 중 k장 이상에 (이웃 칸 허용) 나온 칸."""
    out = set()
    for c in set().union(*cell_sets) if cell_sets else set():
        n = sum(1 for cs in cell_sets if c in dilate(cs))
        if n >= k:
            out.add(c)
    return out


def repeated(prev_cells, cur_cells):
    """이번 스캔 칸 중 직전 스캔에도(이웃 칸 허용) 있던 칸 = 연속 2장."""
    return cur_cells & dilate(prev_cells)
