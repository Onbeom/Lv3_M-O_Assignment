#!/usr/bin/env python3
"""시연용 물품 찾기·집기(Pi에서 실행, 집기용 launch가 떠 있을 때). 바퀴는 /robot_task twist만.
팔은 정면 자세(front = 촬영 B 모양에서 j1만 0, 카메라가 앞 바닥을 봄) 또는 촬영 자세 B(왼쪽)에서 시작.
제자리에서 STEP씩 돌며 멈춘 상태로 10장 자동 찾기(--item/--orientation이면 물품 높이로 거름) → 찾으면 정지·종료 0.
한 바퀴 돌아도 없으면 앞이 비었을 때 FWD m 전진 후 다시 한 바퀴(최대 ROUNDS번). 못 찾으면 종료 3.
제자리 회전은 차체 바닥 사각형(+팔 끝)이 그 각도만큼 돌 때 라이다 점과 3 cm 넘게 떨어질 때만(아니면 종료 5).
--turn DEG / --move M 은 그 동작 하나만 하고 끝. 팔이 움직이거나 센서가 끊기면 정지·종료 4. Ctrl+C=정지.
"""
import argparse, json, math, os, signal, sys, time
from collections import deque
RT = os.path.expanduser('~/p3_capture_runtime_v13l')
sys.path.insert(0, RT)
import numpy as np  # noqa: E402
import orbit_auto_roi as OAR  # noqa: E402
from orbit_auto_roi import combine, find_roi  # noqa: E402
# [초안] 수거함 찾기: 같은 깊이 덩어리 찾기에 기준만 바꿈(흰 수거함 옆벽 높이 약 .16~.195 m, 앞면 폭 약 .245 + 벽)
BIN_LIM = dict(H_MAX=0.30, TOP_MIN=0.13, TOP_MAX=0.26, WIDTH_MIN=0.15, WIDTH_MAX=0.45, R_MIN=0.35, R_MAX=1.40)
ITEM_TOP = {   # 물품 꼭대기 높이(m) — TRACK_ITEMS_MEASURED / AGENTS 치수
    'coke250': dict(standing=0.133, lying=0.0525),
    'pokeball_soda220_label': dict(standing=0.170, lying=0.0528),
    'pokeball_soda220_nolabel': dict(standing=0.170, lying=0.0528),
    'chocoemong190_choco': dict(standing=0.118, lying=0.045),
    'chocoemong190_matcha': dict(standing=0.118, lying=0.045),
}
ITEM_GRIP_W = {   # 위에서 잡는 높이(꼭대기 −.012)의 물품 폭(m): 콜라 지름, 포켓볼 뚜껑, 초코에몽 얇은 면
    'coke250': 0.0525, 'pokeball_soda220_label': 0.023, 'pokeball_soda220_nolabel': 0.023,
    'chocoemong190_choco': 0.037, 'chocoemong190_matcha': 0.037,
}
GRIP_OPEN, GRIP_CLOSED = 0.019, -0.010                 # 관절값
GAP_OPEN, GAP_CLOSED = 0.0725, 0.017                   # 그 때 손끝 간격(m, 사용자 12-07 실측)
FOOT = (-0.205, 0.077, -0.155, 0.155)   # waffle 차체 바닥 사각형(base_footprint x 최소·최대, y 최소·최대)
BIN_HALF_DEPTH = 0.098   # 튜터값 깊이 .196의 절반: 보이는 점 중앙 ≈ 수거함 중심으로 보고 앞 끝 = 중심 - 이만큼(카메라 쪽)
from orbit_simple_ctl import pi_front  # noqa: E402
from orbit_simple_v2 import img_array, stamp_s, tf_to_mat, yaw_of  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--step-deg', type=float, default=30.0)
    ap.add_argument('--wz', type=float, default=0.20)
    ap.add_argument('--fwd', type=float, default=0.30)
    ap.add_argument('--vx', type=float, default=0.06)
    ap.add_argument('--rounds', type=int, default=3)
    ap.add_argument('--clear', type=float, default=0.40, help='제자리 회전 전 라이다 최소 거리(m)')
    ap.add_argument('--front-clear', type=float, default=0.75, help='전진 전 앞 거리(m)')
    ap.add_argument('--approach', action='store_true', help='찾은 뒤 물품 앞까지 다가가 물품이 왼쪽(팔 쪽)에 오게 멈춤')
    ap.add_argument('--stop-d', type=float, default=0.42, help='다가간 뒤 차체 중심~물품 거리(m)')
    ap.add_argument('--pick', action='store_true', help='찾기 → 정면 접근(link1 앞 --grasp-x) → 팔 B→앞 → IK 집기 → 들기 → 내려놓기 → B 복귀')
    ap.add_argument('--grasp-x', type=float, default=0.30, help='집기 때 물품이 link1 앞 이 거리(m)')
    ap.add_argument('--bin', action='store_true', help='[초안] 수거함 먼저 찾기 → 물품 집기 → 수거함 앞 입구로 넣기 → 후진 → B 복귀')
    ap.add_argument('--bin-front-x', type=float, default=0.22, help='[초안] 넣을 때 수거함 앞 끝이 link1 앞 이 거리(m)')
    ap.add_argument('--keep', action='store_true', help='들어 올린 뒤 내려놓지 않고 든 채 끝냄(팔 앞에 뻗은 상태)')
    ap.add_argument('--item', default=None, help='물품 key(높이로 후보 거름)')
    ap.add_argument('--orientation', default='standing', choices=['standing', 'lying'])
    ap.add_argument('--top-tol', type=float, default=0.035, help='물품 꼭대기 높이 허용 오차(m)')
    ap.add_argument('--turn', type=float, default=None, help='제자리 회전만 하고 끝(도, +왼쪽/−오른쪽)')
    ap.add_argument('--move', type=float, default=None, help='직진만 하고 끝(m, −는 후진)')
    ap.add_argument('--sweep-margin', type=float, default=0.05, help='제자리 회전 때 차체·팔 끝과 라이다 점 최소 여유(m)')
    a = ap.parse_args()

    import rclpy
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from std_msgs.msg import String
    from sensor_msgs.msg import Image, CameraInfo, JointState, LaserScan
    from nav_msgs.msg import Odometry
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from builtin_interfaces.msg import Duration as DurMsg
    import tf2_ros
    from rclpy.signals import SignalHandlerOptions
    signal.signal(signal.SIGINT, signal.default_int_handler)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('demo_search_spin')
    buf = tf2_ros.Buffer(cache_time=Duration(seconds=10))
    tf2_ros.TransformListener(buf, node)
    pub = node.create_publisher(String, '/robot_task', 10)
    arm_pub = node.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
    grip_pub = node.create_publisher(JointTrajectory, '/gripper_controller/joint_trajectory', 10)
    S = dict(color=deque(maxlen=8), depth=deque(maxlen=8), info=None, odom=None, js=None, scan=None, t={})

    def put(k):
        def f(m):
            if k in ('color', 'depth'):
                S[k].append(m)
            else:
                S[k] = m
            if k == 'js':
                S.setdefault('js_t', deque(maxlen=40)).append(time.monotonic())
            S['t'][k] = time.monotonic()
        return f
    node.create_subscription(Image, '/camera/color/image_raw', put('color'), qos_profile_sensor_data)
    node.create_subscription(Image, '/camera/aligned_depth_to_color/image_raw', put('depth'), qos_profile_sensor_data)
    node.create_subscription(CameraInfo, '/camera/color/camera_info', put('info'), qos_profile_sensor_data)
    node.create_subscription(Odometry, '/odom', put('odom'), qos_profile_sensor_data)
    node.create_subscription(JointState, '/joint_states', put('js'), qos_profile_sensor_data)
    node.create_subscription(LaserScan, '/scan', put('scan'), qos_profile_sensor_data)

    def spin(sec):
        end = time.monotonic() + sec
        while True:
            rclpy.spin_once(node, timeout_sec=min(0.02, max(0.0, end - time.monotonic())))
            if time.monotonic() >= end:
                break

    def send(vx, wz):
        d = {'action': 'twist', 'vx': round(vx, 4), 'wz': round(wz, 4), 'source': 'demo_search'} if (vx or wz) \
            else {'action': 'stop', 'value': 0, 'source': 'demo_search'}
        pub.publish(String(data=json.dumps(d)))

    def stop():
        for _ in range(3):
            send(0, 0); spin(0.05)

    def pose():
        o = S['odom'].pose.pose
        return o.position.x, o.position.y, yaw_of(o.orientation)

    def arm():
        m = dict(zip(S['js'].name, S['js'].position))
        return [m.get(f'joint{i}', 0.0) for i in range(1, 5)]

    ARM_FREE = [False]   # 팔을 일부러 움직인 뒤에는 'B에서 안 움직였나' 검사를 끔

    class Abort(Exception):
        pass

    def check():
        now = time.monotonic()
        for k, lim in (('odom', .5), ('js', 1.0), ('scan', .6)):
            if now - S['t'].get(k, 0) > lim:
                raise Abort(f'{k} 끊김')
        if not ARM_FREE[0] and max(abs(x - y) for x, y in zip(arm(), arm0)) > 0.05:
            raise Abort('팔 관절이 시작보다 0.05 rad 넘게 바뀜')

    def scan_min():
        s = S['scan']
        r = np.asarray(s.ranges, float)
        ok = np.isfinite(r) & (r > max(s.range_min, 0.22)) & (r <= s.range_max)
        return float(r[ok].min()) if ok.any() else float('inf')

    def front():
        s = S['scan']
        return pi_front(s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max)

    def look(kind='item'):
        """정지 상태 10장 자동 찾기 → (roi, 설명) 또는 (None, 이유). kind='bin'이면 수거함 기준."""
        if kind == 'bin':
            saved = {k: getattr(OAR, k) for k in BIN_LIM}
            for k, v in BIN_LIM.items():
                setattr(OAR, k, v)
            try:
                return look_once()
            finally:
                for k, v in saved.items():
                    setattr(OAR, k, v)
        exp = ITEM_TOP.get(a.item, {}).get(a.orientation) if a.item else None
        if exp is None:
            return look_once()
        saved = {k: getattr(OAR, k) for k in ('TOP_MIN', 'TOP_MAX')}
        OAR.TOP_MIN, OAR.TOP_MAX = max(0.02, exp - a.top_tol), exp + a.top_tol
        try:
            roi, why, res = look_once()
            if roi is not None:   # 조각 합치기(merge) 뒤 꼭대기가 다시 커질 수 있어 한 번 더 확인
                tops = [f['candidates'][0]['top'] for f in res if f.get('ok') and f.get('candidates')]
                top = float(np.median(tops)) if tops else None
                if top is None or abs(top - exp) > a.top_tol:
                    return None, f'덩어리 꼭대기 {top} m ≠ {a.item} {a.orientation} {exp} m', res
            return roi, why, res
        finally:
            for k, v in saved.items():
                setattr(OAR, k, v)

    def look_once():
        res, last = [], None
        t0 = time.monotonic()
        while len(res) < 10 and time.monotonic() - t0 < 8:
            spin(0.1); check()
            if not S['color'] or not S['depth']:
                continue
            c = S['color'][-1]
            d = min(S['depth'], key=lambda x: abs(stamp_s(x) - stamp_s(c)))
            if abs(stamp_s(d) - stamp_s(c)) > 0.05 or stamp_s(d) == last:
                continue
            last = stamp_s(d)
            try:
                T = tf_to_mat(buf.lookup_transform('odom', c.header.frame_id, Time(), timeout=Duration(seconds=0.3)))
            except Exception:
                continue
            f = find_roi(img_array(d), S['info'].k, T, pose()[:2])
            f['cam_xy'] = (T[0][3], T[1][3])
            res.append(f)
        if len(res) < 10:
            return None, f'영상 {len(res)}장뿐', res
        roi, why = combine(res)
        return roi, why, res

    def scan_xy():
        s = S['scan']
        r = np.asarray(s.ranges, float)
        ang = s.angle_min + np.arange(len(r)) * s.angle_increment
        ok = np.isfinite(r) & (r > s.range_min) & (r <= s.range_max)
        T = tf_to_mat(buf.lookup_transform('base_footprint', s.header.frame_id, Time(), timeout=Duration(seconds=0.3)))
        x, y = r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])
        return T[0][0] * x + T[0][1] * y + T[0][3], T[1][0] * x + T[1][1] * y + T[1][3]

    ARM_PTS = (('end_effector_link', .04), ('link5', .04), ('camera_link', .06), ('link4', .04), ('link3', .04))

    def arm_xy():
        """팔 점 (x, y, 반지름). TF 프레임 하나라도 없으면 Abort(fail-closed, Lv3 T1)."""
        out = []
        for f, rad in ARM_PTS:
            try:
                p = tf_pt('base_footprint', f, (0.0, 0.0, 0.0))
            except Exception as e:
                raise Abort(f'TF {f} 없음 → 회전 검사 불가, 회전 안 함 ({e.__class__.__name__})')
            out.append((p[0], p[1], rad))
        return out

    def sweep_gap(deg):
        """차체 바닥 사각형과 팔 끝(반지름 4 cm)이 0→deg 회전하는 동안 라이다 점까지 최소 거리 (m, 그때 각도°).
        처음부터 사각형 안에 있는 점은 차체·팔 자신이 잡힌 것으로 보고 뺌."""
        X, Y = scan_xy()
        own = (X > FOOT[0] - .01) & (X < FOOT[1] + .01) & (Y > FOOT[2] - .01) & (Y < FOOT[3] + .01)
        X, Y = X[~own], Y[~own]
        arms = arm_xy()
        if not len(X):
            return float('inf'), 0.0
        best = (float('inf'), 0.0)
        for t in np.radians(np.append(np.arange(0.0, abs(deg), 3.0), abs(deg))) * (1 if deg >= 0 else -1):
            c, s_ = math.cos(-t), math.sin(-t)
            x, y = c * X - s_ * Y, s_ * X + c * Y
            dx = np.maximum(np.maximum(FOOT[0] - x, x - FOOT[1]), 0.0)
            dy = np.maximum(np.maximum(FOOT[2] - y, y - FOOT[3]), 0.0)
            d = np.hypot(dx, dy)
            for ax, ay, rad in arms:
                d = np.minimum(d, np.hypot(x - ax, y - ay) - rad)
            m = float(d.min())
            if m < best[0]:
                best = (m, math.degrees(t))
        return best

    def rotate(deg):
        print(f'제자리 {deg:+.0f}° 회전 — 라이다는 바닥 위 .132 m 아래 물체(누운 물품·세운 초코에몽)를 못 봅니다. 주변을 눈으로 확인하세요(이상하면 Ctrl+C).', flush=True)
        gap, at = sweep_gap(deg)
        if gap < a.sweep_margin:
            raise Abort(f'{deg:.0f}° 돌면 {at:.0f}° 지점에서 차체·팔과 라이다 점이 {gap:.2f} m → 제자리 회전 안 함(여유 {a.sweep_margin} m)')
        y0 = pose()[2]
        goal = math.radians(deg)
        t0 = time.monotonic()
        while True:
            spin(0.05); check()
            done = math.remainder(pose()[2] - y0, 2 * math.pi)
            if abs(goal - done) < 0.04 or time.monotonic() - t0 > abs(deg) / math.degrees(a.wz) * 2.5 + 2:
                break
            g2, at2 = sweep_gap(math.degrees(goal - done))
            if g2 < a.sweep_margin - 0.01:
                stop(); raise Abort(f'회전 중 남은 회전에서 라이다 점과 {g2:.2f} m → 정지')
            send(0, math.copysign(a.wz, goal - done))
        stop(); spin(0.6)

    def forward(dist):
        f = front()
        if f < a.front_clear:
            return False
        x0, y0, _ = pose()
        t0 = time.monotonic()
        while True:
            spin(0.05); check()
            x, y, _ = pose()
            if math.hypot(x - x0, y - y0) >= dist or front() < a.front_clear - 0.15 or time.monotonic() - t0 > dist / a.vx * 2 + 2:
                break
            send(a.vx, 0)
        stop(); spin(0.6)
        return True

    def target_of(res):
        xy = [f['candidates'][0]['xy'] for f in res if f.get('ok') and f.get('candidates')]
        return (float(np.median([p[0] for p in xy])), float(np.median([p[1] for p in xy]))) if xy else None


    # ---------------- 집기 ----------------
    import arm_ik
    if os.environ.get('ARM_IK_LIM', 'r6').lower() != 'r6' or arm_ik.LIM is not arm_ik.LIM_R6:
        print('ARM_IK_LIM이 r6가 아님 → 중단(launch 한계를 넓혔으므로 R6는 IK만 지킴, Lv3 T2)'); return 2
    poses = json.load(open(os.path.expanduser('~/arm_poses.json')))
    OFF = [float(poses['_j1_front'])] + [float(v) for v in poses['_offsets']]
    B_REF = [1.333, -0.27303, 1.10982, -0.80752]
    FRONT_REF = [0.0, -0.27303, 1.10982, -0.80752]

    def home_of(q):
        for name, ref in (('front', FRONT_REF), ('B', B_REF)):
            if max(abs(x - y) for x, y in zip(q, ref)) <= 0.15:
                return name
        return None

    def leave_home(q0):
        """시작 자세 → 집기 쪽. 정면이면 바로 IK 자세로 가도 손이 목표보다 낮아지지 않음(PC 계산), B면 예전 두 단계."""
        if home_of(q0) == 'B':
            arm_to([q0[0], q0[1], 0.0, 0.0], 3.0, 'B에서 팔뚝 펴기', tol=0.2)
            arm_to([0.0, q0[1], 0.0, 0.0], 3.0, '정면으로 돌리기', tol=0.2)

    def go_home(q0, label='시작 자세 복귀'):
        if home_of(q0) == 'B':
            arm_to([0.0, q0[1], 0.0, 0.0], 2.5, '정면 위로', tol=0.2)
            arm_to([q0[0], q0[1], 0.0, 0.0], 3.0, '왼쪽으로', tol=0.2)
        arm_to(q0, 2.5, label, tol=0.15)
    ARM_J = ['joint1', 'joint2', 'joint3', 'joint4']

    EFFORT_OK = [False]
    RUNLOG = []

    def effort_ma():
        m = S['js']
        if m is None or len(m.effort) != len(m.name):
            return None
        e = dict(zip(m.name, m.effort))
        v = [e.get(j) for j in ARM_J]
        if any(x is None or not math.isfinite(x) for x in v):
            return None
        EFFORT_OK[0] = True
        return v

    def logical_now():
        m = dict(zip(S['js'].name, S['js'].position))
        return [m[j] - o for j, o in zip(ARM_J, OFF)], m.get('gripper_left_joint')

    def dmsg(t):
        return DurMsg(sec=int(t), nanosec=int((t - int(t)) * 1e9))

    def js_period():
        ts = list(S.get('js_t', []))
        if len(ts) < 5:
            return None
        d = sorted(b - a for a, b in zip(ts, ts[1:]))
        return round(d[len(d) // 2], 3)

    def arm_to(q, dur, label, tol=0.15):
        raw = [v + o for v, o in zip(q, OFF)]
        if any(abs(v) > math.pi - 0.05 for v in raw):
            raise Abort(f'{label}: 모터 범위 밖 {raw}')
        cur0, _ = logical_now(); effort_ma()
        need = 3.0 * max(abs(x - y) for x, y in zip(q, cur0))      # Lv3 6: Δq/dur × .15 s ≤ .05 rad
        if need > dur:
            dur = need
        dur = max(dur, 3.0) if not EFFORT_OK[0] else dur          # effort 못 받으면 dur ≥ 3 s
        print(f'  팔 {label}: 논리 {[round(v, 3) for v in q]} ({dur:.1f}s, joint_states 주기 {js_period()} s)', flush=True)
        ARM_FREE[0] = True
        arm_pub.publish(JointTrajectory(joint_names=ARM_J, points=[JointTrajectoryPoint(
            positions=raw, velocities=[0.0] * 4, time_from_start=dmsg(dur))]))
        t0 = time.monotonic(); peak = 0.0
        while time.monotonic() - t0 < dur + 0.8:
            spin(0.05)
            if time.monotonic() - S['t'].get('js', 0) > 1.0:
                raise Abort('joint_states 끊김')
            ma = effort_ma()
            if ma is not None:
                peak = max(peak, max(abs(x) for x in ma))
                if peak > 900:
                    hold(); raise Abort(f'{label}: 팔 전류 {[round(x) for x in ma]} mA > 900 → 그 자리 유지')
        RUNLOG.append(dict(arm=label, dur=round(dur, 2), peak_ma=round(peak) if EFFORT_OK[0] else None, js_period_s=js_period()))
        cur, _ = logical_now()
        err = max(abs(x - y) for x, y in zip(cur, q))
        print(f'    도착 오차 최대 {err:.3f} rad, 현재 {[round(v, 3) for v in cur]}', flush=True)
        if err > tol:
            hold()
            raise Abort(f'{label}: 관절이 목표에 못 감(오차 {err:.2f} rad) → 그 자리 유지')

    def hold():
        cur, _ = logical_now()
        raw = [v + o for v, o in zip(cur, OFF)]
        arm_pub.publish(JointTrajectory(joint_names=ARM_J, points=[JointTrajectoryPoint(
            positions=raw, velocities=[0.0] * 4, time_from_start=dmsg(0.3))]))
        spin(0.1)

    def grip_to(v, label, wait=1.5):
        print(f'  그리퍼 {label} {v}', flush=True)
        grip_pub.publish(JointTrajectory(joint_names=['gripper_left_joint'], points=[JointTrajectoryPoint(
            positions=[v], velocities=[0.0], time_from_start=dmsg(1.0))]))
        spin(wait)
        return logical_now()[1]

    def gap_to_joint(gap):
        return GRIP_CLOSED + (gap - GAP_CLOSED) / (GAP_OPEN - GAP_CLOSED) * (GRIP_OPEN - GRIP_CLOSED)

    def joint_to_gap(v):
        return GAP_CLOSED + (v - GRIP_CLOSED) / (GRIP_OPEN - GRIP_CLOSED) * (GAP_OPEN - GAP_CLOSED)

    def grip_close_g3(width):
        """Lv3 G3: 목표 = 물품 폭 −10 mm(닫힘 한계 아래면 닫힘). 닫는 동안 그리퍼 위치가 .4 s 정체 = 접촉 → 그 자리 hold.
        성공 = 접촉했고 손끝 간격 ∈ [폭−6, 폭+2] mm. 그리퍼 전류는 안 나옴(위치 정체로만 판단)."""
        tgt = max(GRIP_CLOSED, gap_to_joint(width - 0.010))
        print(f'  그리퍼 닫기(G3): 물품 폭 {width * 1000:.1f} mm → 목표 간격 {joint_to_gap(tgt) * 1000:.1f} mm (관절 {tgt:.4f}), 2.0 s', flush=True)
        grip_pub.publish(JointTrajectory(joint_names=['gripper_left_joint'], points=[JointTrajectoryPoint(
            positions=[tgt], velocities=[0.0], time_from_start=dmsg(2.0))]))
        t0 = time.monotonic(); last = logical_now()[1]; last_t = t0; contact = False; moved = False
        while time.monotonic() - t0 < 3.0:
            spin(0.05); g = logical_now()[1]
            if g is None:
                continue
            if abs(g - last) > 0.0003:
                last, last_t = g, time.monotonic(); moved = True
            elif moved and time.monotonic() - last_t > 0.4 and g > tgt + 0.002:
                contact = True; break
            if abs(g - tgt) < 0.0005:
                break
        g = logical_now()[1]
        if contact:      # 접촉: 지금 위치를 목표로 고정(더 조이지 않음)
            grip_pub.publish(JointTrajectory(joint_names=['gripper_left_joint'], points=[JointTrajectoryPoint(
                positions=[g], velocities=[0.0], time_from_start=dmsg(0.2))]))
            spin(0.3)
        gap = joint_to_gap(g)
        ok = contact and width - 0.006 <= gap <= width + 0.002
        print(f'  그리퍼 {g:.4f} (간격 {gap * 1000:.1f} mm), 접촉 {contact} → {"잡음" if ok else "잡음 아님"}', flush=True)
        RUNLOG.append(dict(grip=round(g, 4), gap_mm=round(gap * 1000, 1), contact=contact, held=ok))
        return ok

    def tf_pt(target, source, p):
        T = tf_to_mat(buf.lookup_transform(target, source, Time(), timeout=Duration(seconds=0.5)))
        return [T[i][0] * p[0] + T[i][1] * p[1] + T[i][2] * p[2] + T[i][3] for i in range(3)]

    def pick(res, bin_front=None):
        t = target_of(res)
        tops = [f['candidates'][0]['top'] for f in res if f.get('ok') and f.get('candidates')]
        if t is None or not tops:
            print('대상 좌표 없음'); return 3
        top = float(np.median(tops))
        exp_top = ITEM_TOP.get(a.item, {}).get(a.orientation) if a.item else None
        if exp_top is None or a.orientation != 'standing' or exp_top < 0.118 or a.item not in ITEM_GRIP_W:
            print(f'집기는 세운 물품만(꼭대기 ≥ .118 m, --item 필요) — Lv3 DEMO-FRONT-SMOOTH-01 (d). 지금: {a.item} {a.orientation} → 집기 안 함'); return 7
        q0, g0 = logical_now()
        if home_of(q0) is None:
            print(f'팔이 정면·B 자세가 아님 {[round(v, 3) for v in q0]} → 집기 안 함'); return 7
        print(f'대상 odom ({t[0]:.3f},{t[1]:.3f}), 높이 {top * 100:.1f} cm → 정면 회전·link1 앞 {a.grasp_x} m까지 접근', flush=True)
        x, y, yaw = pose()
        rotate(math.degrees(math.remainder(math.atan2(t[1] - y, t[0] - x) - yaw, 2 * math.pi)))
        t0 = time.monotonic(); best = (float('inf'), time.monotonic())
        while True:
            spin(0.05); check()
            p1 = tf_pt('link1', 'odom', (t[0], t[1], 0.0))
            remain = p1[0] - a.grasp_x
            if remain <= 0.005 or time.monotonic() - t0 > 40:
                break
            if remain < best[0] - 0.003:
                best = (remain, time.monotonic())
            elif time.monotonic() - best[1] > 2.0:
                print(f'2초 동안 안 다가감 → Pi 안전 정지로 보임(앞 라이다 {front():.2f} m, Pi는 .30 m 미만이면 전진 막음). '
                      f'이 자리(물품 link1 앞 {p1[0]:.3f} m)에서 집기 계산', flush=True)
                break
            send(min(a.vx, 0.6 * remain + 0.015), max(-0.12, min(0.12, 1.5 * math.atan2(p1[1], p1[0]))))
        stop(); spin(0.8)
        p1 = tf_pt('link1', 'odom', (t[0], t[1], 0.0))
        floor = tf_pt('link1', 'base_footprint', (0.0, 0.0, 0.0))[2]
        gz = max(floor + top - 0.012, floor + 0.012)
        gx, gy = p1[0], p1[1]
        jg, phi = arm_ik.ik(gx, gy, gz)
        jp = arm_ik.ik_phi(gx, gy, gz + 0.06, phi) if jg else None
        if jp is None and jg:
            jp, _ = arm_ik.ik(gx, gy, gz + 0.06)
        jl = arm_ik.ik_phi(gx, gy, gz + 0.08, phi) if jg else None
        if jl is None and jg:
            jl, _ = arm_ik.ik(gx, gy, gz + 0.08)
        print(f'집기 목표 link1 ({gx:.3f},{gy:.3f},{gz:.3f}), 바닥 {floor:.3f}, phi {phi}', flush=True)
        if not (jg and jp and jl):
            print(f'IK 실패: link1 앞 {gx:.3f} m·높이 {gz:.3f} m는 R6 관절 범위 밖(서 있는 물품은 약 .37 m, 누운 물품은 약 .32 m까지) → 팔 안 움직임'); return 8
        try:
            leave_home(q0)
            grip_to(0.019, '열기')
            arm_to(jp, 3.0, '3/물품 위', tol=0.2)
            arm_to(jg, 2.5, '4/내리기', tol=0.25)
            held = grip_close_g3(ITEM_GRIP_W[a.item])
            arm_to(jl, 2.5, '5/들기', tol=0.25)
            print('*** 들어 올림: ' + ('물품 잡음' if held else '빈손') + ' ***', flush=True)
            spin(3.0)
            if bin_front is not None:
                if not held:
                    print('빈손 → 수거함 가지 않음, 팔 복귀')
                    go_home(q0)
                    return 9
                return deliver(bin_front, (gx, gy, gz + 0.08), phi, q0)
            if a.keep:
                print('--keep: 든 채 끝냄. 팔을 받칠 준비를 하세요.'); return 0 if held else 9
            arm_to(jg, 2.5, '6/내려놓기', tol=0.25)
            grip_to(0.019, '놓기')
            arm_to(jp, 2.0, '7/위로', tol=0.25)
            go_home(q0, '8/시작 자세 복귀')
            print('집기 시도 끝: ' + ('잡았다가 내려놓음' if held else '놓침') + ', 팔 복귀', flush=True)
            return 0 if held else 9
        except Abort:
            raise

    # ---------------- [초안] 수거함 넣기 ----------------
    def bin_from(res):
        """수거함 후보 → (앞 끝 odom xy, 바깥 방향 단위벡터). 방향은 '관측한 카메라 쪽이 수거함 앞'이라고 가정(초안)."""
        c = target_of(res)
        cams = [f['cam_xy'] for f in res if f.get('ok')]
        if c is None or not cams:
            return None
        cx, cy = float(np.median([q[0] for q in cams])), float(np.median([q[1] for q in cams]))
        n = np.array([cx - c[0], cy - c[1]]); n = n / max(1e-6, np.linalg.norm(n))
        front = (c[0] + n[0] * BIN_HALF_DEPTH, c[1] + n[1] * BIN_HALF_DEPTH)
        return front, (float(n[0]), float(n[1])), c

    def deliver(bin_front, carry_xyz, phi, q0):
        """든 채로 수거함 앞 끝이 link1 앞 --bin-front-x 가 될 때까지 다가가 앞 입구로 넣고 놓기.
        TODO(완성 때): 카메라로 확인한 지나온 경로만 운반, 수거함 방향 실측(뒷벽 태그), 품목별 수거함 구분, 들고 있는지 재확인."""
        (fx, fy), n, center = bin_front
        print(f'[수거함] 앞 끝 odom ({fx:.3f},{fy:.3f}) 로 운반 시작(들고 이동, 초안: 직선 경로 가정)', flush=True)
        # 1) 수거함 앞 정렬점(앞 끝에서 바깥쪽 .45 m)으로 먼저 감 → 정면으로 접근하기 위함
        ax, ay = fx + n[0] * 0.45, fy + n[1] * 0.45
        x, y, yaw = pose()
        rotate(math.degrees(math.remainder(math.atan2(ay - y, ax - x) - yaw, 2 * math.pi)))
        t0 = time.monotonic()
        while True:
            spin(0.05); check_wheels()
            x, y, yaw = pose()
            d = math.hypot(ax - x, ay - y)
            if d < 0.03 or time.monotonic() - t0 > 60:
                break
            if front() < 0.40:
                stop(); raise Abort(f'운반 중 앞 {front():.2f} m 막힘 → 정지(초안: 우회 없음)')
            err = math.remainder(math.atan2(ay - y, ax - x) - yaw, 2 * math.pi)
            send(min(a.vx, 0.5 * d + 0.015) if abs(err) < 0.5 else 0.0, max(-0.15, min(0.15, 1.5 * err)))
        stop(); spin(0.6)
        # 2) 수거함 정면으로 회전(수거함 쪽 = -n)
        x, y, yaw = pose()
        rotate(math.degrees(math.remainder(math.atan2(-n[1], -n[0]) - yaw, 2 * math.pi)))
        # 3) 앞 끝이 link1 앞 bin_front_x 가 될 때까지 천천히 전진(물품은 턱 위 높이로 들고 있음)
        t0 = time.monotonic()
        while True:
            spin(0.05); check_wheels()
            p1 = tf_pt('link1', 'odom', (fx, fy, 0.0))
            remain = p1[0] - a.bin_front_x
            if remain <= 0.005 or time.monotonic() - t0 > 30:
                break
            send(min(0.04, 0.6 * remain + 0.01), max(-0.10, min(0.10, 1.5 * math.atan2(p1[1], p1[0]))))
        stop(); spin(0.8)
        p1 = tf_pt('link1', 'odom', (fx, fy, 0.0))
        cx, cy, cz = carry_xyz
        inside = cx - p1[0]
        print(f'[수거함] 앞 끝 link1 x {p1[0]:.3f} y {p1[1]:.3f}, 물품 중심이 앞 끝 안쪽 {inside:.3f} m', flush=True)
        # 4) 물품 중심이 앞 끝 + .08 안에 오도록 팔을 더 뻗음(가능하면)
        want = p1[0] + 0.08
        if want > cx + 0.005:
            j = arm_ik.ik_phi(want, p1[1], cz, phi) or arm_ik.ik(want, p1[1], cz)[0]
            if j is None:
                print(f'[수거함] 팔을 x {want:.3f}까지 못 뻗음(IK) → 지금 자리에서 놓을지 판단: 안쪽 {inside:.3f} m')
                if inside < 0.03:
                    raise Abort('물품이 수거함 안쪽에 충분히 들어가지 않음 → 든 채 정지(사용자 개입)')
            else:
                arm_to(j, 2.5, '넣기/앞으로 밀기', tol=0.25)
        grip_to(0.019, '넣기/놓기', wait=1.5)
        # 5) 팔을 위로 빼고, 차체 후진, 팔 B 복귀
        arm_to([0.0, q0[1], 0.0, 0.0], 3.0, '넣기/팔 빼기', tol=0.2)
        forward_back(0.25)
        if home_of(q0) == 'B':
            arm_to([q0[0], q0[1], 0.0, 0.0], 3.0, '왼쪽으로', tol=0.2)
        arm_to(q0, 2.5, '시작 자세 복귀', tol=0.15)
        print('[수거함] 넣기 시도 끝(초안). 들어갔는지 카메라 재확인은 아직 없음', flush=True)
        return 0

    def check_wheels():
        """운반 중: 센서 끊김만 검사(팔은 일부러 움직였으므로 B 대비 검사 안 함)."""
        now = time.monotonic()
        for k, lim in (('odom', .5), ('js', 1.0), ('scan', .6)):
            if now - S['t'].get(k, 0) > lim:
                raise Abort(f'{k} 끊김')

    def forward_back(dist):
        x0, y0, _ = pose(); t0 = time.monotonic()
        while True:
            spin(0.05); check_wheels()
            x, y, _ = pose()
            if math.hypot(x - x0, y - y0) >= dist or time.monotonic() - t0 > dist / 0.04 + 3:
                break
            send(-0.04, 0.0)        # 후진: 뒤 라이다 확인은 초안에서 생략(TODO)
        stop(); spin(0.5)

    def search(kind):
        """제자리 회전·전진하며 kind(item/bin) 찾기 → res 또는 None."""
        steps = max(1, round(360 / a.step_deg))
        for rnd in range(a.rounds):
            for k in range(steps):
                roi, why, res = look(kind)
                if roi is not None:
                    print(f'[{kind}] 찾음: ROI {roi} ({why}), 회차 {rnd + 1}, 회전 {k * a.step_deg:.0f}°', flush=True)
                    return res
                c = (res[-1]['candidates'] + res[-1]['rejected'])[:2] if res else []
                print(f'[{kind} {rnd + 1}-{k + 1}/{steps}] 없음: {why} | ' +
                      '; '.join(f"폭{x.get('width')} 높이{x.get('top')} 거리{x.get('dist')} {x.get('why', '')}" for x in c), flush=True)
                rotate(a.step_deg)
            if rnd + 1 < a.rounds and not forward(a.fwd):
                print(f'앞 {front():.2f} m라 전진 안 함'); break
        return None

    def approach(res):
        t = target_of(res)
        if t is None:
            print('대상 좌표 없음'); return 3
        x, y, yaw = pose()
        d = math.hypot(t[0] - x, t[1] - y)
        print(f'대상 odom ({t[0]:.3f},{t[1]:.3f}) 거리 {d:.2f} m → 정면으로 회전 뒤 {a.stop_d} m까지 접근')
        rotate(math.degrees(math.remainder(math.atan2(t[1] - y, t[0] - x) - yaw, 2 * math.pi)))
        t0 = time.monotonic()
        while True:
            spin(0.05); check()
            x, y, yaw = pose()
            d = math.hypot(t[0] - x, t[1] - y)
            err = math.remainder(math.atan2(t[1] - y, t[0] - x) - yaw, 2 * math.pi)
            if d <= a.stop_d or time.monotonic() - t0 > 30:
                break
            f = front()
            if f < 0.33:
                print(f'앞 {f:.2f} m에 물체 → 접근 멈춤'); break
            send(min(a.vx, 0.5 * (d - a.stop_d) + 0.02), max(-0.15, min(0.15, 1.2 * err)))
        stop(); spin(0.6)
        x, y, yaw = pose()
        print(f'접근 끝: 물품까지 {math.hypot(t[0] - x, t[1] - y):.2f} m')
        rotate(-90.0)       # 물품을 팔 카메라 쪽(왼쪽)에 둠
        roi, why, res2 = look()
        t2 = target_of(res2) if roi is not None else None
        if t2 is None:
            print(f'집기 자리 재관측: 물품 못 봄({why})'); return 6
        x, y, yaw = pose()
        print(f'집기 자리 재관측: 물품 odom ({t2[0]:.3f},{t2[1]:.3f}), 거리 {math.hypot(t2[0] - x, t2[1] - y):.2f} m, ROI {roi}')
        print('집기 자세 도착. (실물 팔 집기 명령은 아직 없음 — 여기서 정지)')
        return 0

    rc = 3
    try:
        t0 = time.monotonic()
        while time.monotonic() - t0 < 15:
            spin(0.2)
            if S['color'] and S['depth'] and S['info'] and S['odom'] and S['js'] and S['scan']:
                break
        else:
            print('센서 없음 — 촬영 launch가 떠 있는지 확인'); return 2
        arm0 = arm()
        if a.bin:
            print('--bin(수거함 운반·넣기)은 Lv3 DEMO-FRONT-SMOOTH-01에서 불허(후진 뒤 확인 없음·미검토) → 실행 안 함'); return 7
        if a.turn is not None:
            x0, y0, w0 = pose(); rotate(a.turn)
            print(f'회전 끝: {math.degrees(math.remainder(pose()[2] - w0, 2 * math.pi)):.1f}°'); return 0
        if a.move is not None:
            if a.move >= 0 and front() < a.move + 0.30:
                print(f'앞 {front():.2f} m라 {a.move} m 전진 안 함(Pi는 .30 m 미만이면 막음)'); return 5
            x0, y0, _ = pose(); t0 = time.monotonic()
            while True:
                spin(0.05); check()
                x, y, _ = pose(); d = math.hypot(x - x0, y - y0)
                if d >= abs(a.move) - 0.005 or time.monotonic() - t0 > abs(a.move) / 0.04 + 3:
                    break
                send(math.copysign(min(a.vx, 0.6 * (abs(a.move) - d) + 0.02), a.move), 0.0)
            stop(); spin(0.4)
            x, y, _ = pose(); print(f'이동 끝: {math.hypot(x - x0, y - y0):.3f} m'); return 0
        if a.bin:
            bres = search('bin')
            if bres is None:
                print('수거함 못 찾음'); return 3
            bf = bin_from(bres)
            if bf is None:
                print('수거함 위치 계산 실패'); return 3
            print(f'수거함 중심 odom ({bf[2][0]:.3f},{bf[2][1]:.3f}), 앞 끝 ({bf[0][0]:.3f},{bf[0][1]:.3f}) 기억', flush=True)
            ires = search('item')
            if ires is None:
                print('물품 못 찾음'); return 3
            return pick(ires, bin_front=bf)
        steps = max(1, round(360 / a.step_deg))
        for rnd in range(a.rounds):
            for k in range(steps):
                roi, why, res = look()
                if roi is not None:
                    print(f'찾음: ROI {roi} ({why}), 회차 {rnd + 1}, 회전 {k * a.step_deg:.0f}°'); rc = 0
                    if a.pick:
                        return pick(res)
                    if a.approach:
                        return approach(res)
                    return 0
                c = (res[-1]['candidates'] + res[-1]['rejected'])[:2] if res else []
                print(f'[{rnd + 1}-{k + 1}/{steps}] 없음: {why} | ' +
                      '; '.join(f"폭{x.get('width')} 거리{x.get('dist')} {x.get('why', '')}" for x in c))
                rotate(a.step_deg)
            if rnd + 1 < a.rounds:
                if forward(a.fwd):
                    print(f'한 바퀴 없음 → {a.fwd} m 전진')
                else:
                    print(f'한 바퀴 없음, 앞 {front():.2f} m라 전진 안 함'); break
        print('못 찾음'); return 3
    except Abort as e:
        print('정지:', e); rc = 5 if '회전 안 함' in str(e) else 4; return rc
    except KeyboardInterrupt:
        print('Ctrl+C → 정지'); return 130
    finally:
        try:
            stop()
            if RUNLOG:
                rec = dict(t=time.strftime('%Y-%m-%dT%H:%M:%S'), argv=sys.argv[1:], effort_available=EFFORT_OK[0], steps=RUNLOG)
                out = os.path.expanduser('~/p3_demo_search/reports'); os.makedirs(out, exist_ok=True)
                fn = os.path.join(out, time.strftime('pick_%Y%m%dT%H%M%S.json'))
                open(fn, 'w').write(json.dumps(rec, indent=1, ensure_ascii=False))
                print(f'실행 기록 {fn} (팔 전류 {"받음" if EFFORT_OK[0] else "못 받음 → dur ≥3 s 유지"}; 배터리 전압 토픽 없음 → 실행 중 11.5 V 감시 불가)')
        finally:
            node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
