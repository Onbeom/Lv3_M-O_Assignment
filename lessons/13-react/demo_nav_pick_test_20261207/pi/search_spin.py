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
GRIP_OPEN_CMD = 0.018    # 12-08: 실제로 열 때는 URDF 상한 .019보다 .001 안쪽(1222 tick=.01901로 읽혀 다음 launch 활성화 거부됨)
GAP_OPEN, GAP_CLOSED = 0.0725, 0.017                   # 그 때 손끝 간격(m, 사용자 12-07 실측)
FOOT = (-0.205, 0.077, -0.155, 0.155)   # waffle 차체 바닥 사각형(base_footprint x 최소·최대, y 최소·최대)
ITEM_HALF_DEPTH = {'coke250': 0.02625, 'pokeball_soda220_label': 0.0264, 'pokeball_soda220_nolabel': 0.0264,
                   'chocoemong190_choco': 0.0185, 'chocoemong190_matcha': 0.0185}   # 카메라 쪽에서 본 물품 앞면 → 중심까지(반지름·두께 절반)
NEAR_FACE_K = 0.8   # 보이는 앞면 점들의 중앙값은 중심보다 반지름의 약 .78배 카메라 쪽(원기둥) → 그만큼 뒤로 옮김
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
    ap.add_argument('--hold', action='store_true', help='12-08: 들어 올린 채 멈춰 사진 → 엔터(또는 --hold-max 초 지나면) 그 자리에 내려놓기')
    ap.add_argument('--hold-max', type=float, default=60.0, help='든 채 기다리는 최대 시간(s), 지나면 자동으로 내려놓음(10..120)')
    ap.add_argument('--hold-ma', type=float, default=850.0, help='든 채 팔 전류가 이 값을 넘으면 바로 내려놓음')
    ap.add_argument('--no-photo', action='store_true', help='기록 사진 저장 안 함')
    ap.add_argument('--item', default=None, help='물품 key(높이로 후보 거름)')
    ap.add_argument('--orientation', default='standing', choices=['standing', 'lying'])
    ap.add_argument('--top-tol', type=float, default=0.035, help='물품 꼭대기 높이 허용 오차(m)')
    ap.add_argument('--turn', type=float, default=None, help='제자리 회전만 하고 끝(도, +왼쪽/−오른쪽)')
    ap.add_argument('--move', type=float, default=None, help='직진만 하고 끝(m, −는 후진)')
    ap.add_argument('--sweep-margin', type=float, default=0.05, help='제자리 회전 때 차체·팔 끝과 라이다 점 최소 여유(m)')
    ap.add_argument('--search-wz', type=float, default=0.15, help='찾으며 계속 돌 때 회전 속도(rad/s, 재방문 기준 .15)')
    ap.add_argument('--confirm-need', type=int, default=5, help='의심 뒤 정지 10장 중 같은 자리에서 이만큼 보이면 찾음')
    ap.add_argument('--step-search', action='store_true', help='예전 방식: 30° 돌고 서서 10장 보기')
    ap.add_argument('--premeasure-x', type=float, default=0.42, help='집기 전 이 거리(link1 앞, m)에서 멈춰 다시 재고 마저 다가감')
    ap.add_argument('--grasp-dy', type=float, default=None, help='집기 좌우 보정(m, +왼쪽). 없으면 ~/p3_demo_search/grasp_calib.json의 dy(없으면 0)')
    a = ap.parse_args()
    if a.hold and not (10 <= a.hold_max <= 120 and 300 <= a.hold_ma <= 900):
        print('--hold-max 10..120 s, --hold-ma 300..900 mA만'); return 2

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
    # 12-08: 가벼운 odom·js·scan을 먼저 등록(실행기가 먼저 처리). 영상이 먼저면 찾기 중 odom 처리가 밀려 '끊김'으로 오판됨
    node.create_subscription(Odometry, '/odom', put('odom'), qos_profile_sensor_data)
    node.create_subscription(JointState, '/joint_states', put('js'), qos_profile_sensor_data)
    node.create_subscription(LaserScan, '/scan', put('scan'), qos_profile_sensor_data)
    node.create_subscription(Image, '/camera/color/image_raw', put('color'), qos_profile_sensor_data)
    node.create_subscription(Image, '/camera/aligned_depth_to_color/image_raw', put('depth'), qos_profile_sensor_data)
    node.create_subscription(CameraInfo, '/camera/color/camera_info', put('info'), qos_profile_sensor_data)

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
        lims = (('odom', .5), ('js', 1.0), ('scan', .6))
        now = time.monotonic()
        stale = [k for k, lim in lims if now - S['t'].get(k, 0) > lim]
        if stale:   # 12-08: 영상 처리로 콜백이 밀렸을 수 있음 → 0.3 s 받아 본 뒤 다시 판단(바퀴 명령은 그대로, Pi가 0.5 s 무명령이면 멈춤)
            gaps = {k: round(now - S['t'].get(k, 0), 2) for k in stale}
            spin(0.3)
            now = time.monotonic()
            still = [k for k, lim in lims if now - S['t'].get(k, 0) > lim]
            RUNLOG.append(dict(stale=gaps, recovered=not still))
            if still:
                raise Abort(f'{still[0]} 끊김(마지막 받은 지 {now - S["t"].get(still[0], 0):.2f} s)')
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

    # ---------------- 12-08: 계속 돌며 찾기(한 장이라도 보이면 의심 → 멈춰 확인) ----------------
    def with_limits(kind, fn):
        """look()과 같은 기준(수거함 / 물품 꼭대기 높이)으로 OAR 한계를 잠시 바꿔 fn() 실행."""
        if kind == 'bin':
            new = dict(BIN_LIM)
        else:
            exp = ITEM_TOP.get(a.item, {}).get(a.orientation) if a.item else None
            new = {} if exp is None else dict(TOP_MIN=max(0.02, exp - a.top_tol), TOP_MAX=exp + a.top_tol)
        saved = {k: getattr(OAR, k) for k in new}
        for k, v in new.items():
            setattr(OAR, k, v)
        try:
            return fn()
        finally:
            for k, v in saved.items():
                setattr(OAR, k, v)

    def one_frame(last):
        """새 color·depth 한 쌍 → (find_roi 결과, depth 시각) 또는 None."""
        if not S['color'] or not S['depth'] or S['info'] is None:
            return None
        c = S['color'][-1]
        d = min(S['depth'], key=lambda x: abs(stamp_s(x) - stamp_s(c)))
        if abs(stamp_s(d) - stamp_s(c)) > 0.05 or stamp_s(d) == last:
            return None
        try:
            T = tf_to_mat(buf.lookup_transform('odom', c.header.frame_id, Time(), timeout=Duration(seconds=0.2)))
        except Exception:
            return None
        f = find_roi(img_array(d), S['info'].k, T, pose()[:2])
        f['cam_xy'] = (T[0][3], T[1][3])
        return f, stamp_s(d)

    def gather(kind, n=10, timeout=8.0):
        out, last, t0 = [], None, time.monotonic()
        while len(out) < n and time.monotonic() - t0 < timeout:
            spin(0.05); check()
            r = with_limits(kind, lambda: one_frame(last))
            if r:
                out.append(r[0]); last = r[1]
        return out

    def confirm(kind, near=None, near_r=0.10, allow_grip_zone=False):
        """정지 10장 → 같은 자리(±3 cm)에 a.confirm_need장 이상 보이는 후보 → pick()이 쓰는 res 형식, 아니면 None.
        near가 있으면 그 점 near_r 안의 후보만. allow_grip_zone이면 '그리퍼 자리'로만 빠진 후보도 near 8 cm 안이면 씀."""
        fr = gather(kind)
        per = []
        for f in fr:
            cs = list(f.get('candidates') or [])
            if allow_grip_zone and near is not None:
                cs += [c for c in f.get('rejected', []) if c.get('why') == ['그리퍼 자리'] and math.dist(c['xy'], near) < 0.08]
            if near is not None:
                cs = [c for c in cs if math.dist(c['xy'], near) < near_r]
            per.append(cs)
        best = None
        for cs in per:
            for c in cs:
                hits = [next((q for q in cs2 if math.dist(q['xy'], c['xy']) < 0.03), None) for cs2 in per]
                k = sum(h is not None for h in hits)
                key = (k, -c.get('dist', 9))
                if best is None or key > best[0]:
                    best = (key, hits)
        RUNLOG.append(dict(confirm=kind, same_spot=best[0][0] if best else 0, frames=len(fr), need=a.confirm_need,
                           near=None if near is None else [round(near[0], 3), round(near[1], 3)], grip_zone=allow_grip_zone))
        if best is None or best[0][0] < a.confirm_need:
            return None, f'10장 중 같은 자리 {best[0][0] if best else 0}장(필요 {a.confirm_need})', fr
        res = [dict(ok=True, candidates=[h], cam_xy=f['cam_xy']) for h, f in zip(best[1], fr) if h is not None]
        return res, f'{best[0][0]}/{len(fr)}장', fr

    def search_cont(kind):
        """제자리에서 계속 왼쪽으로 돌며 매 장 확인 → 한 장이라도 후보가 보이면 멈추고 confirm. 한 바퀴 없으면 전진(a.rounds)."""
        dismissed = []
        for rnd in range(a.rounds):
            print(f'[{kind}] {rnd + 1}바퀴째: 계속 돌며 찾기({a.search_wz} rad/s)', flush=True)
            tr = Turn(); last = None; t0 = time.monotonic(); frames = 0
            while abs(tr.done()) < 2 * math.pi and time.monotonic() - t0 < 2 * math.pi / a.search_wz * 2.5 + 30:
                spin(0.05); check()
                guard_turn(math.degrees(2 * math.pi - tr.done()), tr.done())
                send(0, a.search_wz)
                r = with_limits(kind, lambda: one_frame(last))
                if not r:
                    continue
                f, last = r; frames += 1
                sus = [c for c in f.get('candidates') or [] if all(math.dist(c['xy'], q) > 0.08 for q in dismissed)]
                if not sus:
                    continue
                stop(); spin(0.4)
                c0 = min(sus, key=lambda c: c.get('dist', 9))
                print(f'[{kind} 의심] {math.degrees(tr.done()):.0f}°에서 폭 {c0.get("width")} 높이 {c0.get("top")} 거리 {c0.get("dist")} → 멈춰 확인', flush=True)
                save_photo('suspect', kind, dict(candidate=c0, turned_deg=round(math.degrees(tr.done()), 1)))
                res, why, _ = confirm(kind)
                if res:
                    print(f'[{kind}] 찾음: {why}, {rnd + 1}바퀴째 {math.degrees(tr.done()):.0f}°', flush=True)
                    save_photo('found', kind, dict(why=why, target=target_of(res)))
                    return res
                print(f'[{kind}] 확인 안 됨({why}) → 그 자리는 이번 찾기에서 건너뛰고 계속 회전', flush=True)
                save_photo('reject', kind, dict(why=why, candidate=c0))
                dismissed += [c['xy'] for c in sus]
            stop(); spin(0.4)
            print(f'[{kind}] {rnd + 1}바퀴 동안 못 찾음(본 장 {frames})', flush=True)
            if rnd + 1 < a.rounds and not forward(a.fwd):
                print(f'앞 {front():.2f} m라 전진 안 함'); break
        return None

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

    def sweep_gap(deg, detail=False):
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
                i = int(d.argmin())
                best = (m, math.degrees(t), (round(float(X[i]), 3), round(float(Y[i]), 3)))
        return best if detail else best[:2]

    def rotate(deg):
        print(f'제자리 {deg:+.0f}° 회전 — 라이다는 바닥 위 .132 m 아래 물체(누운 물품·세운 초코에몽)를 못 봅니다. 주변을 눈으로 확인하세요(이상하면 Ctrl+C).', flush=True)
        gap, at = sweep_gap(deg)
        if gap < a.sweep_margin:
            raise Abort(f'{deg:.0f}° 돌면 {at:.0f}° 지점에서 차체·팔과 라이다 점이 {gap:.2f} m → 제자리 회전 안 함(여유 {a.sweep_margin} m)')
        goal = math.radians(deg)
        tr = Turn()
        t0 = time.monotonic()
        while True:
            spin(0.05); check()
            done = tr.done()
            if abs(goal - done) < 0.03 or time.monotonic() - t0 > abs(deg) / math.degrees(a.wz) * 2.5 + 2:
                break
            guard_turn(math.degrees(goal - done), done)
            send(0, math.copysign(a.wz if abs(goal - done) > 0.15 else max(0.08, a.wz * 0.5), goal - done))
        stop(); spin(0.6)
        return math.degrees(tr.done())

    class Turn:
        """odom yaw를 매번 차이로 더해 감(±180° 넘어도 누적, 12-08 360° 회전이 180°에서 꼬이던 결함 수정)."""
        def __init__(self):
            self.prev = pose()[2]; self.acc = 0.0

        def done(self):
            y = pose()[2]
            self.acc += math.remainder(y - self.prev, 2 * math.pi); self.prev = y
            return self.acc

    def guard_turn(remain_deg, done):
        """남은 회전 궤적 검사(0.3 s마다). 막히면 어느 점(차체 기준)인지 출력하고 정지."""
        now = time.monotonic()
        if now - GUARD_T[0] < 0.3:
            return
        GUARD_T[0] = now
        g2, at2, pt = sweep_gap(remain_deg, detail=True)
        if g2 < a.sweep_margin - 0.01:
            stop()
            raise Abort(f'회전 {math.degrees(done):+.0f}°에서 멈춤: 남은 회전 {at2:+.0f}° 지점에서 라이다 점(차체 기준 x {pt[0]:+.2f}, y {pt[1]:+.2f} m)과 '
                        f'{g2:.2f} m — 사람·물체가 가까이 왔거나 바퀴가 미끄러짐(확인 뒤 다시 명령)')
    GUARD_T = [0.0]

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

    # ---------------- 12-08: 기록 사진(사용자 지시) ----------------
    # 한 launch에서 찍은 사진은 같은 폴더: start_pick_demo.sh가 ~/p3_demo_search/photos/launch_<시각>을 만들고 CURRENT에 경로를 적음.
    # 이름: <물품><동작>_<YYMMDDHHMM>(.jpg 컬러, _depth.png 16비트 mm, .json 자세·후보). 같은 이름이면 _2, _3.
    PHOTO_ROOT = os.path.expanduser('~/p3_demo_search/photos')
    PHOTO_MIN_FREE_MB = 550        # smooth_arm_move 시작 조건(500 MB)을 지키려고 그보다 위에서 멈춤
    ITEM_SHORT = {'coke250': 'coke', 'pokeball_soda220_label': 'pokeball', 'pokeball_soda220_nolabel': 'pokeballclear',
                  'chocoemong190_choco': 'choco', 'chocoemong190_matcha': 'matcha'}
    PHOTO_N = [0]

    def photo_dir():
        try:
            d = open(os.path.join(PHOTO_ROOT, 'CURRENT')).read().strip()
        except OSError:
            d = ''
        if not d or not os.path.isdir(d):
            d = os.path.join(PHOTO_ROOT, time.strftime('nolaunch_%y%m%d%H%M%S'))
            os.makedirs(d, exist_ok=True)
            with open(os.path.join(PHOTO_ROOT, 'CURRENT'), 'w') as f:
                f.write(d)
        return d

    def save_photo(tag, kind='item', extra=None):
        """지금 컬러·깊이 한 쌍을 저장. 실패해도 동작은 계속(기록용)."""
        if a.no_photo:
            return None
        try:
            import shutil
            import cv2
            free = shutil.disk_usage(PHOTO_ROOT if os.path.isdir(PHOTO_ROOT) else os.path.expanduser('~')).free / 2**20
            if free < PHOTO_MIN_FREE_MB:
                print(f'[사진] 디스크 여유 {free:.0f} MB < {PHOTO_MIN_FREE_MB} → 저장 안 함', flush=True); return None
            spin(0.15)
            if not S['color']:
                return None
            c = S['color'][-1]
            dm = min(S['depth'], key=lambda x: abs(stamp_s(x) - stamp_s(c))) if S['depth'] else None
            h, w = c.height, c.width
            ch = 3 if c.encoding in ('rgb8', 'bgr8') else None
            if ch is None:
                return None
            img = np.frombuffer(bytes(c.data), np.uint8).reshape(h, c.step)[:, :w * 3].reshape(h, w, 3)
            if c.encoding == 'rgb8':
                img = img[:, :, ::-1]
            d = photo_dir()
            who = 'bin' if kind == 'bin' else ITEM_SHORT.get(a.item, 'item')
            base = f'{who}{tag}_{time.strftime("%y%m%d%H%M")}'
            k = 1; name = base
            while os.path.exists(os.path.join(d, name + '.jpg')):
                k += 1; name = f'{base}_{k}'
            cv2.imwrite(os.path.join(d, name + '.jpg'), np.ascontiguousarray(img), [cv2.IMWRITE_JPEG_QUALITY, 92])
            if dm is not None and dm.encoding in ('16UC1', 'mono16'):
                dep = np.frombuffer(bytes(dm.data), np.uint16).reshape(dm.height, dm.step // 2)[:, :dm.width]
                cv2.imwrite(os.path.join(d, name + '_depth.png'), np.ascontiguousarray(dep))
            js = S['js']
            meta = dict(name=name, tag=tag, kind=kind, item=a.item, orientation=a.orientation, t=time.strftime('%Y-%m-%dT%H:%M:%S'),
                        color_stamp=stamp_s(c), depth_stamp=stamp_s(dm) if dm is not None else None,
                        odom_xyyaw=[round(v, 4) for v in pose()] if S['odom'] else None,
                        joints=dict(zip(js.name, [round(v, 4) for v in js.position])) if js else None,
                        K=list(S['info'].k) if S['info'] else None, extra=extra)
            with open(os.path.join(d, name + '.json'), 'w') as f:
                json.dump(meta, f, ensure_ascii=False, default=str)
            PHOTO_N[0] += 1
            RUNLOG.append(dict(photo=name, dir=d))
            print(f'[사진] {name}', flush=True)
            return name
        except Exception as e:  # noqa: BLE001 — 사진 실패는 기록만
            print(f'[사진] 저장 실패: {e!r}', flush=True)
            return None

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

    def hold_wait():
        """든 채 멈춤: 엔터(내려놓기)·유지 상한·팔 전류 > --hold-ma 중 먼저 오는 것까지. 그동안 바퀴 명령 0.
        Lv3 H1: joint_states가 1.0 s 넘게 끊기면 경고하고 Abort(내려놓기 명령 안 보냄 — 드라이버 응답 없음).
        Lv3 H2: effort를 못 받으면 유지 상한 20 s. Lv3 H3: 시작·끝 사진 메타에 최대 전류·js 나이."""
        import select
        spin(0.3)
        ma0 = effort_ma()
        hold_max = a.hold_max if ma0 else min(a.hold_max, 20.0)
        if not ma0:
            print('팔 전류(effort)를 못 받음 → 전류 감시 없음, 유지 상한 20 s로 줄임(Lv3 H2)', flush=True)
        js_age = lambda: round(time.monotonic() - S['t'].get('js', 0), 2)  # noqa: E731
        save_photo('pick', 'item', dict(hold='start', peak_ma=max(abs(x) for x in ma0) if ma0 else None, js_age_s=js_age(), hold_max_s=hold_max))
        print(f'*** 든 채 멈춤. 내려놓으려면 엔터(최대 {hold_max:.0f} s 뒤 자동으로 내려놓음' +
              (f', 팔 전류 > {a.hold_ma:.0f} mA면 바로' if ma0 else '') + '). 팔 아래를 받칠 준비를 하세요. ***', flush=True)
        t0 = time.monotonic(); peak = max(abs(x) for x in ma0) if ma0 else 0.0; why = 'timeout'
        while time.monotonic() - t0 < hold_max:
            spin(0.2)
            if js_age() > 1.0:
                RUNLOG.append(dict(hold_s=round(time.monotonic() - t0, 1), hold_end='js_lost', js_age_s=js_age(), hold_peak_ma=round(peak) if ma0 else None))
                print('\n' + '!' * 60 + f'\n!!! 드라이버 응답 없음(joint_states {js_age():.1f} s 끊김) — 팔 아래를 받치세요 !!!\n'
                      '!!! 내려놓기 명령은 보내지 않음(드라이버가 없으면 의미 없음). launch 상태를 확인하세요 !!!\n' + '!' * 60, flush=True)
                raise Abort(f'든 채 joint_states {js_age():.1f} s 끊김 → hold 끝(내려놓기 안 함)')
            ma = effort_ma()
            if ma:
                peak = max(peak, max(abs(x) for x in ma))
                if max(abs(x) for x in ma) > a.hold_ma:
                    why = f'current {max(abs(x) for x in ma):.0f} mA'; break
            try:
                if sys.stdin.isatty() and select.select([sys.stdin], [], [], 0)[0]:
                    sys.stdin.readline(); why = 'enter'; break
            except (OSError, ValueError):
                pass
        dur = round(time.monotonic() - t0, 1)
        RUNLOG.append(dict(hold_s=dur, hold_end=why, hold_max_s=hold_max, hold_peak_ma=round(peak) if ma0 else None))
        save_photo('pickend', 'item', dict(hold='end', hold_end=why, hold_s=dur, peak_ma=round(peak) if ma0 else None, js_age_s=js_age()))
        print(f'든 채 {dur} s ({why}), 최대 {peak:.0f} mA → 내려놓기', flush=True)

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
        def face_center(t, res):
            """보이는 앞면 중앙값 → 물품 중심(카메라에서 멀어지는 쪽으로 반지름×.8)."""
            cams = [f['cam_xy'] for f in res if f.get('cam_xy')]
            hd = ITEM_HALF_DEPTH.get(a.item, 0.0) * NEAR_FACE_K
            if not cams or hd <= 0:
                return t
            cx, cy = float(np.median([q[0] for q in cams])), float(np.median([q[1] for q in cams]))
            v = np.array([t[0] - cx, t[1] - cy]); v = v / max(1e-6, np.linalg.norm(v))
            return (t[0] + v[0] * hd, t[1] + v[1] * hd)

        t = face_center(t, res)
        print(f'대상 odom ({t[0]:.3f},{t[1]:.3f})(앞면→중심 보정), 높이 {top * 100:.1f} cm → 정면 회전·link1 앞 {a.premeasure_x} m에서 다시 재기', flush=True)

        def drive_to(t, stop_x, label):
            x, y, yaw = pose()
            rotate(math.degrees(math.remainder(math.atan2(t[1] - y, t[0] - x) - yaw, 2 * math.pi)))
            t0 = time.monotonic(); best = (float('inf'), time.monotonic())
            while True:
                spin(0.05); check()
                p1 = tf_pt('link1', 'odom', (t[0], t[1], 0.0))
                remain = p1[0] - stop_x
                if remain <= 0.005 or time.monotonic() - t0 > 40:
                    break
                if remain < best[0] - 0.003:
                    best = (remain, time.monotonic())
                elif time.monotonic() - best[1] > 2.0:
                    print(f'{label}: 2초 동안 안 다가감 → Pi 안전 정지로 보임(앞 라이다 {front():.2f} m, Pi는 .30 m 미만이면 전진 막음). '
                          f'이 자리(물품 link1 앞 {p1[0]:.3f} m)에서 계속', flush=True)
                    break
                send(min(a.vx, 0.6 * remain + 0.015), max(-0.12, min(0.12, 1.5 * math.atan2(p1[1], p1[0]))))
            stop(); spin(0.8)

        p1 = tf_pt('link1', 'odom', (t[0], t[1], 0.0))
        if p1[0] > a.premeasure_x + 0.03:
            drive_to(t, a.premeasure_x, '다시 재기 전 접근')
            res2, why2, _ = confirm('item', near=t, near_r=0.10, allow_grip_zone=True)
            save_photo('remeasure', 'item', dict(why=why2, ok=bool(res2)))
            if res2:
                t2 = face_center(target_of(res2), res2)
                print(f'다시 잼({why2}): odom ({t2[0]:.3f},{t2[1]:.3f}), 처음 값과 {math.dist(t, t2) * 100:.1f} cm 차이 → 새 값 사용', flush=True)
                t = t2
            else:
                print(f'다시 재기 실패({why2}) → 처음 값으로 계속', flush=True)
        dy = a.grasp_dy
        if dy is None:
            try:
                dy = float(json.load(open(os.path.expanduser('~/p3_demo_search/grasp_calib.json')))['dy'])
            except Exception:
                dy = 0.0
        t0 = time.monotonic(); best = (float('inf'), time.monotonic())
        x, y, yaw = pose()
        rotate(math.degrees(math.remainder(math.atan2(t[1] - y, t[0] - x) - yaw, 2 * math.pi)))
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
        gx, gy = p1[0], p1[1] + dy
        if dy:
            print(f'좌우 보정 dy {dy:+.3f} m 적용(+왼쪽)', flush=True)
        jg, phi = arm_ik.ik(gx, gy, gz)
        jp = arm_ik.ik_phi(gx, gy, gz + 0.06, phi) if jg else None
        if jp is None and jg:
            jp, _ = arm_ik.ik(gx, gy, gz + 0.06)
        jl = arm_ik.ik_phi(gx, gy, gz + 0.08, phi) if jg else None
        if jl is None and jg:
            jl, _ = arm_ik.ik(gx, gy, gz + 0.08)
        print(f'집기 목표 link1 ({gx:.3f},{gy:.3f},{gz:.3f}), 바닥 {floor:.3f}, phi {phi}', flush=True)
        RUNLOG.append(dict(grasp_target_link1=[round(gx, 3), round(gy, 3), round(gz, 3)], target_odom=[round(t[0], 3), round(t[1], 3)], dy=dy, phi=phi))
        if not (jg and jp and jl):
            print(f'IK 실패: link1 앞 {gx:.3f} m·높이 {gz:.3f} m는 R6 관절 범위 밖(서 있는 물품은 약 .37 m, 누운 물품은 약 .32 m까지) → 팔 안 움직임'); return 8
        save_photo('prepick', 'item', dict(grasp_target_link1=[round(gx, 3), round(gy, 3), round(gz, 3)]))
        try:
            leave_home(q0)
            grip_to(GRIP_OPEN_CMD, '열기')
            arm_to(jp, 3.0, '3/물품 위', tol=0.2)
            arm_to(jg, 2.5, '4/내리기', tol=0.25)
            held = grip_close_g3(ITEM_GRIP_W[a.item])
            save_photo('grasp', 'item', dict(held_reference_only=held))
            arm_to(jl, 2.5, '5/들기', tol=0.25)
            print('*** 들어 올림(잡음 판정은 참고용, 근거 없음): ' + ('물품 잡음' if held else '빈손') + ' ***', flush=True)
            spin(1.0)
            if a.hold and bin_front is None:
                hold_wait()
            else:
                save_photo('pick', 'item', dict(held_reference_only=held))
                spin(2.0)
            if bin_front is not None:
                if not held:
                    print('빈손 → 수거함 가지 않음, 팔 복귀')
                    go_home(q0)
                    return 9
                return deliver(bin_front, (gx, gy, gz + 0.08), phi, q0)
            if a.keep:
                print('--keep: 든 채 끝냄. 팔을 받칠 준비를 하세요.'); return 0 if held else 9
            arm_to(jg, 2.5, '6/내려놓기', tol=0.25)
            grip_to(GRIP_OPEN_CMD, '놓기')
            arm_to(jp, 2.0, '7/위로', tol=0.25)
            save_photo('place', 'item')
            go_home(q0, '8/시작 자세 복귀')
            save_photo('after', 'item')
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
        t0 = time.monotonic(); best = (float('inf'), time.monotonic())
        while True:
            spin(0.05); check_wheels()
            p1 = tf_pt('link1', 'odom', (fx, fy, 0.0))
            remain = p1[0] - a.bin_front_x
            if remain <= 0.005 or time.monotonic() - t0 > 30:
                break
            if remain < best[0] - 0.003:
                best = (remain, time.monotonic())
            elif time.monotonic() - best[1] > 2.0:
                print(f'[수거함] 2초 동안 안 다가감 → Pi 앞 .30 m 안전 정지로 보임(앞 {front():.2f} m). 이 자리에서 팔로 넣기', flush=True)
                break
            send(min(0.04, 0.6 * remain + 0.01), max(-0.10, min(0.10, 1.5 * math.atan2(p1[1], p1[0]))))
        stop(); spin(0.8)
        p1 = tf_pt('link1', 'odom', (fx, fy, 0.0))
        cx, cy, cz = carry_xyz
        inside = cx - p1[0]
        print(f'[수거함] 앞 끝 link1 x {p1[0]:.3f} y {p1[1]:.3f}, 물품 중심이 앞 끝 안쪽 {inside:.3f} m', flush=True)
        # 4) 물품 중심이 앞 끝 + .08 안에 오도록 팔을 더 뻗음(가능하면)
        if inside < 0.08:
            j = None
            for k in (0.08, 0.07, 0.06, 0.05, 0.04, 0.03):
                want = p1[0] + k
                if want <= cx + 0.005:
                    break
                j = arm_ik.ik_phi(want, p1[1], cz, phi) or arm_ik.ik(want, p1[1], cz)[0]
                if j is not None:
                    print(f'[수거함] 팔을 앞 끝 안쪽 {k:.2f} m(link1 x {want:.3f})까지 뻗음', flush=True)
                    break
            if j is not None:
                arm_to(j, 2.5, '넣기/앞으로 밀기', tol=0.25)
            elif inside < 0.03:
                raise Abort(f'팔을 더 못 뻗고 물품이 앞 끝 안쪽 {inside:.3f} m뿐 → 든 채 정지(사용자 개입)')
        grip_to(GRIP_OPEN_CMD, '넣기/놓기', wait=1.5)
        # 5) 팔을 위로 빼고, 차체 후진, 팔 B 복귀
        arm_to([0.0, q0[1], 0.0, 0.0], 3.0, '넣기/팔 빼기', tol=0.2)
        forward_back(0.25)
        if home_of(q0) == 'B':
            arm_to([q0[0], q0[1], 0.0, 0.0], 3.0, '왼쪽으로', tol=0.2)
        arm_to(q0, 2.5, '시작 자세 복귀', tol=0.15)
        print('[수거함] 넣기 끝. 팔 복귀함', flush=True)
        return 0

    def check_wheels():
        """운반 중: 센서 끊김만 검사(팔은 일부러 움직였으므로 B 대비 검사 안 함)."""
        now = time.monotonic()
        for k, lim in (('odom', .5), ('js', 1.0), ('scan', .6)):
            if now - S['t'].get(k, 0) > lim:
                raise Abort(f'{k} 끊김')

    def rear_gap(dist):
        """차체 뒤 끝에서 dist+.05 m 띠(차체 폭+좌우 .05) 안 라이다 점 중 가장 가까운 거리. 없으면 inf."""
        X, Y = scan_xy()
        m = (X < FOOT[0] - 0.005) & (X > FOOT[0] - dist - 0.05) & (np.abs(Y) < FOOT[3] + 0.05)
        return float((FOOT[0] - X[m]).min()) if m.any() else float('inf')

    def forward_back(dist):
        """후진 dist m. 시작 전과 매 순간 뒤 띠(뒤 끝 ~ dist+.05)에 라이다 점이 있으면 정지(뒤로 가지 않음)."""
        g = rear_gap(dist)
        if g < float('inf'):
            print(f'[후진] 뒤 {g:.2f} m에 물체 → 후진 안 함(제자리에서 팔 복귀)', flush=True); return False
        x0, y0, _ = pose(); t0 = time.monotonic()
        while True:
            spin(0.05); check_wheels()
            x, y, _ = pose()
            done = math.hypot(x - x0, y - y0)
            if done >= dist or time.monotonic() - t0 > dist / 0.04 + 3:
                break
            g = rear_gap(dist - done)
            if g < float('inf'):
                stop(); print(f'[후진] {done:.2f} m 간 뒤 뒤 {g:.2f} m에 물체 → 멈춤', flush=True); break
            send(-0.04, 0.0)
        stop(); spin(0.5)
        return True

    def search(kind):
        """제자리 회전·전진하며 kind(item/bin) 찾기 → res 또는 None."""
        if not a.step_search:
            return search_cont(kind)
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
            print('--bin(수거함 운반·넣기)은 Lv3 보류(B1 운반 높이·라이다, B2 운영자 확인, B3 운반 조건 반영 전) → 실행 안 함'); return 7
        if a.turn is not None:
            got = rotate(a.turn)
            print(f'회전 끝: {got:.1f}° (명령 {a.turn:+.0f}°)'); return 0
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
            bres = search('bin') if a.step_search else search_cont('bin')
            if bres is None:
                print('수거함 못 찾음'); return 3
            bf = bin_from(bres)
            if bf is None:
                print('수거함 위치 계산 실패'); return 3
            print(f'수거함 중심 odom ({bf[2][0]:.3f},{bf[2][1]:.3f}), 앞 끝 ({bf[0][0]:.3f},{bf[0][1]:.3f}) 기억', flush=True)
            ires = search('item') if a.step_search else search_cont('item')
            if ires is None:
                print('물품 못 찾음'); return 3
            return pick(ires, bin_front=bf)
        if not a.step_search:
            res = search_cont('item')
            if res is None:
                print('못 찾음'); return 3
            rc = 0
            if a.pick:
                return pick(res)
            if a.approach:
                return approach(res)
            return 0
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
