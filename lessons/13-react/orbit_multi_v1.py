#!/usr/bin/env python3
"""여러 시점 촬영 v1 (Pi에서 실행) — orbit_simple_v2.py(7b324940)를 그대로 복사해 원주 목표만 바꾼 판. v2는 그대로 둔다.

물품은 바닥에 둔 채 차체만 움직여 시점을 바꾼다(팔 명령 0 — 카메라는 팔에 고정, 팔 자세 변경은 별도 승인 대상).
  - 거리: 시작 반경 r0에서 바깥으로만 --r-step만큼 나선으로 넓힘(가까울수록 위에서 내려다봄, 멀수록 옆에서 봄).
  - 화면 위치: 방위를 phi0 ± --sweep-deg로 사인파처럼 흔듦(바퀴당 --sweep-cycles번) → 물품이 화면 왼쪽·가운데·오른쪽에 옴.
  - 바퀴 수 --laps(기본 2). 저장 폴더 이름에 _multi_가 붙어 원주 v2 자료와 구분됨.
  - 시작 전 검사 추가: 끝 반경 ≤ --r-max, 반경·방위 끝값 4조합에서 물품 바닥·윗면 예상 화면 위치가 여백 안이고 바닥이 그리퍼 영역 밖,
    시작 띠 검사는 시작 반경 안쪽 ~ 끝 반경 바깥쪽 전체.
v2에서 온 설명:

고친 것(근거 artifacts/orbit_real_v1, ORBIT_SIMPLE_V2.md):
  1) ROI를 손으로 안 정해도 됨: 바닥에서 솟은 물품 크기 덩어리가 정확히 1개면 그것이 대상(--roi auto, 기본).
  2) 도는 동안 약 1초마다 깊이로 대상 위치를 다시 재 odom 어긋남을 보정(실물: odom보다 11% 덜 돌아 114°에서 화면 150 px 밀림).
     10초 넘게 대상을 못 보면 정지(target_lost).
  3) 사진은 메모리(/dev/shm)에 저장: SD 쓰기가 6.8초 멈출 때 모터 제어 루프도 4.3초 멈춰 중단됐다. 끝나면 PC로 복사해야 남는다.
  4) 제자리 맞춤: 8° 안이면 바로 출발, 회전 최소 .12 rad/s, 20초 안에 안 되면 정지(실물: .057에서 바퀴가 안 돌아 3분 멈춤).
그대로인 것: 팔 명령 0, 바퀴는 /robot_task twist만(Pi lease 0.6 s), 띠 검사·센서 신선도·팔 처짐·거리 오차·앞 장애물 정지, Ctrl+C.

예:
  python3 orbit_simple_v2.py --item chocoemong190_choco --orientation standing --dry
  python3 orbit_simple_v2.py --item chocoemong190_choco --orientation standing
"""
import argparse
import json
import math
import os
import queue
import shutil
import sys
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from orbit_simple_ctl import (LapTracker, align_cmd, orbit_cmd, pi_front, pi_speed_factor, pose_mat,  # noqa: E402
                              predict_after_align, project, push_to_center, ring_ahead, ring_hits, target_polar, wrap,
                              ring_band, cells_of, persistent_cells, repeated)

from orbit_auto_roi import combine, find_roi, grip_box  # noqa: E402
import camera_scale as CS  # noqa: E402  Lv3 CAMERA-640x360-01 C2

ALIGN_TOL, ALIGN_MIN, ALIGN_LIMIT_S = math.radians(8), 0.12, 20.0
TRACK_PERIOD, TRACK_GATE, TRACK_GAIN, TRACK_STEP, TRACK_LOST_S = 1.0, 0.10, 0.5, 0.03, 10.0
MB_PER_FRAME = 1.7       # 압축 안 함(Pi 부담 줄이기): 컬러 .92 + 깊이 .62 + 여유


def corrected_target(target, seen, gate=TRACK_GATE, gain=TRACK_GAIN, step=TRACK_STEP):
    """지금 대상 위치와 새로 잰 위치 → (고친 위치, 받아들였나). gate보다 멀면 다른 물체로 보고 안 씀."""
    dx, dy = seen[0] - target[0], seen[1] - target[1]
    e = math.hypot(dx, dy)
    if e > gate:
        return tuple(target), False
    k = min(gain, step / e) if e > 1e-9 else 0.0
    return (target[0] + k * dx, target[1] + k * dy), True


def close_gaps(gap, last, now):
    """측정이 끝나는 시점까지 안 온 시간도 간격에 넣는다(끊긴 뒤 안 돌아온 센서가 통과로 보이지 않게)."""
    return {k: max(v, now - last[k]) for k, v in gap.items()}


STILL_LOST_S = 1.0


def still_lost(last, now, limit=STILL_LOST_S):
    """정지 시험 중 limit 넘게 안 온 센서 이름·시간(없으면 None)."""
    bad = {k: now - t for k, t in last.items() if now - t > limit}
    return ', '.join(f'{k} {v:.2f} s' for k, v in sorted(bad.items())) or None


def arm_alarm(reason):
    """팔 유지가 의심되는 끝이면 화면에 크게 보일 글(아니면 None)."""
    if not (reason.startswith('arm_moved') or reason.startswith('sensor_lost') or reason.startswith('sensor_stale')):
        return None
    return ('\a\033[1;41;97m\n' + '!' * 60 + '\n  팔이 떨어질 수 있습니다 — 지금 손으로 팔을 아래에서 받치세요\n'
            f'  이유: {reason}\n' + '!' * 60 + '\033[0m')


class Tracker:
    """대상 다시 재기는 별도 스레드(제어 루프를 막지 않음). 한 번에 한 장만."""

    def __init__(self, K, radius):
        self.K, self.radius, self.busy, self.result = K, radius, False, None

    def submit(self, depth, T, base_xy):
        if self.busy:
            return
        self.busy = True
        threading.Thread(target=self.run, args=(depth, T, base_xy), daemon=True).start()

    def run(self, depth, T, base_xy):
        try:
            f = find_roi(depth, self.K, T, base_xy)
            if f['ok']:
                self.result = push_to_center(f['candidates'][0]['xy'], (T[0][3], T[1][3]), self.radius * 2 / math.pi)
        except Exception as e:
            print('대상 다시 재기 오류:', repr(e))
        finally:
            self.busy = False

    def take(self):
        r, self.result = self.result, None
        return r


WZ_MAX = 0.15                      # Lv3: 회전 상한(원주 .15와 같음; align_cmd 기본 상한도 .15)


def spiral_ref(progress, r0, r_step, laps, phi0, sweep, cycles):
    """진행 각(rad, 양수) → (목표 반경, 목표 방위). 반경은 끝까지 선형으로 넓힘, 방위는 phi0 ± sweep 사인파."""
    frac = min(1.0, progress / max(1e-6, laps * 2 * math.pi))
    return r0 + r_step * frac, phi0 + sweep * math.sin(cycles * progress)


def default_margin_px(K, W, H, c=40):
    """--margin-px 기본 40(640×480 화소) → 현재 camera_info 길이(C2). 거부 시 CameraScaleError."""
    return CS.length(c, K, W, H)


def view_extremes(T_cam, T_base, K, r_lo, r_hi, phi0, sweep, top_z, W, H, m, offset=(0.0, 0.0)):
    """반경·방위 끝값 4조합에서 물품 바닥(z=0)·윗면(z=top_z) 예상 화면 위치 검사 → 문제 목록(비면 통과).
    offset = 시작 때 실제로 본 화면 위치 − 같은 자세 계산값(px). 12-07 실물은 TF 기울기 등으로 계산이 약 75 px 위로 나옴.
    팔이 고정이라 멀어지면 세운 물품 윗면이 화면 위로 나간다. 보정 뒤 12-07 실물 상자와 오차: 윗면 ≤32 px, 바닥 ≤37 px(투명 59)."""
    bad = []
    top_m, gbox = CS.length(30, K, W, H), grip_box(K, W, H)   # C2: 640×480 화소 상수 → 현재 화면(거부 시 예외)
    for d in (r_lo, r_hi):
        for ph in (phi0 - sweep, phi0 + sweep):
            lo = predict_after_align(T_cam, T_base, K, d, ph, 0.0)
            hi = predict_after_align(T_cam, T_base, K, d, ph, top_z)
            lo = None if lo is None else (lo[0] + offset[0], lo[1] + offset[1])
            hi = None if hi is None else (hi[0] + offset[0], hi[1] + offset[1])
            tag = f'반경 {d:.2f} 방위 {math.degrees(ph):.0f}°'
            if lo is None or hi is None:
                bad.append(tag + ' 카메라 뒤')
                continue
            if not (m <= lo[0] <= W - m and m <= lo[1] <= H - m and m <= hi[0] <= W - m and top_m <= hi[1]):   # 윗면은 화면 안 30 px(보정 뒤 실물 오차 최대 32 px)
                bad.append(f'{tag} 바닥 ({lo[0]:.0f},{lo[1]:.0f}) 윗면 ({hi[0]:.0f},{hi[1]:.0f}) 여백 밖')
            elif gbox[0] <= lo[0] <= gbox[2] and gbox[1] <= lo[1] <= gbox[3]:
                bad.append(f'{tag} 바닥 ({lo[0]:.0f},{lo[1]:.0f}) 그리퍼 영역')
    return bad


def tf_to_mat(t):
    q, p = t.transform.rotation, t.transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), p.x],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w), p.y],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y), p.z],
            [0, 0, 0, 1]]


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def stamp_s(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def img_array(msg):
    if msg.encoding in ('rgb8', 'bgr8'):
        a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        return a if msg.encoding == 'rgb8' else a[..., ::-1].copy()
    if msg.encoding in ('16UC1', 'mono16'):
        return np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width]
    raise ValueError('지원 안 하는 인코딩 ' + msg.encoding)


def roi_object_points(depth, roi, K, T_cam_to_odom, floor_z=0.02, lo=150, hi=1500, stride=2):
    """ROI 안 깊이 점을 odom으로 옮겨 바닥보다 floor_z 넘게 높은 점(=물품)만 → (N×3 odom 점, 픽셀 u, v 평균) 또는 None.
    ROI에 바닥이 섞여도 높이로 걸러 낸다(깊이 중앙값만 쓰면 바닥이 많을 때 바닥을 대상으로 잡음)."""
    x, y, w, h = roi
    d = depth[y:y + h:stride, x:x + w:stride].astype(np.float32)
    vv, uu = np.mgrid[y:y + h:stride, x:x + w:stride]
    ok = (d > lo) & (d < hi)
    if ok.sum() < 30:
        return None
    z = d[ok] / 1000.0
    u, v = uu[ok].astype(np.float64), vv[ok].astype(np.float64)
    pc = np.stack([(u - K[2]) * z / K[0], (v - K[5]) * z / K[4], z, np.ones_like(z)])
    po = (np.asarray(T_cam_to_odom, float) @ pc)[:3].T
    obj = po[:, 2] > floor_z
    if obj.sum() < 30:
        return None
    return po[obj], float(u[obj].mean()), float(v[obj].mean())


class Saver:
    """저장은 별도 스레드(제어 루프를 막지 않음). 밀리면 그 프레임 버림."""

    def __init__(self, root):
        from PIL import Image
        self.Image = Image
        self.root = root
        (root / 'rgb').mkdir(parents=True, exist_ok=True)
        (root / 'depth').mkdir(parents=True, exist_ok=True)
        self.q = queue.Queue(maxsize=4)
        self.saved = self.dropped = 0
        self.error = None
        self.meta = open(root / 'frames.jsonl', 'a')
        self.th = threading.Thread(target=self.run, daemon=True)
        self.th.start()

    def put(self, idx, rgb, depth, meta):
        try:
            self.q.put_nowait((idx, rgb, depth, meta))
        except queue.Full:
            self.dropped += 1

    def run(self):
        while True:
            item = self.q.get()
            if item is None:
                break
            idx, rgb, depth, meta = item
            try:
                self.Image.fromarray(rgb).save(self.root / 'rgb' / f'{idx:06d}.png', compress_level=0)
                self.Image.fromarray(depth.astype(np.uint16)).save(self.root / 'depth' / f'{idx:06d}.png', compress_level=0)
                self.meta.write(json.dumps(meta) + '\n')
                self.meta.flush()
                self.saved += 1
            except Exception as e:      # 디스크 문제 등: 기록만, 주행은 메인 루프가 판단
                self.error = repr(e)

    def close(self):
        self.q.put(None)
        self.th.join(timeout=30)
        self.meta.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--item', required=True)
    ap.add_argument('--orientation', required=True, help='standing | lying 등')
    ap.add_argument('--roi', default='auto', help="auto(기본) 또는 x,y,w,h (컬러 영상 픽셀)")
    ap.add_argument('--out', default='/dev/shm/orbit_runs', help='메모리 저장(전원 끄면 사라짐) — 끝나면 PC로 복사')
    ap.add_argument('--v', type=float, default=0.04, help='전진 m/s (상한 0.04)')
    ap.add_argument('--laps', type=float, default=2.0)
    ap.add_argument('--r-step', type=float, default=0.10, help='끝 반경 = 시작 반경 + 이 값(m, 0~0.30, 바깥으로만)')
    ap.add_argument('--sweep-deg', type=float, default=8.0, help='방위 흔들기 진폭(°, 0~12)')
    ap.add_argument('--sweep-cycles', type=float, default=3.0, help='바퀴당 흔들기 횟수')
    ap.add_argument('--hz', type=float, default=5.0, help='저장 Hz')
    ap.add_argument('--side', choices=['auto', 'left', 'right'], default='auto', help='대상이 차체 어느 쪽인가')
    ap.add_argument('--r-min', type=float, default=0.35, help='제자리 맞춤 때 뒤 모서리(반경 0.26 m)+물품 여유')
    ap.add_argument('--r-max', type=float, default=0.90)
    ap.add_argument('--r-tol', type=float, default=0.10, help='거리 오차 이보다 크면 정지')
    ap.add_argument('--arm-tol', type=float, default=0.05, help='팔 관절이 시작보다 이만큼 바뀌면 정지(rad)')
    ap.add_argument('--front-stop', type=float, default=0.32, help='앞(±20°) 이 거리 안이면 멈춰 기다림 (Pi 정지 0.30보다 조금 크게)')
    ap.add_argument('--obj-radius', type=float, default=0.025, help='깊이가 잰 앞 표면 → 물품 중심축까지(m). 콜라·포켓볼 .026, 초코에몽 약 .02')
    ap.add_argument('--ring-pad', type=float, default=0.05,
                    help='원주 띠 여유(m). 띠 = 대상 기준 [r−(.16+pad), hypot(.205, r+.16)+pad] (차체 반폭·바깥 뒤 모서리)')
    ap.add_argument('--floor-z', type=float, default=0.02, help='odom 높이 이보다 높은 ROI 점만 물품으로 봄(m)')
    ap.add_argument('--margin-px', type=int, default=None, help='정렬 뒤 예상 화면 위치가 가장자리에서 이만큼 안이어야 시작'
                    '(기본: 640×480 기준 40 px를 camera_info로 옮긴 값, C2)')
    ap.add_argument('--dry', action='store_true', help='움직이지 않고 대상 위치·계획만 출력')
    ap.add_argument('--still', type=float, default=0.0, metavar='초',
                    help='바퀴 명령을 하나도 안 보내고 같은 저장·찾기 부하만 이 시간만큼 걸어 센서 끊김을 잼')
    ap.add_argument('--odom-frame', default='odom')
    ap.add_argument('--base-frame', default='base_footprint')
    a = ap.parse_args()
    a.v = min(abs(a.v), 0.04)          # Lv3: 원주와 같은 상한 .04 m/s, 회전 .15 rad/s
    a.r_step = min(max(a.r_step, 0.0), 0.30)
    a.sweep_deg = min(max(a.sweep_deg, 0.0), 12.0)
    roi = None if a.roi == 'auto' else tuple(int(v) for v in a.roi.split(','))

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from rclpy.duration import Duration
    from std_msgs.msg import String
    from sensor_msgs.msg import Image, CameraInfo, JointState, LaserScan
    from nav_msgs.msg import Odometry
    import tf2_ros

    import signal
    signal.signal(signal.SIGINT, signal.default_int_handler)   # 무시 상태로 상속돼도(백그라운드 실행 등) Ctrl+C → KeyboardInterrupt
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # Ctrl+C에도 context가 살아 있어야 정지 송신·기록 마무리 가능(Lv3 C4)
    node = Node('orbit_multi_v1')
    buf = tf2_ros.Buffer(cache_time=Duration(seconds=10))
    tf2_ros.TransformListener(buf, node)
    pub = node.create_publisher(String, '/robot_task', 10)
    S = dict(color=deque(maxlen=8), depth=deque(maxlen=8), info=None, odom=None, odom_t=0.0,
             js=None, js_t=0.0, js_n=0, scan=None, scan_t=0.0, scan_n=0)

    def on_color(m):
        S['color'].append(m)

    def on_depth(m):
        S['depth'].append(m)

    def on_info(m):
        S['info'] = m

    gap = dict(odom=0.0, js=0.0, scan=0.0)      # 측정 구간에서 가장 길었던 수신 간격(s)

    def got(k):
        t = time.monotonic()
        gap[k] = max(gap[k], t - S[k + '_t']) if S[k + '_t'] else 0.0
        S[k + '_t'] = t

    def on_odom(m):
        S['odom'] = m
        got('odom')

    def on_js(m):
        S['js'] = m
        got('js')
        S['js_n'] += 1

    def on_scan(m):
        S['scan'] = m
        got('scan')
        S['scan_n'] += 1

    node.create_subscription(Image, '/camera/color/image_raw', on_color, qos_profile_sensor_data)
    node.create_subscription(Image, '/camera/aligned_depth_to_color/image_raw', on_depth, qos_profile_sensor_data)
    node.create_subscription(CameraInfo, '/camera/color/camera_info', on_info, qos_profile_sensor_data)
    node.create_subscription(Odometry, '/odom', on_odom, qos_profile_sensor_data)
    node.create_subscription(JointState, '/joint_states', on_js, qos_profile_sensor_data)
    node.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)

    def spin(sec):
        """sec 동안 콜백 처리(최소 한 번은 처리 — spin(0)도 콜백을 돌린다)."""
        end = time.monotonic() + sec
        while True:
            rclpy.spin_once(node, timeout_sec=min(0.02, max(0.0, end - time.monotonic())))
            if time.monotonic() >= end:
                break

    def send(vx, wz):
        if a.still:          # 정지 부하 시험: 아무 명령도 안 보냄
            return
        d = {'action': 'twist', 'vx': round(vx, 4), 'wz': round(wz, 4), 'source': 'orbit_simple'} \
            if (vx or wz) else {'action': 'stop', 'value': 0, 'source': 'orbit_simple'}
        pub.publish(String(data=json.dumps(d)))

    def pose():
        o = S['odom'].pose.pose
        return (o.position.x, o.position.y, yaw_of(o.orientation))

    def arm_joints():
        js = S['js']
        m = dict(zip(js.name, js.position))
        return [m.get(f'joint{i}') for i in range(1, 5)] + [m.get('gripper_left_joint')]

    def synced_pair():
        """가장 최근 컬러와 시각이 0.05 s 안인 깊이 짝. 없으면 None(그 프레임 건너뜀)."""
        if not S['color'] or not S['depth']:
            return None
        c = S['color'][-1]
        best = min(S['depth'], key=lambda d: abs(stamp_s(d) - stamp_s(c)))
        return (c, best) if abs(stamp_s(best) - stamp_s(c)) <= 0.05 else None

    def front():
        """Pi pi_exec_cont와 같은 앞 거리(±20°, 0.22 m 이하 무시, 3번째 최소)."""
        s = S['scan']
        return pi_front(s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max)

    def scan_points_odom():
        """라이다 점(0.22 m 이하 = 자기 몸 무시, Pi와 같음) → odom (x, y) 목록."""
        sc = S['scan']
        T = lookup(sc.header.frame_id)
        r = np.asarray(sc.ranges, np.float64)
        ang = sc.angle_min + np.arange(len(r)) * sc.angle_increment
        ok = np.isfinite(r) & (r > max(sc.range_min, 0.22)) & (r <= sc.range_max)
        px, py = r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])
        X = T[0][0] * px + T[0][1] * py + T[0][3]
        Y = T[1][0] * px + T[1][1] * py + T[1][3]
        return list(zip(X.tolist(), Y.tolist()))

    def lookup(frame):
        return tf_to_mat(buf.lookup_transform(a.odom_frame, frame, Time(), timeout=Duration(seconds=0.3)))

    # ---- 1. 센서 대기
    t0 = time.monotonic()
    while time.monotonic() - t0 < 15:
        spin(0.2)
        if S['color'] and S['depth'] and S['info'] and S['odom'] and S['js'] and S['scan']:
            break
    else:
        miss = [k for k in ('color', 'depth', 'info', 'odom', 'js', 'scan') if not S[k]]
        print('센서 없음:', miss, '— 촬영 launch(start_capture.sh)가 떠 있는지 확인')
        return 2
    cam_frame = S['color'][-1].header.frame_id
    n0, t0js = S['js_n'], time.monotonic()
    spin(1.0)
    js_hz = (S['js_n'] - n0) / max(1e-3, time.monotonic() - t0js)
    js_stale = 0.5 if js_hz >= 10 else 1.0       # Lv3 C1: 드라이버 죽음·USB 재연결로 /joint_states가 끊기면 정지
    print(f'joint_states {js_hz:.1f} Hz → {js_stale} s 넘게 안 오면 정지')
    print(f'센서 준비: 카메라 {cam_frame} {S["color"][-1].width}x{S["color"][-1].height}, 깊이 {S["depth"][-1].encoding}')

    def stamped_tf(msg):
        """그 영상 시각의 카메라→odom(도는 중 지연 오차를 없앰)."""
        return tf_to_mat(buf.lookup_transform(a.odom_frame, cam_frame, Time.from_msg(msg.header.stamp)))

    # ---- 2a. ROI 자동 찾기(정지 상태 10장, 8장 이상이 같은 하나를 가리켜야 함)
    auto = []
    if roi is None:
        t_auto, last_stamp = time.monotonic(), None
        while len(auto) < 10 and time.monotonic() - t_auto < 15:
            spin(0.1)
            pr = synced_pair()
            if pr is None or stamp_s(pr[1]) == last_stamp:
                continue
            last_stamp = stamp_s(pr[1])
            try:
                T = lookup(cam_frame)
            except Exception as e:
                print('TF 대기:', e)
                continue
            f = find_roi(img_array(pr[1]), S['info'].k, T, pose()[:2])
            f['cam_xy'] = (T[0][3], T[1][3])
            auto.append(f)
        roi, why = combine(auto) if len(auto) == 10 else (None, f'영상·깊이 짝 {len(auto)}장뿐')
        if roi is None:
            print('대상 자동 찾기 실패:', why)
            for c in (auto[-1]['candidates'] + auto[-1]['rejected'] if auto else [])[:6]:
                print('  본 덩어리:', {k: c[k] for k in ('roi', 'top', 'width', 'dist', 'why') if k in c})
            print('물품 하나만 화면에 두거나 --roi x,y,w,h로 지정')
            return 2
        g = [f['candidates'][0] for f in auto if f['ok']]
        print(f'대상 자동 찾기: ROI {roi}, {why}, 높이 {np.median([c["top"] for c in g]) * 100:.1f} cm, '
              f'너비 {np.median([c["width"] for c in g]) * 100:.1f} cm — 놓은 물품 크기와 다르면 실행하지 말 것')

    # ---- 2. 대상 위치(정지 상태에서 여러 장 중앙값)
    pts = []
    for f in (x for x in auto if x['ok']):      # 자동이면 바닥 평면 기준으로 잰 점을 그대로 씀
        c = f['candidates'][0]
        (cx, cy), (kx, ky) = c['xy'], f['cam_xy']
        pts.append((cx, cy, c['z'], c['roi'][0] + c['roi'][2] / 2, c['roi'][1] + c['roi'][3] / 2,
                    math.hypot(cx - kx, cy - ky), kx, ky, c['px']))
    for _ in range(0 if auto else 40):
        spin(0.1)
        pr = synced_pair()
        if pr is None:
            continue
        c, d = pr
        try:
            T = tf_to_mat(buf.lookup_transform(a.odom_frame, cam_frame, Time(), timeout=Duration(seconds=0.3)))
        except Exception as e:
            print('TF 대기:', e)
            continue
        hit = roi_object_points(img_array(d), roi, S['info'].k, T, a.floor_z)
        if hit is None:
            continue
        po, u, v = hit
        cx, cy = float(np.median(po[:, 0])), float(np.median(po[:, 1]))
        zc = float(np.hypot(cx - T[0][3], cy - T[1][3]))    # 카메라→대상 수평 거리
        pts.append((cx, cy, float(np.median(po[:, 2])), u, v, zc, T[0][3], T[1][3], len(po)))
        if len(pts) >= 10:
            break
    if len(pts) < 5:
        print(f'ROI {roi} 안에서 바닥보다 {a.floor_z * 100:.0f} cm 넘게 높은 점을 못 찾음({len(pts)}회) — ROI가 대상을 덮는지, 거리 0.15~1.5 m인지 확인')
        return 2
    P = np.array(pts)
    surf = (float(np.median(P[:, 0])), float(np.median(P[:, 1])))
    spread = float(np.max(np.hypot(P[:, 0] - surf[0], P[:, 1] - surf[1])))
    # 보이는 면 점들의 평균은 원기둥 중심에서 카메라 쪽으로 r·2/π 떨어져 있다 → 그만큼 밀어 중심축
    target = push_to_center(surf, (float(np.median(P[:, 6])), float(np.median(P[:, 7]))), a.obj_radius * 2 / math.pi)
    tz = float(np.median(P[:, 2]))          # 잰 점 높이(odom z) — 화면 예상 위치 계산용
    d0, phi_now = target_polar(pose(), target)
    side = a.side if a.side != 'auto' else ('left' if phi_now >= 0 else 'right')
    phi0 = math.radians(90 if side == 'left' else -90)
    j_start = arm_joints()
    if any(x is None for x in j_start[:4]):
        print('joint_states에 joint1~4가 없음:', S['js'].name)
        return 2
    print(f'대상 odom ({target[0]:.3f},{target[1]:.3f}) 거리 {d0:.3f} m, 방위 {math.degrees(phi_now):+.1f}° '
          f'→ {side}쪽 {"반시계" if side == "left" else "시계"} 원주, 측정 흩어짐 {spread * 100:.1f} cm, '
          f'화면 ({np.median(P[:, 3]):.0f},{np.median(P[:, 4]):.0f}) 카메라 수평거리 {np.median(P[:, 5]):.3f} m, 물품 점 {int(np.median(P[:, 8]))}개, 잰 높이 {tz:.3f} m '
          f'(보이는 면→중심축 {a.obj_radius * 2 / math.pi * 100:.1f} cm 보정)')
    print(f'팔 시작 관절 {[round(x, 3) if x is not None else None for x in j_start]} (이 값에서 {a.arm_tol} rad 넘게 바뀌면 정지)')
    r_end = d0 + a.r_step
    lap_s = 2 * math.pi * (d0 + r_end) / 2 / a.v * a.laps
    print(f'예상: 제자리 맞춤 {abs(math.degrees(wrap(phi_now - phi0))):.0f}° 뒤 {a.laps} 바퀴 약 {lap_s:.0f} s, '
          f'저장 약 {int(lap_s * a.hz)}장')
    if not (a.r_min <= d0 <= a.r_max):
        print(f'거리 {d0:.2f} m가 범위 [{a.r_min},{a.r_max}] 밖 — 대상을 옮기거나 --r-min/--r-max')
        return 2
    if r_end > a.r_max:
        print(f'끝 반경 {r_end:.2f} m가 --r-max {a.r_max} 넘음 — 대상을 더 가까이 두거나 --r-step 줄이기')
        return 2
    print(f'나선: 반경 {d0:.3f} → {r_end:.3f} m ({a.laps} 바퀴), 방위 {"+" if phi0 > 0 else ""}{math.degrees(phi0):.0f}° ± {a.sweep_deg:.0f}° (바퀴당 {a.sweep_cycles:g}번)')
    if spread > 0.03:
        print('대상 측정이 3 cm 넘게 흩어짐 — ROI 안에 다른 물체·배경이 섞였는지 확인')
        return 2
    info0 = S['info']
    W, H = info0.width, info0.height
    try:
        uv = predict_after_align(lookup(cam_frame), pose_mat(*pose()), info0.k, d0, phi0, tz)
    except Exception as e:
        print('TF 없음(카메라→odom):', e)
        return 2
    try:   # C2: camera_info가 없거나 크기와 K가 안 맞으면 시작 안 함(fail-closed)
        m = a.margin_px if a.margin_px is not None else CS.length(40, info0.k, W, H)
        CS.scale(info0.k, W, H)
    except CS.CameraScaleError as e:
        print('camera_info 거부:', e)
        return 2
    if uv is None or not (m <= uv[0] <= W - m and m <= uv[1] <= H - m):
        print(f'정렬 뒤 대상이 화면 밖/가장자리로 예상됨 {None if uv is None else (round(uv[0]), round(uv[1]))} '
              f'(화면 {W}x{H}, 여백 {m}px) — 대상을 차체 옆 약 0.45~0.55 m에 두거나 팔 자세 확인')
        return 2
    T_now, B_now = lookup(cam_frame), pose_mat(*pose())
    uv_calc = predict_after_align(T_now, B_now, info0.k, d0, phi_now, tz)      # 지금 자세에서 계산한 물품 화면 위치
    if uv_calc is None:
        print('지금 자세에서 물품이 카메라 뒤로 계산됨 — TF 확인')
        return 2
    offset = (float(np.median(P[:, 3])) - uv_calc[0], float(np.median(P[:, 4])) - uv_calc[1])   # 실제로 본 위치 − 계산
    top_z = float(np.median([c['top'] for c in g])) if auto else float(np.max(P[:, 2])) * 2
    print(f'화면 계산 보정 ({offset[0]:+.0f},{offset[1]:+.0f}) px, 물품 윗면 높이 {top_z * 100:.1f} cm로 끝값 검사')
    if math.hypot(*offset) > CS.length(150, info0.k, W, H):   # 640×480 기준 150 px(C2)
        print('계산과 실제 화면 위치 차이가 150 px(640×480 기준) 넘음 — TF·카메라 확인 전에는 시작 안 함')
        return 2
    bad = view_extremes(T_now, B_now, info0.k, d0, r_end, phi0, math.radians(a.sweep_deg), top_z, W, H, m, offset)
    if bad:
        print('나선 끝값에서 물품이 화면 밖·그리퍼 뒤로 예상됨:', '; '.join(bad))
        print('--r-step·--sweep-deg를 줄이거나 시작 거리를 바꾸기')
        return 2
    # 원주 띠 검사(Lv3 C2·C3): 스캔 5장 중 3장 이상에 나온 점이 1개라도 있으면 거부(가는 봉은 빔 1~2개만 맞음)
    b_in, b_out = ring_band(d0, a.ring_pad)[0], ring_band(r_end, a.ring_pad)[1]   # 시작 안쪽 ~ 끝 바깥쪽 전체
    scans, last_n = [], -1
    t_scan = time.monotonic()
    try:
        while len(scans) < 5 and time.monotonic() - t_scan < 5.0:
            spin(0.05)
            if S['scan_n'] != last_n:
                last_n = S['scan_n']
                scans.append([(x, y) for _, x, y in ring_hits(scan_points_odom(), target, b_in, b_out)])
    except Exception as e:
        print('TF 없음(라이다→odom):', e)
        return 2
    if len(scans) < 5:
        print(f'라이다 스캔 5장을 5 s 안에 못 받음({len(scans)}장)')
        return 2
    pers = persistent_cells([cells_of(h) for h in scans], 3)
    band_txt = f'원주 띠(대상 기준 {b_in:.2f}~{b_out:.2f} m)'
    if pers:
        degs = sorted({round(math.degrees(math.atan2((j + .5) * .05 - target[1], (i + .5) * .05 - target[0]))) for i, j in pers})
        print(f'{band_txt} 안에 스캔 5장 중 3장 이상 나온 라이다 점 {len(pers)}칸, 대상 기준 각 {degs[:12]}{"…" if len(degs) > 12 else ""}° '
              '(odom 기준, 0°=+x) — 그대로 돌면 차체가 닿음')
        print('시작 거부: 띠 안 물체를 치우거나 대상을 옮기기(이 스크립트에는 띠 검사 끄기가 없음)')
        return 2
    else:
        print(f'{band_txt} 라이다로 비어 있음(단발 점 {sum(len(h) for h in scans)}개는 잡음으로 봄)')
    print(f'작업자 확인: 대상 둘레 {r_end + 0.35:.2f} m 안에 라이다(높이 약 13 cm)보다 낮은 물체가 없는지 눈으로 보고, 원주 내내 Ctrl+C 준비')
    f0 = pi_speed_factor(front())
    print(f'정렬 뒤 화면 예상 위치 ({uv[0]:.0f},{uv[1]:.0f}) / {W}x{H}. 지금 앞 거리 {front():.2f} m (Pi 속도 비율 {f0:.2f})')
    out_root = Path(os.path.expanduser(a.out))
    out_root.mkdir(parents=True, exist_ok=True)
    free_mb, need_mb = shutil.disk_usage(out_root).free / 1e6, (a.still or lap_s) * a.hz * MB_PER_FRAME
    avail_mb = int(next(x for x in open('/proc/meminfo') if x.startswith('MemAvailable')).split()[1]) / 1e3
    room = min(free_mb, avail_mb - 700) if str(out_root.resolve()).startswith('/dev/shm') else free_mb
    print(f'저장 {out_root}: 필요 약 {need_mb:.0f} MB, 쓸 수 있는 공간 {room:.0f} MB')
    if room < need_mb * 1.2:
        print('저장 공간 부족 — 앞서 찍은 것을 PC로 옮긴 뒤 다시')
        return 2
    if a.dry:
        print('--dry: 움직이지 않고 끝')
        return 0

    out = out_root / f'{a.item}_{a.orientation}_multi_{time.strftime("%Y%m%d-%H%M%S")}'
    saver = Saver(out)
    info = S['info']
    (out / 'camera_info.json').write_text(json.dumps(dict(
        frame_id=info.header.frame_id, width=info.width, height=info.height, k=list(info.k), d=list(info.d),
        distortion_model=info.distortion_model)))
    summary = dict(item=a.item, orientation=a.orientation, roi=roi, target_odom=target, r0=d0, side=side,
                   ring_check='lidar+operator',
                   ring_band_pad=a.ring_pad, js_stale_s=js_stale,
                   v=a.v, laps=a.laps, hz=a.hz, arm_start=j_start, mode='multi_v1', r_end=r_end, r_step=a.r_step,
                   sweep_deg=a.sweep_deg, sweep_cycles=a.sweep_cycles, started=time.strftime('%Y-%m-%d %H:%M:%S'))
    reason, idx, phase = 'unknown', 0, 'align'
    trk, target0 = Tracker(info.k, a.obj_radius), target
    t_align = track_ok = time.monotonic()
    track_sent, n_fix, n_far = 0.0, 0, 0
    lap = None
    max_rerr = max_phierr = 0.0
    r_ref, phi_ref = d0, phi0
    blocked_since = None
    last_save = 0.0
    skipped_pairs = 0
    min_factor = 1.0
    ring_seen, prev_ring, ring_block, ahead = -1, set(), False, []
    period = 0.1
    if a.still:
        phase = 'still'
        print(f'정지 부하 시험 {a.still:.0f} s — 바퀴·팔 명령 0')
    spin(0.05)
    gap.update(odom=0.0, js=0.0, scan=0.0)      # 준비 단계 간격은 빼고 여기서부터
    t_loop = time.monotonic()
    try:
        while True:
            tick = time.monotonic()
            spin(0.0)
            now = time.monotonic()
            if phase == 'still' and now - t_loop >= a.still:
                reason = 'still_done'
                break
            lost = still_lost({k: S[k + '_t'] for k in gap}, now) if phase == 'still' else None
            if lost:
                reason = f'sensor_lost({lost})'      # 정지 시험도 1 s 넘게 끊기면 바로 끝냄
                break
            if phase != 'still' and (now - S['odom_t'] > 0.5 or now - S['scan_t'] > 0.5 or now - S['js_t'] > js_stale):
                reason = (f'sensor_stale(odom {now - S["odom_t"]:.2f} s, scan {now - S["scan_t"]:.2f} s, '
                          f'joint_states {now - S["js_t"]:.2f} s)')
                break
            js = arm_joints()
            dev = max((abs(x - y) for x, y in zip(js[:4], j_start[:4]) if x is not None and y is not None), default=9.9)
            if dev > a.arm_tol:
                reason = f'arm_moved({dev:.3f} rad) — 처짐·토크 상실 의심'
                break
            p = pose()
            # 대상 다시 재기: odom이 어긋난 만큼 대상 위치를 고침(물품은 안 움직임)
            if phase in ('orbit', 'still'):
                seen = trk.take()
                if seen is not None and phase == 'still':
                    n_fix, track_ok = n_fix + 1, now              # 정지 중에는 잰 횟수만 셈
                elif seen is not None:
                    lap.update(p, target)             # 지난 주기 이후 움직인 각을 옛 위치 기준으로 먼저 셈
                    target, took = corrected_target(target, seen)
                    if took:
                        n_fix, track_ok = n_fix + 1, now
                        lap.prev = math.atan2(p[1] - target[1], p[0] - target[0])   # 고친 만큼을 진행각으로 세지 않음
                    else:
                        n_far += 1
                if phase == 'orbit' and now - track_ok > TRACK_LOST_S:
                    reason = f'target_lost({TRACK_LOST_S:.0f} s 동안 카메라로 대상을 못 잼)'
                    break
                if now - track_sent >= TRACK_PERIOD and not trk.busy:
                    for dmsg in reversed(list(S['depth'])):       # 최신부터, 그 시각 TF가 있는 깊이 한 장
                        if node.get_clock().now().nanoseconds * 1e-9 - stamp_s(dmsg) > 1.0:
                            break
                        try:
                            Tt = stamped_tf(dmsg)
                        except Exception:
                            continue
                        trk.submit(img_array(dmsg), Tt, p[:2])
                        track_sent = now
                        break
            d, phi = target_polar(p, target)
            if phase == 'still':
                pass
            elif phase == 'align':
                wz, done = align_cmd(phi, phi0, wz_min=ALIGN_MIN, tol=ALIGN_TOL)
                if not done and now - t_align > ALIGN_LIMIT_S:
                    reason = f'align_timeout({math.degrees(wrap(phi - phi0)):+.1f}° 남음)'
                    break
                if done:
                    phase = 'orbit'
                    track_ok = now
                    lap = LapTracker(p, target)
                    r0 = d          # 회전만 했으니 거리 그대로
                    print(f'방위 맞춤 끝({math.degrees(phi):+.1f}°) → 원주 시작, 반경 {r0:.3f} m')
                    send(0.0, 0.0)
                    continue
                send(0.0, wz)
            else:
                total = lap.update(p, target)
                r_ref, phi_ref = spiral_ref(abs(total), r0, a.r_step, a.laps, phi0, math.radians(a.sweep_deg), a.sweep_cycles)
                rerr = d - r_ref
                max_rerr = max(max_rerr, abs(rerr))
                max_phierr = max(max_phierr, abs(wrap(phi - phi_ref)))
                if abs(rerr) > a.r_tol:
                    reason = f'radius_error({rerr:+.3f} m)'
                    break
                if abs(total) >= a.laps * 2 * math.pi:
                    reason = 'lap_complete'
                    break
                fr = front()
                if S['scan_n'] != ring_seen:       # 새 스캔마다: 띠(현재 거리 d 중심) 앞 60° 점, 직전 스캔과 겹치면(연속 2장) 막힘
                    ring_seen = S['scan_n']
                    ahead = ring_ahead(ring_hits(scan_points_odom(), target, *ring_band(d, a.ring_pad)),
                                       math.atan2(p[1] - target[1], p[0] - target[0]), 1 if side == 'left' else -1)
                    cur = cells_of([(x, y) for _, x, y in ahead])
                    ring_block = bool(repeated(prev_ring, cur))
                    prev_ring = cur
                n_ring = len(prev_ring)
                near = min((o for o, _, _ in ahead), default=None)
                held = blocked_since is not None and (n_ring > 0 or fr < a.front_stop + 0.03)   # 다시 갈 땐 완전히 비어야(떨림 방지)
                if fr < a.front_stop or ring_block or held:
                    if blocked_since is None:
                        print(f'  대기: 앞 {fr:.2f} m, 원주 앞 60° 띠 점 {n_ring}칸(연속 2장)'
                              + (f'(가장 가까운 {math.degrees(near):.0f}° 앞)' if near is not None else ''))
                    send(0.0, 0.0)
                    blocked_since = blocked_since or now
                    if now - blocked_since > 10:
                        reason = f'obstacle(앞 {fr:.2f} m, 띠 {n_ring}칸, 10 s)'
                        break
                else:
                    blocked_since = None
                    f = pi_speed_factor(fr)
                    vx, wz = orbit_cmd(d, phi, r_ref, phi_ref, a.v * f, wz_max=WZ_MAX)   # 나선 목표(반경·방위가 천천히 바뀜)
                    send(a.v, wz)                                  # Pi가 vx를 v·f로 줄임(같은 비율)
                    min_factor = min(min_factor, f)
            # 저장
            if now - last_save >= 1.0 / a.hz:
                pr = synced_pair()
                if pr is None:
                    skipped_pairs += 1
                else:
                    c, dm = pr
                    last_save = now
                    try:
                        tfc = tf_to_mat(buf.lookup_transform(a.odom_frame, cam_frame, Time()))
                        uvp = project(tfc, info.k, (target[0], target[1], tz))
                    except Exception:
                        tfc = uvp = None
                    meta = dict(i=idx, t_color=stamp_s(c), t_depth=stamp_s(dm), phase=phase,
                                odom=[round(x, 5) for x in p], d=round(d, 4), phi=round(phi, 4),
                                lap_rad=round(lap.total, 4) if lap else 0.0, joints=js,
                                r_ref=round(r_ref, 4), phi_ref=round(phi_ref, 4),
                                cam_to_odom=tfc, target_odom=target, target_z=tz,
                                target_uv=None if uvp is None else [round(uvp[0], 1), round(uvp[1], 1)])
                    saver.put(idx, img_array(c), img_array(dm), meta)
                    idx += 1
            if saver.error:
                reason = 'save_error: ' + saver.error
                break
            if lap and now - S.get('print_t', 0) >= 5.0:
                S['print_t'] = now
                print(f'  {math.degrees(lap.total):6.1f}° / {360 * a.laps:.0f}°  반경 {d:.3f} (목표 {r_ref:.3f}, 오차 {d - r_ref:+.3f})  '
                      f'저장 {saver.saved} 버림 {saver.dropped} 대상 보정 {n_fix}회')
            spin(max(0.0, period - (time.monotonic() - tick)))   # 남는 시간에 콜백 처리(odom·scan·영상 갱신)
    except KeyboardInterrupt:
        reason = 'ctrl_c'
    except Exception as e:          # 예상 못 한 오류도 정지·저장 마무리는 한다
        reason = 'error: ' + repr(e)
    finally:
        gap.update(close_gaps(gap, {k: S[k + '_t'] for k in gap}, time.monotonic()))
        if arm_alarm(reason):
            print(arm_alarm(reason), flush=True)
        for _ in range(5):
            try:
                send(0.0, 0.0)
            except Exception as e:      # 송신 실패해도 Pi twist lease 0.6 s로 정지 — 기록은 계속 남김
                summary['stop_send_error'] = repr(e)
            time.sleep(0.05)
        saver.close()
        summary.update(reason=reason, frames_saved=saver.saved, frames_dropped_queue=saver.dropped,
                       pairs_skipped=skipped_pairs, lap_deg=round(math.degrees(lap.total), 1) if lap else 0.0,
                       version='multi_v1', still_s=a.still, max_gap_s={k: round(v, 3) for k, v in gap.items()}, target_fixes=n_fix, target_fixes_rejected=n_far, target_odom_end=target,
                       target_shift_m=round(math.hypot(target[0] - target0[0], target[1] - target0[1]), 3),
                       max_radius_err_m=round(max_rerr, 4), max_bearing_err_deg=round(math.degrees(max_phierr), 2),
                       min_pi_speed_factor=round(min_factor, 2), target_z=tz, obj_radius=a.obj_radius,
                       ended=time.strftime('%Y-%m-%d %H:%M:%S'))
        (out / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=1))
        print(f'가장 긴 수신 간격: odom {gap["odom"]:.2f} s, joint_states {gap["js"]:.2f} s, 라이다 {gap["scan"]:.2f} s')
        print(f'끝: {reason}, {summary["lap_deg"]}°, 저장 {saver.saved}장 → {out}')
        if str(out).startswith('/dev/shm'):
            print('메모리에 있음 — 전원 끄기 전에 PC에서 복사: '
                  f'scp -r pa23@pa23.local:{out} ~/waffle-mpx-lyrical/artifacts/orbit_real_v1/')
        node.destroy_node()
        rclpy.shutdown()
    return 0 if reason in ('lap_complete', 'still_done') else 1


if __name__ == '__main__':
    rc = 1
    try:
        rc = main()
    finally:
        try:
            import rclpy
            rclpy.try_shutdown()
        except Exception:
            pass
    sys.exit(rc)
