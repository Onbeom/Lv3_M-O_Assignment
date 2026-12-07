#!/usr/bin/env python3
"""단순 원주 촬영 (Pi에서 실행) — 대상 둘레를 차체로 한 바퀴 돌며 손목 D435 RGB·깊이를 5 Hz로 저장.

전제(기존 도구 그대로 씀):
  1) 팔은 이미 촬영 자세(B)로 펴져 있음(unfold_only.sh 등).
  2) 토크를 유지하는 촬영 launch가 떠 있음(~/p3_capture_runtime_v13l/start_capture.sh).
  이 스크립트는 팔에 명령을 보내지 않는다. 바퀴는 /robot_task twist(0.6 s lease)로만 — 스크립트가 죽으면 Pi가 바로 멈춤.

흐름: 센서 대기 → ROI 깊이로 대상 위치(odom 고정) → 대상이 정옆(±90°)이 되게 제자리 회전 →
      일정 전진 + 회전 보정으로 한 바퀴 → 정지 → 저장 마무리(summary.json).
멈추는 경우(그때까지 찍은 건 남음): Ctrl+C, 한 바퀴 끝, odom·라이다 0.5 s 넘게 안 옴,
      팔 관절이 시작보다 0.05 rad 넘게 바뀜(처짐·토크 상실), 거리 오차 0.10 m 넘음,
      앞 장애물(Pi와 같은 규칙: ±20°, 0.22 m 이하 무시, 3번째 최소)이 0.32 m 안에서 10 s 넘게 안 비킴(그동안 멈춰 기다림).
Pi는 0.70 m 안 장애물에 전진만 줄이고 회전은 그대로 둔다 → 같은 비율을 미리 계산해 회전도 줄여 원 모양을 지킨다.
영상·깊이 짝이 안 맞는 순간은 그 프레임만 건너뛴다(정지하지 않음).

예:
  python3 orbit_simple.py --item coke250 --orientation standing --roi 129,73,92,201 --dry   # 안 움직이고 대상 위치만
  python3 orbit_simple.py --item coke250 --orientation standing --roi 129,73,92,201
결과: ~/orbit_runs/<item>_<orientation>_<시각>/ rgb/*.png depth/*.png(16비트 mm) frames.jsonl camera_info.json summary.json
"""
import argparse
import json
import math
import os
import queue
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
                self.Image.fromarray(rgb).save(self.root / 'rgb' / f'{idx:06d}.png', compress_level=1)
                self.Image.fromarray(depth.astype(np.uint16)).save(self.root / 'depth' / f'{idx:06d}.png', compress_level=1)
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
    ap.add_argument('--roi', required=True, help='x,y,w,h (컬러 영상 픽셀, 대상만 들어가게)')
    ap.add_argument('--out', default='~/orbit_runs')
    ap.add_argument('--v', type=float, default=0.04, help='전진 m/s (상한 0.08)')
    ap.add_argument('--laps', type=float, default=1.0)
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
    ap.add_argument('--no-ring-check', action='store_true', help='시작 전 띠 비움 검사 끔(현장에서 직접 비웠을 때만)')
    ap.add_argument('--floor-z', type=float, default=0.02, help='odom 높이 이보다 높은 ROI 점만 물품으로 봄(m)')
    ap.add_argument('--margin-px', type=int, default=40, help='정렬 뒤 예상 화면 위치가 가장자리에서 이만큼 안이어야 시작')
    ap.add_argument('--dry', action='store_true', help='움직이지 않고 대상 위치·계획만 출력')
    ap.add_argument('--odom-frame', default='odom')
    ap.add_argument('--base-frame', default='base_footprint')
    a = ap.parse_args()
    a.v = min(abs(a.v), 0.08)
    roi = tuple(int(v) for v in a.roi.split(','))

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
    node = Node('orbit_simple')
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

    def on_odom(m):
        S['odom'], S['odom_t'] = m, time.monotonic()

    def on_js(m):
        S['js'], S['js_t'] = m, time.monotonic()
        S['js_n'] += 1

    def on_scan(m):
        S['scan'], S['scan_t'] = m, time.monotonic()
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

    # ---- 2. 대상 위치(정지 상태에서 여러 장 중앙값)
    pts = []
    for _ in range(40):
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
    lap_s = 2 * math.pi * d0 / a.v * a.laps
    print(f'예상: 제자리 맞춤 {abs(math.degrees(wrap(phi_now - phi0))):.0f}° 뒤 {a.laps} 바퀴 약 {lap_s:.0f} s, '
          f'저장 약 {int(lap_s * a.hz)}장')
    if not (a.r_min <= d0 <= a.r_max):
        print(f'거리 {d0:.2f} m가 범위 [{a.r_min},{a.r_max}] 밖 — 대상을 옮기거나 --r-min/--r-max')
        return 2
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
    m = a.margin_px
    if uv is None or not (m <= uv[0] <= W - m and m <= uv[1] <= H - m):
        print(f'정렬 뒤 대상이 화면 밖/가장자리로 예상됨 {None if uv is None else (round(uv[0]), round(uv[1]))} '
              f'(화면 {W}x{H}, 여백 {m}px) — 대상을 차체 옆 약 0.45~0.55 m에 두거나 팔 자세 확인')
        return 2
    # 원주 띠 검사(Lv3 C2·C3): 스캔 5장 중 3장 이상에 나온 점이 1개라도 있으면 거부(가는 봉은 빔 1~2개만 맞음)
    b_in, b_out = ring_band(d0, a.ring_pad)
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
        if not a.no_ring_check:
            print('시작 거부: 띠 안 물체를 치우거나 대상을 옮기기(현장에서 확인했으면 --no-ring-check)')
            return 2
    else:
        print(f'{band_txt} 라이다로 비어 있음(단발 점 {sum(len(h) for h in scans)}개는 잡음으로 봄)')
    print(f'작업자 확인: 대상 둘레 {d0 + 0.35:.2f} m 안에 라이다(높이 약 13 cm)보다 낮은 물체가 없는지 눈으로 보고, 원주 내내 Ctrl+C 준비')
    f0 = pi_speed_factor(front())
    print(f'정렬 뒤 화면 예상 위치 ({uv[0]:.0f},{uv[1]:.0f}) / {W}x{H}. 지금 앞 거리 {front():.2f} m (Pi 속도 비율 {f0:.2f})')
    if a.dry:
        print('--dry: 움직이지 않고 끝')
        return 0

    out = Path(os.path.expanduser(a.out)) / f'{a.item}_{a.orientation}_{time.strftime("%Y%m%d-%H%M%S")}'
    saver = Saver(out)
    info = S['info']
    (out / 'camera_info.json').write_text(json.dumps(dict(
        frame_id=info.header.frame_id, width=info.width, height=info.height, k=list(info.k), d=list(info.d),
        distortion_model=info.distortion_model)))
    summary = dict(item=a.item, orientation=a.orientation, roi=roi, target_odom=target, r0=d0, side=side,
                   ring_check='lidar+operator' if not a.no_ring_check else 'operator_only(--no-ring-check)',
                   ring_band_pad=a.ring_pad, js_stale_s=js_stale,
                   v=a.v, laps=a.laps, hz=a.hz, arm_start=j_start, started=time.strftime('%Y-%m-%d %H:%M:%S'))
    reason, idx, phase = 'unknown', 0, 'align'
    lap = None
    max_rerr = max_phierr = 0.0
    blocked_since = None
    last_save = 0.0
    skipped_pairs = 0
    min_factor = 1.0
    ring_seen, prev_ring, ring_block, ahead = -1, set(), False, []
    period = 0.1
    try:
        while True:
            tick = time.monotonic()
            spin(0.0)
            now = time.monotonic()
            if now - S['odom_t'] > 0.5 or now - S['scan_t'] > 0.5 or now - S['js_t'] > js_stale:
                reason = (f'sensor_stale(odom {now - S["odom_t"]:.2f} s, scan {now - S["scan_t"]:.2f} s, '
                          f'joint_states {now - S["js_t"]:.2f} s)')
                break
            js = arm_joints()
            dev = max((abs(x - y) for x, y in zip(js[:4], j_start[:4]) if x is not None and y is not None), default=9.9)
            if dev > a.arm_tol:
                reason = f'arm_moved({dev:.3f} rad) — 처짐·토크 상실 의심'
                break
            p = pose()
            d, phi = target_polar(p, target)
            if phase == 'align':
                wz, done = align_cmd(phi, phi0)
                if done:
                    phase = 'orbit'
                    lap = LapTracker(p, target)
                    r0 = d          # 회전만 했으니 거리 그대로
                    print(f'방위 맞춤 끝({math.degrees(phi):+.1f}°) → 원주 시작, 반경 {r0:.3f} m')
                    send(0.0, 0.0)
                    continue
                send(0.0, wz)
            else:
                total = lap.update(p, target)
                rerr = d - r0
                max_rerr = max(max_rerr, abs(rerr))
                max_phierr = max(max_phierr, abs(wrap(phi - phi0)))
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
                    vx, wz = orbit_cmd(d, phi, r0, phi0, a.v * f)   # 실제 전진이 v·f가 되니 원 회전도 v·f/r0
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
                                cam_to_odom=tfc, target_odom=target, target_z=tz,
                                target_uv=None if uvp is None else [round(uvp[0], 1), round(uvp[1], 1)])
                    saver.put(idx, img_array(c), img_array(dm), meta)
                    idx += 1
            if saver.error:
                reason = 'save_error: ' + saver.error
                break
            if lap and now - S.get('print_t', 0) >= 5.0:
                S['print_t'] = now
                print(f'  {math.degrees(lap.total):6.1f}° / {360 * a.laps:.0f}°  반경 {d:.3f} (오차 {d - r0:+.3f})  '
                      f'저장 {saver.saved} 버림 {saver.dropped}')
            spin(max(0.0, period - (time.monotonic() - tick)))   # 남는 시간에 콜백 처리(odom·scan·영상 갱신)
    except KeyboardInterrupt:
        reason = 'ctrl_c'
    except Exception as e:          # 예상 못 한 오류도 정지·저장 마무리는 한다
        reason = 'error: ' + repr(e)
    finally:
        for _ in range(5):
            try:
                send(0.0, 0.0)
            except Exception as e:      # 송신 실패해도 Pi twist lease 0.6 s로 정지 — 기록은 계속 남김
                summary['stop_send_error'] = repr(e)
            time.sleep(0.05)
        saver.close()
        summary.update(reason=reason, frames_saved=saver.saved, frames_dropped_queue=saver.dropped,
                       pairs_skipped=skipped_pairs, lap_deg=round(math.degrees(lap.total), 1) if lap else 0.0,
                       max_radius_err_m=round(max_rerr, 4), max_bearing_err_deg=round(math.degrees(max_phierr), 2),
                       min_pi_speed_factor=round(min_factor, 2), target_z=tz, obj_radius=a.obj_radius,
                       ended=time.strftime('%Y-%m-%d %H:%M:%S'))
        (out / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=1))
        print(f'끝: {reason}, {summary["lap_deg"]}°, 저장 {saver.saved}장 → {out}')
        node.destroy_node()
        rclpy.shutdown()
    return 0 if reason == 'lap_complete' else 1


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
