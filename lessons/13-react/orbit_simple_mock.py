#!/usr/bin/env python3
"""orbit_simple.py ROS 모의 로봇 (PC 전용, 하드웨어 없음). 반드시 mock 도메인(77/78)에서만.

흉내 내는 것:
  - Pi pi_exec_cont twist: /robot_task {"action":"twist","vx","wz"} / stop, lease 0.6 s, 가속 램프(0.25 m/s², 1.5 rad/s²),
    전방 안전(±20°, 0.22 m 이하 무시, 3번째 최소: <0.30 정지(vx만), <0.70 감속(vx만)) — 실제 Pi와 같은 규칙.
  - /odom + TF odom→base_footprint (바퀴 미끄럼 잡음 선택), 고정 TF base_footprint→camera_color_optical_frame(촬영 자세 B, r6.urdf FK).
  - /joint_states (B 자세 고정, --sag-at 초 뒤 joint3 처짐 모의).
  - /scan (경기장 벽 사각형, 5 Hz).
  - 손목 D435: 640x480 컬러 + aligned depth(16UC1 mm) 같은 stamp, 15 Hz, 깊이 프레임 --depth-drop 비율 누락.
    바닥 + 세운 원기둥(대상) 광선 추적.
예:
  ROS_DOMAIN_ID=77 python3 orbit_simple_mock.py --target 0.05,0.50 --print-roi
"""
import argparse
import json
import math
import os
import random
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from orbit_simple_ctl import pi_front, pi_speed_factor, wrap  # noqa: E402

T_BC = np.array([[0.9719, -0.1237, 0.2005, -0.083], [-0.2356, -0.5104, 0.8271, 0.1257],
                 [0.0, -0.851, -0.5251, 0.2774], [0, 0, 0, 1.0]])
K = [605.8507690429688, 0.0, 324.3658142089844, 0.0, 605.6798706054688, 245.13917541503906, 0.0, 0.0, 1.0]
W, H = 640, 480
B_POSE = [1.333, -0.27303, 1.10982, -0.80752]


def rot_to_quat(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    n = math.sqrt(w * w + x * x + y * y + z * z)
    return x / n, y / n, z / n, w / n


def render(pose, target, radius, height):
    """odom에서 차체 pose=(x,y,yaw) → (rgb HxWx3 uint8, depth HxW uint16 mm)."""
    x, y, yaw = pose
    Tob = np.array([[math.cos(yaw), -math.sin(yaw), 0, x], [math.sin(yaw), math.cos(yaw), 0, y], [0, 0, 1, 0], [0, 0, 0, 1]])
    T = Tob @ T_BC
    u, v = np.meshgrid(np.arange(W) + 0.5, np.arange(H) + 0.5)
    rc = np.stack([(u - K[2]) / K[0], (v - K[5]) / K[4], np.ones_like(u)], -1)   # 광학 좌표 광선(z=1)
    rw = rc @ T[:3, :3].T
    o = T[:3, 3]
    t = np.full((H, W), np.inf)
    col = np.zeros((H, W, 3), np.uint8)
    # 바닥 z=0
    tf = np.where(rw[..., 2] < -1e-6, -o[2] / np.where(rw[..., 2] < -1e-6, rw[..., 2], -1), np.inf)
    t = tf
    px, py = o[0] + tf * rw[..., 0], o[1] + tf * rw[..., 1]
    chk = ((np.floor(px / 0.1) + np.floor(py / 0.1)) % 2).astype(np.uint8)
    col[...] = (110 + 30 * chk)[..., None]
    # 원기둥(옆면)
    dx, dy = rw[..., 0], rw[..., 1]
    ox, oy = o[0] - target[0], o[1] - target[1]
    A = dx * dx + dy * dy
    Bq = 2 * (ox * dx + oy * dy)
    C = ox * ox + oy * oy - radius * radius
    disc = Bq * Bq - 4 * A * C
    ok = disc > 0
    tc = np.where(ok, (-Bq - np.sqrt(np.where(ok, disc, 0))) / (2 * np.where(A > 1e-12, A, 1)), np.inf)
    zc = o[2] + tc * rw[..., 2]
    hit = ok & (tc > 0) & (zc >= 0) & (zc <= height) & (tc < t)
    # 윗면
    tt = np.where(np.abs(rw[..., 2]) > 1e-6, (height - o[2]) / np.where(np.abs(rw[..., 2]) > 1e-6, rw[..., 2], 1), np.inf)
    top = (tt > 0) & (np.hypot(o[0] + tt * dx - target[0], o[1] + tt * dy - target[1]) <= radius) & (tt < t) & ~hit
    t = np.where(hit, tc, t)
    t = np.where(top, tt, t)
    col[hit] = (200, 30, 30)
    col[top] = (220, 220, 220)
    depth = np.where(np.isfinite(t), np.clip(t * 1000.0, 0, 65535), 0).astype(np.uint16)   # 광학 z = t (rc z=1)
    depth[depth > 4000] = 0
    return col, depth


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--target', default='0.05,0.50', help='대상 odom x,y (차체 시작 0,0,0)')
    ap.add_argument('--start-yaw', type=float, default=0.0, help='시작 yaw(도)')
    ap.add_argument('--radius', type=float, default=0.026)
    ap.add_argument('--height', type=float, default=0.133)
    ap.add_argument('--arena', default='-1.0,1.4,-0.8,1.4', help='벽 xmin,xmax,ymin,ymax')
    ap.add_argument('--slip', type=float, default=0.05)
    ap.add_argument('--wz-bias', type=float, default=0.0, help='실제 회전 = odom 회전 × (1+bias). 12-07 실물 약 -0.11')
    ap.add_argument('--wz-dead', type=float, default=0.0, help='제자리 회전이 이보다 느리면 안 움직임(12-07 실물 .057에서 정지)')
    ap.add_argument('--gone-at', type=float, default=-1, help='이 초 뒤 대상이 사라짐(영상에서만)')
    ap.add_argument('--depth-drop', type=float, default=0.14)
    ap.add_argument('--js-stop-at', type=float, default=-1, help='이 초 뒤 /joint_states 발행 중단(드라이버 죽음·USB 재연결 모의)')
    ap.add_argument('--pole', default='', help='가는 봉 x,y (지름 2 cm, 라이다에만 보임)')
    ap.add_argument('--sag-at', type=float, default=-1, help='이 초 뒤 joint3 0.1 rad 처짐(음수=안 함)')
    ap.add_argument('--log', default='')
    ap.add_argument('--print-roi', action='store_true')
    ap.add_argument('--seed', type=int, default=0)
    a = ap.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') not in ('77', '78'):
        print('mock 도메인(77/78)에서만 실행'); return 2
    target = tuple(float(v) for v in a.target.split(','))
    xmin, xmax, ymin, ymax = (float(v) for v in a.arena.split(','))
    rng = random.Random(a.seed)

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    from sensor_msgs.msg import Image, CameraInfo, JointState, LaserScan
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import TransformStamped
    import tf2_ros

    st = dict(pose=[0.0, 0.0, math.radians(a.start_yaw)], cmd=(0.0, 0.0), cmd_t=-1e9, vx=0.0, wz=0.0, front=float('inf'),
              log=[], t0=time.monotonic(), tasks=0)
    if a.print_roi:
        rgb, dep = render(st['pose'], target, a.radius, a.height)
        m = np.all(rgb == (200, 30, 30), -1)
        vv, uu = np.nonzero(m)
        if len(uu):
            print(f'ROI {uu.min()},{vv.min()},{uu.max() - uu.min() + 1},{vv.max() - vv.min() + 1}', flush=True)
        else:
            print('ROI none (대상이 화면 밖)', flush=True)

    rclpy.init()
    node = Node('orbit_simple_mock')
    br = tf2_ros.TransformBroadcaster(node)
    sbr = tf2_ros.StaticTransformBroadcaster(node)
    p_odom = node.create_publisher(Odometry, '/odom', qos_profile_sensor_data)
    p_js = node.create_publisher(JointState, '/joint_states', qos_profile_sensor_data)
    p_scan = node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
    p_c = node.create_publisher(Image, '/camera/color/image_raw', qos_profile_sensor_data)
    p_d = node.create_publisher(Image, '/camera/aligned_depth_to_color/image_raw', qos_profile_sensor_data)
    p_i = node.create_publisher(CameraInfo, '/camera/color/camera_info', qos_profile_sensor_data)

    def on_task(m):
        st['tasks'] += 1
        d = json.loads(m.data)
        act = str(d.get('action', 'stop'))
        st.setdefault('task_log', []).append((round(time.monotonic() - st['t0'], 3), act))
        if act == 'twist':
            st['cmd'] = (max(-0.08, min(0.08, float(d.get('vx', 0)))), max(-0.2, min(0.2, float(d.get('wz', 0)))))
        else:
            st['cmd'] = (0.0, 0.0)
        st['cmd_t'] = time.monotonic()
    node.create_subscription(String, '/robot_task', on_task, 10)

    s = TransformStamped()
    s.header.frame_id, s.child_frame_id = 'base_footprint', 'camera_color_optical_frame'
    s.transform.translation.x, s.transform.translation.y, s.transform.translation.z = (float(v) for v in T_BC[:3, 3])
    q = rot_to_quat(T_BC[:3, :3])
    s.transform.rotation.x, s.transform.rotation.y, s.transform.rotation.z, s.transform.rotation.w = q
    s.header.stamp = node.get_clock().now().to_msg()
    ls = TransformStamped()
    ls.header.frame_id, ls.child_frame_id = 'base_footprint', 'base_scan'
    ls.header.stamp = s.header.stamp
    ls.transform.translation.x, ls.transform.translation.z, ls.transform.rotation.w = -0.064, 0.172, 1.0
    sbr.sendTransform([s, ls])

    N = 360
    inc = 2 * math.pi / N

    pole = tuple(float(v) for v in a.pole.split(',')) if a.pole else None

    def scan_ranges():
        x, y, yaw = st['pose']
        lx, ly = x - 0.064 * math.cos(yaw), y - 0.064 * math.sin(yaw)    # base_scan 위치(대략)
        r = []
        for i in range(N):
            ang = yaw + (-math.pi + i * inc)
            c, sn = math.cos(ang), math.sin(ang)
            best = float('inf')
            for (val, along_x) in ((xmin, True), (xmax, True), (ymin, False), (ymax, False)):
                den = c if along_x else sn
                if abs(den) < 1e-9:
                    continue
                tt = (val - (lx if along_x else ly)) / den
                if tt > 0:
                    best = min(best, tt)
            if pole:                                   # 광선–원 교차(반지름 .01)
                ox, oy = lx - pole[0], ly - pole[1]
                bq = ox * c + oy * sn
                disc = bq * bq - (ox * ox + oy * oy - 0.01 ** 2)
                if disc >= 0:
                    tt = -bq - math.sqrt(disc)
                    if tt > 0:
                        best = min(best, tt)
            r.append(best + rng.gauss(0, 0.005) if best < 3.5 else float('inf'))
        return r

    DT = 0.02
    last = dict(odom=0, scan=0, cam=0, js=0)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            now = time.monotonic()
            el = now - st['t0']
            # Pi twist 처리
            tvx, twz = st['cmd'] if now - st['cmd_t'] <= 0.6 else (0.0, 0.0)
            if tvx != 0.0:
                f = pi_speed_factor(st['front'])
                tvx *= f
            st['vx'] = 0.0 if tvx == 0 else st['vx'] + max(-0.25 * DT, min(0.25 * DT, tvx - st['vx']))
            st['wz'] = 0.0 if twz == 0 else st['wz'] + max(-1.5 * DT, min(1.5 * DT, twz - st['wz']))
            if st['vx'] == 0 and abs(st['wz']) < a.wz_dead and abs(twz) < a.wz_dead:
                st['wz'] = 0.0
            vx_r = st['vx'] * (1 + rng.gauss(0, a.slip))
            wz_r = st['wz'] * (1 + a.wz_bias + rng.gauss(0, a.slip))
            x, y, yaw = st['pose']
            # 실제 위치는 미끄럼 포함, odom은 명령값 적분(바퀴 기준) → odom 오차 모의
            st['pose'] = [x + vx_r * DT * math.cos(yaw), y + vx_r * DT * math.sin(yaw), wrap(yaw + wz_r * DT)]
            ox, oy, oyaw = st.setdefault('odom', [0.0, 0.0, math.radians(a.start_yaw)])
            st['odom'] = [ox + st['vx'] * DT * math.cos(oyaw), oy + st['vx'] * DT * math.sin(oyaw), wrap(oyaw + st['wz'] * DT)]
            stamp = node.get_clock().now().to_msg()
            if now - last['odom'] >= 0.05:
                last['odom'] = now
                ox, oy, oyaw = st['odom']
                o = Odometry()
                o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'odom', 'base_footprint'
                o.pose.pose.position.x, o.pose.pose.position.y = ox, oy
                o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(oyaw / 2), math.cos(oyaw / 2)
                o.twist.twist.linear.x, o.twist.twist.angular.z = st['vx'], st['wz']
                p_odom.publish(o)
                t = TransformStamped()
                t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, 'odom', 'base_footprint'
                t.transform.translation.x, t.transform.translation.y = ox, oy
                t.transform.rotation.z, t.transform.rotation.w = math.sin(oyaw / 2), math.cos(oyaw / 2)
                br.sendTransform(t)
                st['log'].append(dict(t=round(el, 3), true=[round(v, 4) for v in st['pose']], odom=[round(v, 4) for v in st['odom']],
                                      vx=round(st['vx'], 4), wz=round(st['wz'], 4), front=st['front'] if math.isfinite(st['front']) else None))
            if now - last['js'] >= 0.05 and not (a.js_stop_at >= 0 and el > a.js_stop_at):
                last['js'] = now
                j = list(B_POSE)
                if a.sag_at >= 0 and el > a.sag_at:
                    j[2] += 0.1
                m = JointState()
                m.header.stamp = stamp
                m.name = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint', 'wheel_left_joint', 'wheel_right_joint']
                m.position = j + [0.01, 0.0, 0.0]
                p_js.publish(m)
            if now - last['scan'] >= 0.2:
                last['scan'] = now
                r = scan_ranges()
                st['front'] = pi_front(r, -math.pi, inc, 0.12, 3.5)
                sc = LaserScan()
                sc.header.stamp, sc.header.frame_id = stamp, 'base_scan'
                sc.angle_min, sc.angle_max, sc.angle_increment = -math.pi, math.pi - inc, inc
                sc.range_min, sc.range_max = 0.12, 3.5
                sc.ranges = r
                p_scan.publish(sc)
            if now - last['cam'] >= 1 / 15:
                last['cam'] = now
                rgb, dep = render(st['pose'], (50.0, 50.0) if 0 <= a.gone_at < el else target, a.radius, a.height)
                for pub, arr, enc, step in ((p_c, rgb, 'rgb8', W * 3), (p_d, dep, '16UC1', W * 2)):
                    if pub is p_d and rng.random() < a.depth_drop:
                        continue
                    im = Image()
                    im.header.stamp, im.header.frame_id = stamp, 'camera_color_optical_frame'
                    im.height, im.width, im.encoding, im.step = H, W, enc, step
                    im.data = arr.tobytes()
                    pub.publish(im)
                ci = CameraInfo()
                ci.header.stamp, ci.header.frame_id = stamp, 'camera_color_optical_frame'
                ci.width, ci.height, ci.k, ci.distortion_model, ci.d = W, H, K, 'plumb_bob', [0.0] * 5
                p_i.publish(ci)
            time.sleep(max(0.0, DT - (time.monotonic() - now)))
    except KeyboardInterrupt:
        pass
    finally:
        if a.log:
            with open(a.log, 'w') as f:
                json.dump(dict(target=target, tasks=st['tasks'], task_log=st.get('task_log', [])[-50:], log=st['log']), f)
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
