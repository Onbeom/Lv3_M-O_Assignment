#!/usr/bin/env python3
"""저장 지도 위 경유점 이동 — Nav2(nav2_lab.launch.py) 목표 보내기·경유점 저장·순회 (PC).

  python3 nav_waypoints.py init [--pose X Y YAW_DEG] [--npz ~/lab_map2_raw.npz]   # AMCL 시작 위치(/initialpose)
  python3 nav_waypoints.py save 책상앞                  # 지금 위치를 이름으로 저장(~/lab_waypoints.json)
  python3 nav_waypoints.py crumbs                       # lidar_explore 경유점(npz crumbs)을 c0, c1, ...로 저장
  python3 nav_waypoints.py list
  python3 nav_waypoints.py go 책상앞 c2 "1.0,0.5,90"     # 이름 또는 "x,y,yaw_deg" 차례로
  python3 nav_waypoints.py tour [--laps 2] [--return]   # 저장된 경유점 전부 차례로(끝나면 첫 점으로 --return)

--loc carto: Cartographer 순수 위치 추정일 때(시작 위치는 carto_start_traj.py로, init 안 씀).
기록: ~/robot_requests/<request_id>.json — 경유점마다 결과·시간·이동 거리·도착 오차(xy, yaw)·복구 횟수·Nav2 오류.
Ctrl+C: Nav2 목표 취소 + /robot_task stop.
"""
import argparse
import json
import math
import os
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from std_msgs.msg import String
import tf2_ros

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from request_log import RequestLog  # noqa: E402

WP_FILE = os.path.expanduser('~/lab_waypoints.json')


def load_wps(path):
    if not os.path.isfile(path):
        return {'map': None, 'waypoints': []}
    with open(path, encoding='utf-8') as f:
        return json.load(f)


def save_wps(path, d):
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        json.dump(d, f, ensure_ascii=False, indent=1)
    os.replace(tmp, path)


def yaw_q(yaw):
    return math.sin(yaw / 2), math.cos(yaw / 2)


def q_yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Pose(Node):
    """TF 전용 노드(별도 실행기 스레드) — BasicNavigator가 자기 노드를 직접 spin해서 분리."""

    def __init__(self, a):
        super().__init__('nav_waypoints_tf')
        self.a = a
        self.buf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.buf, self)
        self.task_pub = self.create_publisher(String, '/robot_task', 10)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

    def get(self):
        try:
            t = self.buf.lookup_transform(self.a.map_frame, self.a.base_frame, Time())
        except Exception:
            return None
        r = t.transform.rotation
        return t.transform.translation.x, t.transform.translation.y, q_yaw(r)

    def stop(self):
        m = String()
        m.data = json.dumps({'action': 'stop', 'source': 'nav_waypoints'})
        self.task_pub.publish(m)


def spin_bg(node):
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    return ex, th


def wait_pose(p, timeout=10.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        x = p.get()
        if x is not None:
            return x
        time.sleep(0.1)
    return None


def parse_target(s, wps):
    for w in wps['waypoints']:
        if w['name'] == s:
            return w
    try:
        x, y, yd = (float(v) for v in s.split(','))
        return {'name': s, 'x': x, 'y': y, 'yaw_deg': yd}
    except ValueError:
        sys.exit(f'경유점 "{s}" 없음 (list로 확인, 또는 "x,y,yaw_deg")')


def cmd_init(a, p):
    if a.pose:
        x, y, yaw = a.pose[0], a.pose[1], math.radians(a.pose[2])
        src = '직접 지정'
    else:
        z = np.load(os.path.expanduser(a.npz))
        x, y, yaw = (float(v) for v in z['pose'][:3])
        src = f'{a.npz} 끝 위치'
    m = PoseWithCovarianceStamped()
    m.header.frame_id = a.map_frame
    # stamp 0 → AMCL이 '지금'으로 바꿔 씀. 'Failed to transform initial pose in time' 경고는 로봇이 서 있으면 무해
    m.pose.pose.position.x, m.pose.pose.position.y = x, y
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = yaw_q(yaw)
    cov = [0.0] * 36
    cov[0] = cov[7] = a.init_xy_std ** 2
    cov[35] = math.radians(a.init_yaw_std_deg) ** 2
    m.pose.covariance = cov
    for _ in range(30):                       # AMCL이 구독할 때까지 몇 번
        if p.init_pub.get_subscription_count() > 0:
            break
        time.sleep(0.1)
    for _ in range(3):
        p.init_pub.publish(m)
        time.sleep(0.2)
    print(f'/initialpose ({src}): x={x:.2f} y={y:.2f} yaw={math.degrees(yaw):.0f}° '
          f'(±{a.init_xy_std} m, ±{a.init_yaw_std_deg}°), 구독자 {p.init_pub.get_subscription_count()}')
    time.sleep(1.5)
    q = wait_pose(p, 5.0)
    if q:
        print(f'지금 map→{a.base_frame}: x={q[0]:.2f} y={q[1]:.2f} yaw={math.degrees(q[2]):.0f}°')
    print('rviz에서 스캔이 지도 벽과 겹치는지 확인(관문). 어긋나면 rviz "2D Pose Estimate" 또는 --pose로 다시.')


def cmd_save(a, p):
    q = wait_pose(p)
    if q is None:
        sys.exit(f'map→{a.base_frame} TF 없음 — Nav2·위치 추정이 떠 있는지 확인')
    d = load_wps(a.file)
    d['map'] = d.get('map') or a.map
    d['waypoints'] = [w for w in d['waypoints'] if w['name'] != a.name]
    d['waypoints'].append({'name': a.name, 'x': round(q[0], 3), 'y': round(q[1], 3),
                           'yaw_deg': round(math.degrees(q[2]), 1)})
    save_wps(a.file, d)
    print(f'저장 {a.name}: x={q[0]:.2f} y={q[1]:.2f} yaw={math.degrees(q[2]):.0f}° → {a.file}')


def cmd_crumbs(a):
    z = np.load(os.path.expanduser(a.npz))
    c = z['crumbs'] if 'crumbs' in z.files else np.zeros((0, 3))
    if len(c) == 0:
        sys.exit(f'{a.npz}에 crumbs 없음')
    d = load_wps(a.file)
    d['map'] = d.get('map') or a.map
    names = set()
    for i, r in enumerate(c):
        x, y = float(r[0]), float(r[1])
        # 방향 = 다음 경유점 쪽(마지막은 앞 점에서 온 방향)
        if i + 1 < len(c):
            yaw = math.atan2(c[i + 1][1] - y, c[i + 1][0] - x)
        elif i > 0:
            yaw = math.atan2(y - c[i - 1][1], x - c[i - 1][0])
        else:
            yaw = 0.0
        n = f'c{i}'
        names.add(n)
        d['waypoints'] = [w for w in d['waypoints'] if w['name'] != n]
        d['waypoints'].append({'name': n, 'x': round(x, 3), 'y': round(y, 3),
                               'yaw_deg': round(math.degrees(yaw), 1), 'from': 'lidar_explore crumbs'})
    save_wps(a.file, d)
    print(f'{len(c)}개 저장(c0~c{len(c) - 1}) → {a.file}')
    cmd_list(a)


def cmd_list(a):
    d = load_wps(a.file)
    print(f'{a.file} (지도 {d.get("map")})')
    for w in d['waypoints']:
        print(f'  {w["name"]:>10}: x={w["x"]:6.2f} y={w["y"]:6.2f} yaw={w["yaw_deg"]:6.1f}°')
    if not d['waypoints']:
        print('  (없음)')


def navigate(a, p, targets, title):
    from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
    nav = BasicNavigator('nav_waypoints')
    log = RequestLog(title, 'nav_waypoints', environment=os.environ.get('WAFFLE_ENV', 'real'),
                     input_source='test_input',
                     meta={'loc': a.loc, 'map': a.map, 'targets': [t['name'] for t in targets],
                           'goal_timeout_s': a.timeout})
    print(f'request_id {log.id}')
    # amcl이어도 'robot_localization'으로 넘김: waitUntilNav2Active('amcl')은 초기 위치를 못 받으면
    # (0,0)을 /initialpose로 보내 버림 → 위치 확인은 아래 TF로 따로 함
    nav.waitUntilNav2Active(localizer='robot_localization')
    if wait_pose(p, 10.0) is None:
        log.error('map→base TF 없음')
        log.finish('error')
        sys.exit('map→base TF 없음 — init(amcl) 또는 carto_start_traj.py 먼저')
    summary = []
    done = 0
    try:
        for t in targets:
            g = PoseStamped()
            g.header.frame_id = a.map_frame
            g.header.stamp = nav.get_clock().now().to_msg()
            g.pose.position.x, g.pose.position.y = t['x'], t['y']
            yaw = math.radians(t['yaw_deg'])
            g.pose.orientation.z, g.pose.orientation.w = yaw_q(yaw)
            start = p.get()
            rec = log.step_start('goal', target=t['name'], goal=[t['x'], t['y'], t['yaw_deg']],
                                 start=[round(v, 3) for v in start] if start else None)
            print(f'→ {t["name"]} ({t["x"]:.2f}, {t["y"]:.2f}, {t["yaw_deg"]:.0f}°)', flush=True)
            t0 = time.monotonic()
            if not nav.goToPose(g):
                log.step_end(rec, 'rejected', error=list(nav.getTaskError()))
                summary.append((t['name'], 'rejected'))
                continue
            dist, last, rec_max, t_print = 0.0, start, 0, 0.0
            while not nav.isTaskComplete():
                q = p.get()
                if q and last:
                    dist += math.hypot(q[0] - last[0], q[1] - last[1])
                last = q or last
                fb = nav.getFeedback()
                if fb:
                    rec_max = max(rec_max, fb.number_of_recoveries)
                    if time.monotonic() - t_print > 5.0:
                        t_print = time.monotonic()
                        print(f'   남은 {fb.distance_remaining:.2f} m, {time.monotonic() - t0:.0f} s, '
                              f'복구 {fb.number_of_recoveries}', flush=True)
                if time.monotonic() - t0 > a.timeout:
                    print(f'   시한 {a.timeout:.0f} s 초과 → 취소')
                    nav.cancelTask()
                    break
            res = nav.getResult()
            q = p.get()
            err_xy = math.hypot(q[0] - t['x'], q[1] - t['y']) if q else None
            err_yaw = math.degrees(abs(wrap(q[2] - yaw))) if q else None
            name = {TaskResult.SUCCEEDED: 'succeeded', TaskResult.FAILED: 'failed',
                    TaskResult.CANCELED: 'canceled'}.get(res, 'unknown')
            if name == 'canceled' and time.monotonic() - t0 > a.timeout:
                name = 'timeout'
            ec = nav.getTaskError()
            log.step_end(rec, name, travel_m=round(dist, 3), err_xy_m=None if err_xy is None else round(err_xy, 3),
                         err_yaw_deg=None if err_yaw is None else round(err_yaw, 1), recoveries=rec_max,
                         nav_error=list(ec) if ec[0] else None,
                         end=[round(v, 3) for v in q] if q else None)
            summary.append((t['name'], name))
            done += name == 'succeeded'
            print(f'   {name}: {time.monotonic() - t0:.1f} s, 이동 {dist:.2f} m, 오차 '
                  f'{err_xy if err_xy is None else round(err_xy, 3)} m / '
                  f'{err_yaw if err_yaw is None else round(err_yaw, 1)}°, 복구 {rec_max}'
                  + (f', 오류 {ec}' if ec[0] else ''), flush=True)
            if name != 'succeeded' and a.stop_on_failure:
                break
    except KeyboardInterrupt:
        print('\nCtrl+C → 목표 취소·정지')
        try:
            nav.cancelTask()
        except Exception:
            pass
        p.stop()
        log.event('사용자 중단(Ctrl+C)')
        log.set('summary', summary)
        log.finish('interrupted')
        return
    log.set('summary', summary)
    result = 'ok' if done == len(targets) else ('partial' if done else 'failed')
    log.finish(result)
    print(f'결과 {result}: {done}/{len(targets)} 도착 — python3 request_log.py {log.id}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--file', default=WP_FILE)
    ap.add_argument('--map', default='~/lab_map2.yaml', help='기록용 지도 이름')
    ap.add_argument('--loc', choices=['amcl', 'carto'], default='amcl')
    ap.add_argument('--map-frame', default='map')
    ap.add_argument('--base-frame', default='base_footprint')
    sub = ap.add_subparsers(dest='cmd', required=True)
    s = sub.add_parser('init')
    s.add_argument('--pose', type=float, nargs=3, metavar=('X', 'Y', 'YAW_DEG'))
    s.add_argument('--npz', default='~/lab_map2_raw.npz')
    s.add_argument('--init-xy-std', type=float, default=0.15)
    s.add_argument('--init-yaw-std-deg', type=float, default=10.0)
    s = sub.add_parser('save')
    s.add_argument('name')
    s = sub.add_parser('crumbs')
    s.add_argument('--npz', default='~/lab_map2_raw.npz')
    sub.add_parser('list')
    for nm in ('go', 'tour'):
        s = sub.add_parser(nm)
        if nm == 'go':
            s.add_argument('targets', nargs='+')
        else:
            s.add_argument('--laps', type=int, default=1)
            s.add_argument('--return', dest='ret', action='store_true', help='끝나면 첫 경유점으로')
        s.add_argument('--timeout', type=float, default=180.0, help='경유점 하나 시한 s')
        s.add_argument('--stop-on-failure', action='store_true')
    a = ap.parse_args()

    if a.cmd == 'list':
        return cmd_list(a)
    if a.cmd == 'crumbs':
        return cmd_crumbs(a)

    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    p = Pose(a)
    ex, th = spin_bg(p)
    try:
        if a.cmd == 'init':
            if a.loc != 'amcl':
                sys.exit('--loc carto는 carto_start_traj.py로 시작 위치를 줌')
            cmd_init(a, p)
        elif a.cmd == 'save':
            cmd_save(a, p)
        else:
            wps = load_wps(a.file)
            if a.cmd == 'go':
                targets = [parse_target(s, wps) for s in a.targets]
                title = 'nav go ' + ' '.join(a.targets)
            else:
                if not wps['waypoints']:
                    sys.exit(f'{a.file}에 경유점 없음 — save 또는 crumbs 먼저')
                targets = wps['waypoints'] * a.laps + (wps['waypoints'][:1] if a.ret else [])
                title = f'nav tour x{a.laps}' + (' +return' if a.ret else '')
            navigate(a, p, targets, title)
    finally:
        p.stop() if a.cmd in ('go', 'tour') else None
        time.sleep(0.1)
        ex.shutdown()
        th.join(timeout=2.0)            # 실행기 스레드가 C 코드 안에 있는 채로 끝나면 terminate(코어 덤프)
        p.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
