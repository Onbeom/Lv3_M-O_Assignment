#!/usr/bin/env python3
"""Nav2 속도 → Pi /robot_task 중계 (PC). PC는 /cmd_vel을 직접 내지 않는다(사용자 결정).

  /nav_cmd_vel (TwistStamped, nav2_lab.launch.py의 velocity_smoother 출력)
     → 10 Hz /robot_task {"action":"twist","vx","wz","source":"nav_bridge"}  (Pi pi_exec_cont.py, twist lease 0.6 s)
     → 멈춤(0 속도)·명령 끊김·안전 조건이면 {"action":"stop"} 한 번

안전(Pi 전·후방 라이다 정지와 이중):
  - Nav2 명령이 --cmd-timeout(0.4 s) 넘게 안 오면 정지
  - /scan이 0.5 s 넘게 안 오면 정지
  - map→base_footprint TF가 --tf-freeze(1.0 s) 동안 안 바뀌면 정지(위치 추정 멈춤; PC 단조시계로 잼 → Pi·PC 시계 차이 무관)
  - 상한: vx 0.08(뒤 0.05), wz 0.20 — 넘으면 vx:wz 비율 유지하며 줄임

  python3 nav_bridge.py [--dry] [--unstamped]
"""
import argparse
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import Twist, TwistStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
import tf2_ros


class NavBridge(Node):
    def __init__(self, a):
        super().__init__('nav_bridge')
        self.a = a
        self.pub = self.create_publisher(String, '/robot_task', 10)
        if a.unstamped:
            self.create_subscription(Twist, a.cmd_topic, lambda m: self.on_cmd(m), 10)
        else:
            self.create_subscription(TwistStamped, a.cmd_topic, lambda m: self.on_cmd(m.twist), 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.tfbuf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tfbuf, self)
        self.cmd = (0.0, 0.0)
        self.cmd_t = None          # 단조시계
        self.scan_t = None
        self.tf_stamp, self.tf_change_t = None, None
        self.sent_moving = False
        self.last_reason = ''
        self.st = dict(cmds=0, sent=0, stops=0, stale_cmd=0, no_scan=0, tf_frozen=0, clamped=0, max_cmd_gap_ms=0.0)
        self.t_stats = time.monotonic()
        self.ages = []
        self.create_timer(1.0 / a.rate, self.loop)
        self.get_logger().info(f'{a.cmd_topic} → /robot_task (dry={a.dry}) vx≤{a.max_vx} wz≤{a.max_wz}')

    def on_cmd(self, tw):
        now = time.monotonic()
        if self.cmd_t is not None:
            self.st['max_cmd_gap_ms'] = max(self.st['max_cmd_gap_ms'], (now - self.cmd_t) * 1000)
        self.cmd, self.cmd_t = (float(tw.linear.x), float(tw.angular.z)), now
        self.st['cmds'] += 1

    def on_scan(self, m):
        self.scan_t = time.monotonic()
        # 스캔 나이 = PC 시계 − Pi stamp = Wi-Fi 지연 + 시계 차이. 음수면 Pi 시계가 앞섬.
        # Nav2 costmap·AMCL은 TF가 transform_tolerance(1.0 s)보다 오래되면 거부 → 이 값이 1 s 가까우면 시계 맞추기
        age = (self.get_clock().now() - Time.from_msg(m.header.stamp)).nanoseconds / 1e6
        self.ages.append(age)
        if len(self.ages) > 100:
            del self.ages[:50]

    def tf_ok(self, now):
        try:
            t = self.tfbuf.lookup_transform(self.a.map_frame, self.a.base_frame, Time())
        except Exception:
            return False, 'map→base TF 없음'
        s = (t.header.stamp.sec, t.header.stamp.nanosec)
        if s != self.tf_stamp:
            self.tf_stamp, self.tf_change_t = s, now
        if now - self.tf_change_t > self.a.tf_freeze:
            return False, f'위치(TF) {now - self.tf_change_t:.1f}s 멈춤'
        return True, ''

    def send(self, d):
        d.update(source='nav_bridge')
        if self.a.dry:
            self.get_logger().info(f'(dry) {d}', throttle_duration_sec=1.0)
        else:
            m = String()
            m.data = json.dumps(d)
            self.pub.publish(m)

    def stop(self, reason, key=None):
        if key:
            self.st[key] += 1
        if self.sent_moving or reason != self.last_reason:
            self.send({'action': 'stop'})
            self.st['stops'] += 1
            if reason != self.last_reason:
                self.get_logger().warning(f'정지: {reason}') if key else self.get_logger().info(f'정지: {reason}')
        self.sent_moving, self.last_reason = False, reason

    def loop(self):
        now = time.monotonic()
        if now - self.t_stats > 10.0:
            self.t_stats = now
            d = {k: round(v, 1) for k, v in self.st.items()}
            if self.ages:
                srt = sorted(self.ages)
                d['scan_age_ms_med'] = round(srt[len(srt) // 2])
                d['scan_age_ms_min'] = round(srt[0])
                if abs(srt[0]) > 500:
                    self.get_logger().warning(f'스캔 나이 최소 {srt[0]:.0f} ms — Pi·PC 시계 차이 의심(chrony/ntp 확인)')
            self.get_logger().info('지표 ' + json.dumps(d))
        if self.cmd_t is None or now - self.cmd_t > self.a.cmd_timeout:
            if self.sent_moving:
                self.stop('Nav2 명령 끊김', 'stale_cmd')
            return
        vx, wz = self.cmd
        if abs(vx) < 1e-3 and abs(wz) < 1e-3:
            if self.sent_moving:
                self.stop('Nav2 0 속도')
            return
        if self.scan_t is None or now - self.scan_t > self.a.scan_timeout:
            self.stop('/scan 끊김', 'no_scan')
            return
        ok, why = self.tf_ok(now)
        if not ok:
            self.stop(why, 'tf_frozen')
            return
        # 상한: 비율 유지(곡률 보존)
        lim_vx = self.a.max_vx if vx >= 0 else self.a.max_back
        k = min(1.0, lim_vx / abs(vx) if abs(vx) > 1e-6 else 1.0, self.a.max_wz / abs(wz) if abs(wz) > 1e-6 else 1.0)
        if k < 0.999:
            self.st['clamped'] += 1
        vx, wz = vx * k, wz * k
        self.send({'action': 'twist', 'vx': round(vx, 3), 'wz': round(wz, 3)})
        self.st['sent'] += 1
        self.sent_moving, self.last_reason = True, ''


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--cmd-topic', default='/nav_cmd_vel')
    ap.add_argument('--unstamped', action='store_true', help='geometry_msgs/Twist로 받기')
    ap.add_argument('--rate', type=float, default=10.0)
    ap.add_argument('--max-vx', type=float, default=0.08)
    ap.add_argument('--max-back', type=float, default=0.05)
    ap.add_argument('--max-wz', type=float, default=0.20)
    ap.add_argument('--cmd-timeout', type=float, default=0.4)
    ap.add_argument('--scan-timeout', type=float, default=0.5)
    ap.add_argument('--tf-freeze', type=float, default=1.0)
    ap.add_argument('--map-frame', default='map')
    ap.add_argument('--base-frame', default='base_footprint')
    ap.add_argument('--dry', action='store_true', help='/robot_task 안 보내고 출력만')
    a, _ = ap.parse_known_args()
    # Ctrl+C 때 rclpy가 먼저 닫히지 않게 → finally에서 stop을 확실히 보냄(pi_exec_cont.py와 같은 방식)
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = NavBridge(a)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            n.send({'action': 'stop'})
            n.get_logger().info('종료 — stop 보냄. 지표 ' + json.dumps({k: round(v, 1) for k, v in n.st.items()}))
            time.sleep(0.1)
        except Exception:
            pass
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
