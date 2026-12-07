#!/usr/bin/env python3
"""Pi 실행기 (연속 주행판) — Raspberry Pi에서 실행.

/robot_task (std_msgs/String JSON): {"action": "forward|backward|left|right|stop", "value": <deg, 회전만 사용>}
- forward / backward : 거리 없이 '다음 명령이 올 때까지' 계속 주행.
                       lease_s 동안 새 명령이 없으면 자동 정지(PC 끊김 안전장치).
- left / right       : value 도(°)만큼 제자리 회전 → resume_forward=True면 자동으로 다시 전진.
- stop               : 즉시 정지.
- 새 명령은 언제든 즉시 덮어씀(Interrupt).
- 전방(후진 시 후방) 라이다 < stop_dist 면 정지, < slow_dist 면 감속.
/cmd_vel 은 Pi 자체 클럭 stamp 로 20 Hz 발행 (TwistStamped).
"""
import json
import math
import time
from orbit_protocol import Lease,speeds

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped

INF = float('inf')
DT = 0.05  # 20 Hz

PARAMS = {
    'cmd_topic': '/cmd_vel',
    'lin_speed': 0.08,        # m/s 전진 속도 (SLAM용 저속)
    'ang_speed': 0.20,        # rad/s 회전 속도 (PC 스크립트 ANG_SPEED와 같아야 함)
    'lin_acc': 0.25,          # m/s^2 가속 램프
    'ang_acc': 1.5,           # rad/s^2
    'stop_dist': 0.30,        # 이 거리 미만이면 정지
    'slow_dist': 0.70,        # 이 거리 미만이면 감속
    'self_filter': 0.22,      # 이 거리 이하 = 로봇 자기 몸/암 → 무시
    'front_half_deg': 20.0,   # 전방 구역 ±각
    'front_offset_deg': 0.0,  # 라이다 0°가 정면이 아니면 보정(예: 180)
    'lease_s': 8.0,           # 마지막 명령 후 이 시간 지나면 자동 정지
    'resume_forward': True,   # 회전 끝나면 자동 전진
    'safety': True,
    'fwd_wz_trim': 0.0,       # rad/s, 직진 시 휘는 것 보정(왼쪽으로 휘면 음수, 예: -0.03)
    'twist_lease_s': 0.6,     # twist(시각 추종) 명령은 짧은 lease — 끊기면 바로 정지
}


def approach(cur, target, step):
    if target > cur:
        return min(cur + step, target)
    return max(cur - step, target)


class PiExecCont(Node):
    def __init__(self):
        super().__init__('pi_exec')
        for k, v in PARAMS.items():
            self.declare_parameter(k, v)
        self.p = self.motion_parameter

        self.pub = self.create_publisher(TwistStamped, self.p('cmd_topic'), 10)
        self.create_subscription(String, '/robot_task', self.on_task, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_timer(DT, self.loop)

        self.orbit_status_seq=0;self.orbit=Lease();self.orbit_ack={};self.orbit_scan_received=None
        self.orbit_pub=self.create_publisher(String, '/orbit_base_status', 10)
        self.mode = 'idle'       # idle | cruise | turn | twist
        self.tw = (0.0, 0.0)
        self.dir = 1             # cruise: +1 전진, -1 후진
        self.turn_wz = 0.0
        self.turn_end_ns = 0
        self.last_task_ns = 0
        self.vx = 0.0            # 램프 적용된 현재 출력
        self.wz = 0.0
        self.front = self.rear = INF
        self.front_ang = None
        self.scan_ns = 0
        self.get_logger().info('pi_exec_cont ready: /robot_task -> %s (연속 주행)' % self.p('cmd_topic'))

    # ---------- LiDAR ----------
    def motion_parameter(self, key):
        value = self.get_parameter(key).value
        limits = {'lin_speed': 0.08, 'ang_speed': 0.2}
        if key in limits:
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{key} must be finite and positive")
            return min(float(value), limits[key])
        return value

    def sector(self, msg, center_deg, half_deg):
        c = math.radians(center_deg + self.p('front_offset_deg'))
        lo = max(msg.range_min, self.p('self_filter'))
        pts = []
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r <= lo or r > msg.range_max:
                continue
            a = msg.angle_min + i * msg.angle_increment
            d = math.atan2(math.sin(a - c), math.cos(a - c))
            if abs(math.degrees(d)) <= half_deg:
                pts.append((r, math.degrees(a)))
        if len(pts) < 3:
            return INF, None
        pts.sort()
        return pts[2]  # 3번째 최소값: 단발 노이즈 무시

    def on_scan(self, msg):
        h = self.p('front_half_deg')
        self.front, self.front_ang = self.sector(msg, 0.0, h)
        self.rear, _ = self.sector(msg, 180.0, h)
        self.scan_ns = self.now_ns();self.orbit_scan_received=time.monotonic()

    def now_ns(self):
        return self.get_clock().now().nanoseconds

    def orbit_status(self,phase,reason=''):
        self.orbit_status_seq+=1
        self.orbit_ack.update(status_seq=self.orbit_status_seq,phase=phase,reason=reason,applied_vx=self.vx,applied_wz=self.wz,
                              measured_stopped=False) # Command output is not odometry proof.
        self.orbit_pub.publish(String(data=json.dumps(self.orbit_ack)))

    def orbit_stop(self,reason):
        self.orbit.close(reason);self.mode='idle';self.vx=self.wz=0.;self.tw=(0.,0.)
        self.publish(0.,0.);self.orbit_status('stopped_output',reason)

    def on_orbit(self,d):
        act=d.get('action');now=time.monotonic();was_active=self.orbit.session is not None
        try:
            if act=='orbit_probe':
                if self.mode!='idle' or self.vx!=0 or self.wz!=0:raise ValueError('base not idle')
                self.orbit.packet(d,now,'probe')
                self.orbit_ack=dict(session=d['session'],seq=d['seq'])
                self.orbit_status('probe');return # No actuator publication.
            if act=='orbit_twist':
                v,w=speeds(d)
                if self.orbit_scan_received is None or not 0<=now-self.orbit_scan_received<=.3:raise ValueError('scan stale')
                self.orbit.packet(d,now,'motion');self.orbit_ack=dict(session=d['session'],seq=d['seq'])
                self.mode='orbit';self.tw=(v,w);self.last_task_ns=self.now_ns()
                self.orbit_status('accepted');return
            if act=='orbit_stop':
                self.orbit.packet(d,now,'stop');self.orbit_ack=dict(session=d['session'],seq=d['seq'])
                self.orbit_stop('client_stop');return
            raise ValueError('unknown orbit action')
        except (ValueError,TypeError) as e:
            if was_active:self.orbit_stop(str(e))
            else:self.orbit_status('rejected',str(e))

    # ---------- 명령 수신 (즉시 덮어쓰기 = Interrupt) ----------
    def on_task(self, msg):
        try:
            d = json.loads(msg.data)
            act = str(d.get('action', 'stop')).lower().strip()
            val = abs(float(d.get('value', 0) or 0))
        except Exception as e:
            self.get_logger().error(f'bad task {msg.data!r}: {e}')
            return
        if act.startswith('orbit_'):
            self.on_orbit(d);return
        if self.orbit.session is not None:self.orbit_stop('external_command')
        now = self.now_ns()
        self.last_task_ns = now
        if act == 'twist':
            # 시각 추종용: 전진+회전 동시 명령 {"action":"twist","vx":m/s,"wz":rad/s}
            vx = max(min(float(d.get('vx', 0.0)), self.p('lin_speed')), -self.p('lin_speed'))
            wz = max(min(float(d.get('wz', 0.0)), self.p('ang_speed')), -self.p('ang_speed'))
            if self.mode != 'twist':
                self.get_logger().info('TWIST (시각 추종)')
            self.mode, self.tw = 'twist', (vx, wz)
            return
        if act in ('forward', 'backward'):
            new_dir = 1 if act == 'forward' else -1
            if self.mode == 'cruise' and self.dir == new_dir:
                return  # 같은 명령 반복 = lease 갱신만 (끊김 없음)
            self.mode, self.dir = 'cruise', new_dir
            self.get_logger().info(f'CRUISE {act} (다음 명령까지 계속)')
        elif act in ('left', 'right'):
            deg = min(val if val > 0 else 45.0, 180.0)
            w = self.p('ang_speed') * (1 if act == 'left' else -1)
            self.mode = 'turn'
            self.turn_wz = w
            self.turn_end_ns = now + int(math.radians(deg) / abs(w) * 1e9)
            # "then": "stop" → 회전 후 멈춤(집기 접근용). 없으면 resume_forward 설정을 따름
            self.after_turn = str(d.get('then', 'forward' if self.p('resume_forward') else 'stop'))
            self.get_logger().info(f'TURN {act} {deg:.0f}deg (then {self.after_turn})')
        else:
            self.mode = 'idle'
            self.vx = self.wz = 0.0
            self.publish(0.0, 0.0)
            self.get_logger().info('STOP')

    # ---------- 20 Hz 제어 루프 ----------
    def loop(self):
        now = self.now_ns()
        tvx = twz = 0.0
        reason = self.mode

        if self.orbit.session is not None:
            mono=time.monotonic()
            if self.orbit.expired(mono) or self.orbit_scan_received is None or not 0<=mono-self.orbit_scan_received<=.3:
                self.orbit_stop('lease_or_scan_expired');return
        if self.mode=='orbit':
            tvx,twz=self.tw
        elif self.mode == 'cruise':
            if (now - self.last_task_ns) > self.p('lease_s') * 1e9:
                self.mode, reason = 'idle', 'lease 만료(PC 명령 끊김) -> 정지'
                self.get_logger().warning(reason)
            else:
                tvx = self.dir * self.p('lin_speed')
                twz = self.p('fwd_wz_trim') * self.dir      # 바퀴 차이로 휘는 것 보정
                reason = 'cruise ' + ('fwd' if self.dir > 0 else 'back')
        elif self.mode == 'twist':
            if (now - self.last_task_ns) > self.p('twist_lease_s') * 1e9:
                self.mode, reason = 'idle', 'twist lease 만료 -> 정지'
            else:
                tvx, twz = self.tw
                reason = 'twist'
        elif self.mode == 'turn':
            if now >= self.turn_end_ns:
                if getattr(self, 'after_turn', 'forward') == 'forward':
                    self.mode, self.dir = 'cruise', 1
                    self.last_task_ns = now  # 회전 후 전진도 lease 적용
                    reason = 'turn done -> cruise fwd'
                else:
                    self.mode, reason = 'idle', 'turn done'
            else:
                twz = self.turn_wz
                reason = 'turn'

        blocked = False
        if self.p('safety') and tvx != 0.0:
            stop_d, slow_d = self.p('stop_dist'), self.p('slow_dist')
            if (now - self.scan_ns) > 1e9:
                tvx, blocked, reason = 0.0, True, 'BLOCK: /scan 수신 없음'
            else:
                fwd = tvx > 0
                dist = self.front if fwd else self.rear
                if dist < stop_d:
                    tvx, blocked = 0.0, True
                    ang = f' @ {self.front_ang:.0f}deg' if (fwd and self.front_ang is not None) else ''
                    reason = f'BLOCK: {"front" if fwd else "rear"} {dist:.2f}m{ang} (VLA 회전 대기)'
                elif dist < slow_d:
                    tvx *= max(0.3, (dist - stop_d) / (slow_d - stop_d))

        if self.mode=='orbit' and blocked:
            self.orbit_stop('local_obstacle');return

        # 램프: 목표가 0(정지/차단)이면 즉시, 아니면 가감속 제한
        self.vx = 0.0 if (tvx == 0.0) else approach(self.vx, tvx, self.p('lin_acc') * DT)
        self.wz = 0.0 if (twz == 0.0) else approach(self.wz, twz, self.p('ang_acc') * DT)
        self.publish(self.vx, self.wz)
        if self.mode=='orbit':self.orbit_status('applied')
        self.get_logger().info(
            f'[{reason}] vx={self.vx:.2f} wz={self.wz:.2f} front={self.front:.2f} rear={self.rear:.2f}',
            throttle_duration_sec=1.0)

    def publish(self, vx, wz):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.twist.linear.x = max(-.08, min(.08, vx)) if math.isfinite(vx) else 0.0
        m.twist.angular.z = max(-.20, min(.20, wz)) if math.isfinite(wz) else 0.0
        self.pub.publish(m)


def main():
    # Ctrl+C 때 rclpy가 먼저 종료되지 않게 → finally에서 정지 명령을 확실히 보냄
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = PiExecCont()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.publish(0.0, 0.0)
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
