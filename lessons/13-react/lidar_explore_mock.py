#!/usr/bin/env python3
"""lidar_explore.py 로컬 모의 세계 — 로봇 없이 PC에서 시험(ROS 도메인 77 LOCALHOST 권장).

가짜 로봇: /cmd_vel(TwistStamped, pi_exec_cont.py가 발행) → 차동구동 적분 →
  /odom, TF odom→base_footprint, 정적 TF base_footprint→imu_link·base_scan, /scan(10 Hz, 1°, 0.12~3.5 m).
실제 Cartographer가 이 /scan·/odom으로 /map을 만들고, lidar_explore.py가 그 /map으로 탐색.

세계(기본 'rooms'): 6×5 m, 크기 다른 두 방(칸막이 x=3.4, 문 0.9 m) + 벽장·상자 2개·기둥·짧은 벽. --world corridor 도 있음.
--world project3: 프로젝트3 공통 맵(ref/project3_isaac_assets, 4.434×6.334 m 벽 중심선, 내부 벽 W1~W10, 두께 30 mm),
  받침대 3개(205×205×70 mm), 수거함 3개(196×246, 뒷·옆벽 160 mm, 앞 턱 25 mm), 물품(받침대 가운데), 장애물(--obstacle).
  시작 (0.55, 0.55, +X).  **라이다 스캔 높이 ≈ 0.132 m(URDF base 0.010 + scan 0.122)** → 70 mm 받침대·25 mm 수거함 앞 턱은
  라이다에 안 보이고 부딪히기만 함(라이다용 격자와 충돌용 격자를 따로 둠). 받침대 위 물품(캔 Ø53·페트 Ø65·종이팩 55)은 보임.
충돌: 차체 사각형(앞 0.125·뒤 0.205·폭 0.32 m, 공식 footprint; --body circle이면 예전 반지름 0.16 원)이 충돌용 격자에
  닿으면(회전 포함) 움직이지 않고 collisions 를 셈.

  python3 lidar_explore_mock.py [--world rooms|corridor|project3] [--obstacle none|bypass|blocking] [--no-items]
                                [--body rect|circle] [--odom-noise 0.02]
"""
import argparse
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
import tf2_ros

RES = 0.02


P3_WALLS = [(0, 4.900, 1.460, 4.900), (1.460, 5.650, 1.460, 6.334), (3.000, 4.400, 3.000, 6.334),
            (3.000, 4.400, 3.730, 4.400), (2.960, 1.500, 4.434, 1.500), (2.960, 0, 2.960, 0.800),
            (0.750, 3.200, 3.000, 3.200), (2.200, 3.200, 2.200, 4.400), (1.460, 1.500, 1.460, 3.200),
            (1.460, 1.500, 2.300, 1.500)]                                   # W1~W10 중심선(m)
P3_STANDS = [(0.700, 5.650), (3.730, 5.500), (3.750, 0.750)]             # 공간 1·2·3
P3_BINS = [(0.225, 2.900), (0.225, 2.400), (0.225, 1.900)]                # 캔·페트·종이, 앞 턱 +X
P3_ITEMS_R = [0.0265, 0.0325, 0.0275]                                     # 공간 1·2·3 기본 물품 캔·페트·종이팩(반지름 근사)
P3_OBST = {'bypass': (2.000, 0.900, 0.30, 0.20), 'blocking': (2.960, 1.150, 0.20, 0.30)}   # 중심·X 길이·Y 길이


def make_world_p3(obstacle='none', items=True):
    """→ (라이다용 격자, 충돌용 격자, 시작). 원점 = 왼쪽 아래 외벽 기둥 중심(외벽 바깥 절반은 격자 밖 = 막힘)."""
    W, H = 4.434 + 0.02, 6.334 + 0.02
    vis = np.zeros((int(H / RES) + 1, int(W / RES) + 1), dtype=bool)
    col = vis.copy()

    def box(g, x0, y0, x1, y1):
        r0, r1 = int(np.floor(max(0, y0) / RES)), int(np.ceil(y1 / RES))
        c0, c1 = int(np.floor(max(0, x0) / RES)), int(np.ceil(x1 / RES))
        g[r0:max(r1, r0 + 1), c0:max(c1, c0 + 1)] = True

    def both(x0, y0, x1, y1):
        box(vis, x0, y0, x1, y1)
        box(col, x0, y0, x1, y1)

    h = 0.015
    for (x0, y0, x1, y1) in [(0, 0, 4.434, 0), (0, 6.334, 4.434, 6.334), (0, 0, 0, 6.334), (4.434, 0, 4.434, 6.334)] + P3_WALLS:
        both(min(x0, x1) - h, min(y0, y1) - h, max(x0, x1) + h, max(y0, y1) + h)
    for (x, y) in P3_STANDS:                       # 70 mm: 라이다 밑 → 충돌만
        box(col, x - 0.1025, y - 0.1025, x + 0.1025, y + 0.1025)
    for (x, y) in P3_BINS:                         # 뒷벽(-X)·옆벽 160 mm 보임, 앞 턱 25 mm 안 보임
        x0, x1, y0, y1 = x - 0.098, x + 0.098, y - 0.123, y + 0.123
        both(x0, y0, x0 + 0.02, y1)
        both(x0, y0, x1, y0 + 0.02)
        both(x0, y1 - 0.02, x1, y1)
        box(col, x0, y0, x1, y1)
    if items:
        for (x, y), r in zip(P3_STANDS, P3_ITEMS_R):
            both(x - r, y - r, x + r, y + r)
    if obstacle in P3_OBST:
        x, y, lx, ly = P3_OBST[obstacle]
        both(x - lx / 2, y - ly / 2, x + lx / 2, y + ly / 2)
    return vis, col, (0.55, 0.55, 0.0)


def make_world(name, door=0.9):
    if name == 'corridor':
        W, H = 8.0, 4.0
    else:
        W, H = 6.0, 5.0
    g = np.zeros((int(H / RES), int(W / RES)), dtype=bool)

    def box(x0, y0, x1, y1):
        g[int(y0 / RES):int(y1 / RES), int(x0 / RES):int(x1 / RES)] = True

    t = 0.06
    box(0, 0, W, t); box(0, H - t, W, H); box(0, 0, t, H); box(W - t, 0, W, H)
    if name == 'corridor':
        box(0, 1.5, 5.5, 1.5 + t)                 # 복도 벽(끝이 트여 U자)
        box(2.5, 2.6, 3.1, 3.2)                   # 상자
        start = (0.8, 0.75, 0.0)
    else:
        # 두 방 크기·모양을 다르게(똑같은 방 두 개면 Cartographer가 루프를 잘못 닫음 — 모의 1차에서 확인)
        box(3.4, 0, 3.4 + t, 1.6); box(3.4, 1.6 + door, 3.4 + t, H)   # 칸막이 x=3.4, 문 y 1.6~(1.6+door)
        box(0, 3.9, 1.0, H)                       # 왼쪽 방 모서리 벽장(L자 방)
        box(1.4, 3.0, 2.0, 3.5)                   # 상자
        box(4.3, 1.0, 4.9, 1.4)                   # 상자
        box(4.6, 3.6, 4.75, 3.75)                 # 기둥
        box(5.4, 2.4, W, 2.5)                     # 오른쪽 방 짧은 벽
        start = (1.0, 1.0, 0.3)
    return g, start


class Mock(Node):
    def __init__(self, a):
        super().__init__('lidar_explore_mock')
        self.a = a
        if a.world == 'project3':
            self.grid, self.col, (self.x, self.y, self.th) = make_world_p3(a.obstacle, not a.no_items)
        else:
            self.grid, (self.x, self.y, self.th) = make_world(a.world, a.door)
            self.col = self.grid
        # 차체 둘레 점(base_footprint 기준): 공식 footprint 사각형 또는 예전 원
        if a.body == 'rect':
            xs, ys = np.arange(-0.205, 0.1251, 0.025), np.arange(-0.16, 0.1601, 0.025)
            self.body = [(x, -0.16) for x in xs] + [(x, 0.16) for x in xs] + \
                        [(-0.205, y) for y in ys] + [(0.125, y) for y in ys]
        else:
            self.body = [(0.16 * math.cos(k * math.pi / 8), 0.16 * math.sin(k * math.pi / 8)) for k in range(16)]
        self.ox, self.oy, self.oth = self.x, self.y, self.th   # odom 원점 = 시작 자세
        self.odx = self.ody = self.odth = 0.0                   # odom 추정(잡음 포함)
        self.vx = self.wz = 0.0
        self.t0_mock = None
        self.cmd_t = 0.0
        self.collisions = 0
        self.dist = 0.0
        self.rng = np.random.default_rng(0)
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_cmd, 10)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tfb = tf2_ros.TransformBroadcaster(self)
        st = tf2_ros.StaticTransformBroadcaster(self)
        st.sendTransform([self.tf('base_footprint', 'imu_link', 0.0, 0.0, 0.07, 0.0),
                          self.tf('base_footprint', 'base_scan', -0.06, 0.0, 0.17, 0.0)])
        self.t_last = time.monotonic()
        self.create_timer(0.02, self.step)
        self.create_timer(0.05, self.pub_odom)
        self.create_timer(0.1, self.pub_scan)
        self.create_timer(2.0, self.report)
        self.ang = np.radians(np.arange(-180, 180, 1.0))
        self.fake_body = [tuple(float(v) for v in t.split(':')) for t in a.fake_body.split(',') if t.strip()]
        self.get_logger().info(f'mock world={a.world} start=({self.x:.2f},{self.y:.2f})')

    def tf(self, parent, child, x, y, z, yaw):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = parent, child
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
        t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return t

    def on_cmd(self, m):
        self.vx, self.wz = m.twist.linear.x, m.twist.angular.z
        if self.t0_mock is None and (abs(self.vx) > 1e-4 or abs(self.wz) > 1e-4):
            self.t0_mock = time.monotonic()
        self.cmd_t = time.monotonic()

    def occ(self, x, y):
        r, c = int(np.floor(y / RES)), int(np.floor(x / RES))
        if r < 0 or c < 0 or r >= self.col.shape[0] or c >= self.col.shape[1]:
            return True
        return self.col[r, c]

    def hits(self, x, y, th):
        cs, sn = math.cos(th), math.sin(th)
        return any(self.occ(x + bx * cs - by * sn, y + bx * sn + by * cs) for (bx, by) in self.body)

    def step(self):
        now = time.monotonic()
        dt, self.t_last = now - self.t_last, now
        if now - self.cmd_t > 0.5:
            self.vx = self.wz = 0.0
        vx, wz = self.vx, self.wz
        if self.a.stuck_after > 0 and self.t0_mock is not None and now - self.t0_mock > self.a.stuck_after:
            vx = wz = 0.0                              # 바퀴가 걸려 안 움직임 흉내(멈춤 감시 시험용)
        nth = self.th + wz * dt
        nx = self.x + vx * dt * math.cos(self.th)
        ny = self.y + vx * dt * math.sin(self.th)
        if (abs(vx) > 1e-4 or abs(wz) > 1e-4) and self.hits(nx, ny, nth):
            self.collisions += 1
            nx, ny, nth = self.x, self.y, self.th          # 회전으로 모서리가 닿아도 막힘
        self.dist += math.hypot(nx - self.x, ny - self.y)
        # odom: 실제 이동에 비례 잡음
        dl = math.hypot(nx - self.x, ny - self.y) * math.copysign(1, vx if vx else 1)
        dth = (nth - self.th) * (1 + self.a.odom_noise * self.rng.standard_normal())   # 막혀 못 돈 만큼은 안 셈
        dl *= (1 + self.a.odom_noise * self.rng.standard_normal())
        self.odth += dth
        self.odx += dl * math.cos(self.odth)
        self.ody += dl * math.sin(self.odth)
        self.x, self.y, self.th = nx, ny, nth

    def pub_odom(self):
        stamp = self.get_clock().now().to_msg()
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'odom', 'base_footprint'
        o.pose.pose.position.x, o.pose.pose.position.y = self.odx, self.ody
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(self.odth / 2), math.cos(self.odth / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = self.vx, self.wz
        self.odom_pub.publish(o)
        t = self.tf('odom', 'base_footprint', self.odx, self.ody, 0.0, self.odth)
        t.header.stamp = stamp
        self.tfb.sendTransform(t)

    def pub_scan(self):
        sx = self.x - 0.06 * math.cos(self.th)
        sy = self.y - 0.06 * math.sin(self.th)
        steps = np.arange(0.12, 3.5, RES)
        a = self.ang + self.th
        xs = sx + np.outer(np.cos(a), steps)
        ys = sy + np.outer(np.sin(a), steps)
        r = np.floor(ys / RES).astype(int)
        c = np.floor(xs / RES).astype(int)
        inside = (r >= 0) & (c >= 0) & (r < self.grid.shape[0]) & (c < self.grid.shape[1])
        hit = np.ones_like(inside)
        hit[inside] = self.grid[r[inside], c[inside]]
        first = np.where(hit.any(axis=1), hit.argmax(axis=1), -1)
        ranges = np.where(first >= 0, steps[np.clip(first, 0, None)], np.inf)
        ranges = ranges + np.where(np.isfinite(ranges), 0.01 * self.rng.standard_normal(len(ranges)), 0)
        for a0, a1, rb in self.fake_body:      # 몸·팔이 찍히는 각도 흉내(라이다 기준 각도, 로봇과 같이 돎)
            d = np.degrees(self.ang)
            sel = (d >= a0) & (d <= a1)
            ranges[sel] = np.minimum(ranges[sel], rb + 0.005 * self.rng.standard_normal(int(sel.sum())))
        m = LaserScan()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_scan'
        m.angle_min, m.angle_max = float(self.ang[0]), float(self.ang[-1])
        m.angle_increment = math.radians(1.0)
        m.scan_time, m.time_increment = 0.1, 0.0
        m.range_min, m.range_max = self.a.range_min, 3.5
        m.ranges = [float(v) for v in ranges]
        self.scan_pub.publish(m)

    def report(self):
        self.get_logger().info(f'true=({self.x:.2f},{self.y:.2f},{math.degrees(self.th):.0f}°) '
                               f'cmd=({self.vx:.2f},{self.wz:.2f}) dist={self.dist:.1f}m collisions={self.collisions}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--world', choices=['rooms', 'corridor', 'project3'], default='rooms')
    ap.add_argument('--obstacle', choices=['none', 'bypass', 'blocking'], default='none', help='project3 장애물 상자')
    ap.add_argument('--no-items', action='store_true', help='project3 받침대 위 물품 없음')
    ap.add_argument('--body', choices=['rect', 'circle'], default='rect', help='충돌 검사 몸 모양')
    ap.add_argument('--door', type=float, default=0.9, help='rooms 칸막이 문 폭 m(좁은 길 시험: 0.78)')
    ap.add_argument('--odom-noise', type=float, default=0.02)
    ap.add_argument('--range-min', type=float, default=0.12, help='LaserScan range_min 값(실물 LDS는 0.05)')
    ap.add_argument('--stuck-after', type=float, default=0.0, help='첫 명령 뒤 이 초가 지나면 로봇이 안 움직임(0=끔, 시험용)')
    ap.add_argument('--fake-body', default='', help='몸 반사 흉내 "a0:a1:r,..."(deg, m) — self_mask 시험용')
    a = ap.parse_args()
    rclpy.init()
    n = Mock(a)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
