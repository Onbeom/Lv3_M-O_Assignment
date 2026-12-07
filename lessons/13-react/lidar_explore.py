#!/usr/bin/env python3
"""라이다만으로 백지 맵 자동 탐색 + Cartographer 지도 저장 (PC에서 실행).

흐름:
  1) 처음 제자리 한 바퀴(지도 씨앗)
  2) 탐색: Cartographer /map에서 프런티어(빈칸과 미탐색의 경계)를 찾아, 가까운 것부터
     지도 위 최단 경로(BFS, 장애물 팽창)를 따라 접근. 라이다 전방이 가까우면 멈추고 돌아감.
  3) 프런티어가 없어지면 지나온 경유점을 역순으로 되짚어 시작점 복귀(같은 구간 재방문
     → Cartographer 루프 클로저). --laps N 이면 경유점 왕복 N회. 재방문 회전은 더 느리게.
  4) 끝: /finish_trajectory → 최적화된 /map을 pgm+yaml로 저장, .pbstream도 저장.

바퀴 명령: /robot_task {"action":"twist","vx","wz"} 10 Hz (Pi pi_exec_cont.py가 자기 시계로 /cmd_vel 발행,
twist lease 0.6 s라 PC가 끊기면 Pi가 바로 정지). PC는 /cmd_vel을 직접 보내지 않음.

속도(사용자 결정 2026-11-30, /scan 10 Hz 실측): 전진 0.08 m/s, 회전 0.20 rad/s(스캔당 1.1°), 재방문 회전 0.15.
스캔이 느려지면(Wi-Fi) 회전 상한을 2°×스캔Hz로 자동으로 낮춤(최저 0.05).

실행 중 입력: p=일시정지/재개, r=지금 복귀 시작, q=끝내고 저장, s=지금 지도 스냅샷 저장. Ctrl+C=정지+스냅샷.
기록: ~/robot_requests/<request_id>.json (request_log.py).
rviz: rviz2 -d lessons/13-react/lidar_explore.rviz  (지도·스캔·궤적·루프 연결선 + /lidar_explore/markers:
      노랑=목표, 하늘색 선=경로(주황=좁은 길), 빨강 점=프런티어, 초록=경유점(보라=교차점), 주황 원=임시 장애물,
      회색=포기한 프런티어, 연보라 선=복귀 경로, 흰 글씨=상태)

예:
  python3 lidar_explore.py                      # 탐색 → 1회 복귀 → 저장(~/lab_map.pgm/yaml/pbstream)
  python3 lidar_explore.py --dry                # 로봇 안 움직이고 프런티어·경로 선택만 출력
  python3 lidar_explore.py --laps 2 --map-out ~/lab_map2
  이어 그리기(남은 곳만): carto_continue.launch.py → carto_start_traj.py → lidar_explore.py --map-out ~/lab_map2
"""
import argparse
import math
import os
import sys
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np
from scipy import ndimage

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import String
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros

sys.path.insert(0, str(Path(__file__).resolve().parent))
from request_log import RequestLog, summarize_ms  # noqa: E402
from self_mask import SelfMask  # noqa: E402

import heapq
import json

INF = float('inf')
FREE_MAX = 25       # 저장 지도(pgm) 기준: 점유확률 0~100 중 이 미만이면 빈칸
OCC_MIN = 65        # 이 이상이면 장애물
# 탐색용 빈칸 기준은 --free-max(기본 50): Cartographer는 한두 번 본 빈칸이 30~49라 25로 자르면
# 빈칸-미탐색 경계(프런티어)가 사라짐 → '장애물보다 빈칸일 확률이 높으면' 빈칸으로 봄.


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


# ---------------------------------------------------------------- 격자 계획
class Grid:
    """OccupancyGrid → numpy. 셀 (r, c) = (y, x). origin 회전은 0으로 가정(Cartographer)."""

    def __init__(self, msg, inflate_m, virtual=(), robot=None, robot_r=0.30, free_max=50):
        info = msg.info
        self.res = info.resolution
        self.ox, self.oy = info.origin.position.x, info.origin.position.y
        self.h, self.w = info.height, info.width
        a = np.asarray(msg.data, dtype=np.int16).reshape(self.h, self.w)
        self.raw = a
        self.unknown = a < 0
        self.free = (a >= 0) & (a < free_max)
        occ = a >= OCC_MIN
        for (x, y, rad) in virtual:            # 막혔던 곳(라이다로 확인) 임시 장애물
            r, c = self.cell(x, y)
            k = int(math.ceil(rad / self.res))
            occ[max(0, r - k):r + k + 1, max(0, c - k):c + k + 1] = True
        # 장애물까지 거리(m) — 팽창 반경을 바꿔 가며(여유 경로 → 좁은 경로) 같은 격자를 다시 씀
        self.dist_m = ndimage.distance_transform_edt(~occ) * self.res if occ.any() \
            else np.full(occ.shape, INF)
        self.robot_near = None
        if robot is not None:
            r0, c0 = self.cell(*robot)
            k = int(robot_r / self.res)
            yy, xx = np.ogrid[:self.h, :self.w]
            self.robot_near = ((yy - r0) ** 2 + (xx - c0) ** 2 <= k * k) & ~occ
        self.use(inflate_m)

    def use(self, inflate_m):
        """통행 가능 = 빈칸 & 장애물에서 inflate_m 이상 떨어짐(+ 로봇 자리)."""
        self.inflate_m = inflate_m
        self.trav = self.free & (self.dist_m >= inflate_m)
        if self.robot_near is not None:
            self.trav |= self.robot_near

    def cell(self, x, y):
        return int((y - self.oy) / self.res), int((x - self.ox) / self.res)

    def world(self, r, c):
        return self.ox + (c + 0.5) * self.res, self.oy + (r + 0.5) * self.res

    def inside(self, r, c):
        return 0 <= r < self.h and 0 <= c < self.w

    def nearest_trav(self, r, c, max_m=0.5):
        """로봇이 팽창 영역 안에 있을 때 가장 가까운 통행 가능 셀."""
        if self.inside(r, c) and self.trav[r, c]:
            return r, c
        k = int(max_m / self.res)
        best, bd = None, INF
        for dr in range(-k, k + 1):
            for dc in range(-k, k + 1):
                rr, cc = r + dr, c + dc
                if self.inside(rr, cc) and self.trav[rr, cc]:
                    d = dr * dr + dc * dc
                    if d < bd:
                        best, bd = (rr, cc), d
        return best

    def bfs(self, start):
        """통행 가능 셀 위 8방향 BFS(대각 비용 √2 근사 없이 층 거리). → dist(셀 수), parent(평탄 인덱스)."""
        h, w = self.h, self.w
        trav = self.trav.ravel()
        dist = np.full(h * w, -1, dtype=np.int32)
        parent = np.full(h * w, -1, dtype=np.int32)
        s = start[0] * w + start[1]
        dist[s] = 0
        q = deque([s])
        nbr = (-w - 1, -w, -w + 1, -1, 1, w - 1, w, w + 1)
        while q:
            i = q.popleft()
            di = dist[i] + 1
            ic = i % w
            for d in nbr:
                j = i + d
                if j < 0 or j >= h * w or abs((j % w) - ic) > 1:
                    continue
                if dist[j] < 0 and trav[j]:
                    dist[j] = di
                    parent[j] = i
                    q.append(j)
        return dist.reshape(h, w), parent

    def dijkstra(self, start, pref_m, k=4.0):
        """좁은 길용: 통행 가능 셀 위 최단 '비용' 경로. 장애물까지 거리가 pref_m보다 가까운 칸은
        가까울수록 비용을 더해(최대 +k) 넓은 곳은 넓게, 좁은 곳(문틀)은 가운데로 지나가게 함.
        → dist(비용, 셀 단위, 못 가면 -1), parent"""
        h, w = self.h, self.w
        trav = self.trav.ravel()
        pen = (k * np.clip((pref_m - self.dist_m) / pref_m, 0.0, 1.0)).ravel()
        dist = np.full(h * w, np.inf)
        parent = np.full(h * w, -1, dtype=np.int32)
        s = start[0] * w + start[1]
        dist[s] = 0.0
        pq = [(0.0, s)]
        nbr = ((-w - 1, 1.414), (-w, 1.0), (-w + 1, 1.414), (-1, 1.0), (1, 1.0),
               (w - 1, 1.414), (w, 1.0), (w + 1, 1.414))
        n = h * w
        while pq:
            di, i = heapq.heappop(pq)
            if di > dist[i]:
                continue
            ic = i % w
            for d, c in nbr:
                j = i + d
                if j < 0 or j >= n or abs((j % w) - ic) > 1 or not trav[j]:
                    continue
                nd = di + c * (1.0 + pen[j])
                if nd < dist[j]:
                    dist[j] = nd
                    parent[j] = i
                    heapq.heappush(pq, (nd, j))
        dist[~np.isfinite(dist)] = -1
        return dist.reshape(h, w), parent

    def path_to(self, parent, goal):
        w = self.w
        i = goal[0] * w + goal[1]
        cells = []
        while i >= 0:
            cells.append((i // w, i % w))
            i = parent[i]
        cells.reverse()
        return [self.world(r, c) for (r, c) in cells[::2]] + [self.world(*cells[-1])]

    def frontiers(self, min_cells, hole_cells, frontier_max=None):
        """빈칸이면서 4-이웃에 미탐색이 있는 셀 → 덩어리 목록 [(cells(r,c 배열), 크기)]."""
        cross = ndimage.generate_binary_structure(2, 1)
        # /map은 지금까지 본 범위만 담음 → 배열 밖도 미탐색으로 보고 1칸 덧대서 가장자리 빈칸도 프런티어로
        unk = np.pad(self.unknown, 1, constant_values=True)
        # 작은 닫힌 미탐색 구멍(로봇 발밑 = 라이다 최소거리 안, 의자 다리 그늘)은 프런티어에서 뺌
        lab_u, nu = ndimage.label(unk, structure=cross)
        if nu:
            sizes = ndimage.sum(unk, lab_u, index=np.arange(1, nu + 1))
            border = set(np.unique(np.concatenate([lab_u[0], lab_u[-1], lab_u[:, 0], lab_u[:, -1]])))
            keep = np.zeros(nu + 1, dtype=bool)
            for k in range(1, nu + 1):
                keep[k] = (k in border) or sizes[k - 1] >= hole_cells
            unk = keep[lab_u]
        near_unknown = ndimage.binary_dilation(unk, structure=cross)[1:-1, 1:-1]
        # 프런티어 쪽 칸은 '장애물 아님'(< frontier_max, 기본 65)으로 봄: 멀리 비스듬히 본 끝 칸은 값이 40~49를
        # 오르내려 빈칸 기준(50)으로 자르면 프런티어가 깜빡임(실물 2차에서 상단 출구 프런티어를 놓친 원인).
        # 도달 가능 여부는 여전히 통행 셀(빈칸<50 + 여유)로 따지므로 길 계획은 그대로.
        side = (self.raw >= 0) & (self.raw < frontier_max) if frontier_max else self.free
        fr = side & near_unknown
        lab, n = ndimage.label(fr, structure=np.ones((3, 3)))
        out = []
        for k in range(1, n + 1):
            rr, cc = np.nonzero(lab == k)
            if len(rr) >= min_cells:
                out.append((rr, cc))
        return out


# ---------------------------------------------------------------- 노드
class LidarExplore(Node):
    def __init__(self, a, log):
        super().__init__('lidar_explore')
        self.a, self.log = a, log
        self.pub = self.create_publisher(String, '/robot_task', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(OccupancyGrid, a.map_topic, self.on_map, map_qos)
        self.tf = tf2_ros.Buffer(cache_time=Duration(seconds=10))
        self.tfl = tf2_ros.TransformListener(self.tf, self)

        # 몸 마스크(--self-mask): 몸·팔이 실제로 찍히는 각도만 그 거리까지 무시, 나머지는 range_min까지 봄
        self.mask = SelfMask(a.self_mask, a.mask_min_r) if a.self_mask else None
        self.mask_reported = False

        # 센서 상태
        self.scan = None
        self.scan_t = 0.0
        self.scan_dt = deque(maxlen=50)
        self.map_msg = None
        self.map_t = 0.0
        self.map_dt = deque(maxlen=200)
        self.map_seq = 0
        self.pose = None              # (x, y, yaw) map 기준
        self.tf_fail = 0
        self.tf_stale = 0
        self.tf_stamp = None
        self.tf_stamp_t = 0.0

        # 탐색 상태
        self.state = 'wait'           # wait|spin|explore|return|done|paused
        self.paused_from = None
        self.goal = None              # (x, y, kind)
        self.goal_rec = None
        self.goal_t0 = 0.0
        self.goal_timeout = 60.0
        self.path = []
        self.path_i = 0
        self.last_plan = 0.0
        self.plan_ms = deque(maxlen=500)
        self.blacklist = []           # [(x, y)]
        self.virtual = []             # [(x, y, rad, t)]
        self.no_frontier = 0
        self.tight = False
        self.nf_seq = -1
        self.frontier_n = 0
        self.crumbs = []              # [(x, y, junction)]
        self.route = deque()          # 복귀 경유점
        self.blocked_since = None
        self.blocks = 0
        self.osc = None               # 근접 회피 ↔ 경로 회전 반복 감시 {t0, x, y, n, in_avoid}
        self.spin_acc = 0.0
        self.spin_best, self.spin_best_t = 0.0, 0.0   # 제자리 회전 진행 감시(멈추면 포기)
        self.turn_dir = 0             # 경로 방향 제자리 회전: 짧은 쪽이 막혀 긴 쪽으로 돌기로 정했으면 ±1
        self.turn_watch = None        # (t, yaw) 경로 방향 제자리 회전 진행 감시
        self.creep = None             # (x, y) 회전 공간 확보용 짧은 전진·후진 시작점
        self.block_hint = None        # (d, b) 막힘 처리 때 임시 장애물 위치(라이다 기준 m, °)
        self.spin_last = None
        self.spin_why = 'start'       # start | verify
        self.verified = False         # '프런티어 없음' 뒤 확인 회전을 했는지
        self.nf_t = 0.0
        self.cmd = (0.0, 0.0)
        self.last_stop_t = 0.0
        self.move_probe = None        # (t_cmd, pose) 명령→움직임 응답 측정
        self.move_lat = []
        self.stats = {'goals_ok': 0, 'goals_fail': 0, 'crumbs_ok': 0, 'crumbs_skip': 0,
                      'blocks': 0, 'wz_capped_loops': 0, 'slam_jumps': 0, 'no_motion': 0,
                      'tight_goals': 0, 'near_stops': 0, 'oscillations': 0, 'spin_skips': 0,
                      'turn_long_way': 0, 'turn_creeps': 0, 'turn_stalls': 0, 'turn_blocked': 0}
        self.req = {'quit': False, 'return': False, 'snapshot': False}
        self.done_reason = None
        self.t_start = time.monotonic()
        self.last_print = 0.0

        self.mk_pub = self.create_publisher(MarkerArray, '/lidar_explore/markers', 1)
        self.fr_pts = []              # 마지막 계획 때 프런티어 셀(world) — rviz 표시용
        self.create_timer(1.0, self.publish_markers)
        self.create_timer(1.0 / a.rate, self.loop)
        self.say(f'lidar_explore 시작: v={a.v} m/s wz={a.wz} rad/s 재방문 wz={a.wz_revisit} '
                 f'laps={a.laps} dry={a.dry} base={a.base_frame}')

    # ---------- 공통 ----------
    def say(self, text):
        print(f'[{time.monotonic() - self.t_start:7.1f}s] {text}', flush=True)
        self.log.event(text)

    def send(self, vx, wz):
        if self.a.dry:
            vx = wz = 0.0
        prev = self.cmd
        idle = abs(vx) + abs(wz) < 1e-6
        if idle and abs(prev[0]) + abs(prev[1]) < 1e-6 and time.monotonic() - self.last_stop_t < 1.0:
            return                      # 계속 멈춰 있으면 stop은 1초에 한 번만(Pi 로그 폭주 방지)
        if idle:
            self.last_stop_t = time.monotonic()
            # 스스로 멈춘 것: 움직임 응답 측정을 접음(안 하면 0.1 s짜리 명령 뒤 일부러 멈춰 있어도 6 s 뒤 헛 no_motion 일시정지 — 모의)
            self.move_probe = None
        self.cmd = (vx, wz)
        if (abs(prev[0]) + abs(prev[1])) < 1e-6 and (abs(vx) + abs(wz)) > 1e-6 and self.pose:
            self.move_probe = (time.monotonic(), self.pose)
        m = String()
        if abs(vx) + abs(wz) < 1e-6:
            m.data = json.dumps({'action': 'stop', 'source': 'lidar_explore', 'request_id': self.log.id})
        else:
            m.data = json.dumps({'action': 'twist', 'vx': round(vx, 3), 'wz': round(wz, 3),
                                 'source': 'lidar_explore'})
        self.pub.publish(m)

    def stop(self):
        self.send(0.0, 0.0)

    def pause(self, why):
        if self.state in ('paused', 'done'):
            return
        self.paused_from, self.state = self.state, 'paused'
        self.last_stop_t = 0.0
        self.stop()
        self.say('일시정지: ' + why)

    # ---------- 센서 ----------
    def on_scan(self, msg):
        now = time.monotonic()
        if self.scan_t:
            self.scan_dt.append(now - self.scan_t)
        self.scan, self.scan_t = msg, now

    def on_map(self, msg):
        now = time.monotonic()
        if self.map_t:
            self.map_dt.append(now - self.map_t)
        self.map_msg, self.map_t = msg, now
        self.map_seq += 1

    def scan_hz(self):
        if len(self.scan_dt) < 5:
            return 0.0
        # 평균 간격 기준: Wi-Fi로 몰려 오면(0.03 s 간격 여러 개 + 3 s 공백) 중앙값은 30 Hz처럼 보임(실물 1차에서 확인)
        return 1.0 / max(1e-3, float(np.mean(self.scan_dt)))

    def update_pose(self):
        try:
            t = self.tf.lookup_transform(self.a.map_frame, self.a.base_frame, Time())
        except Exception:
            self.tf_fail += 1
            return False
        # 얼어붙은 위치 감지: Time() 조회는 Cartographer가 죽어도 마지막 위치를 계속 돌려줌.
        # Pi 시계와 PC 시계가 다를 수 있어 stamp를 PC 시각과 직접 비교하지 않고,
        # stamp가 '더 이상 안 바뀐 지' PC 단조시계로 잼.
        st = (t.header.stamp.sec, t.header.stamp.nanosec)
        now = time.monotonic()
        if st != self.tf_stamp:
            self.tf_stamp, self.tf_stamp_t = st, now
        if now - self.tf_stamp_t > self.a.tf_timeout:
            self.tf_stale += 1
            return False
        tr = t.transform
        new = (tr.translation.x, tr.translation.y, yaw_of(tr.rotation))
        if self.pose is not None:
            jump = math.hypot(new[0] - self.pose[0], new[1] - self.pose[1])
            if jump > self.a.jump_m:          # 0.1 s에 이만큼은 못 움직임 → Cartographer가 위치를 고침(루프 클로저 등)
                self.stats['slam_jumps'] += 1
                msg = f'SLAM 위치 점프 {jump:.2f} m ({self.pose[0]:.2f},{self.pose[1]:.2f})→({new[0]:.2f},{new[1]:.2f})'
                self.last_plan = 0.0
                if jump >= self.a.jump_pause_m:
                    self.pose = new
                    self.pause(msg + ' — 크게 틀어짐(루프 오정합 가능) → 일시정지. rviz로 지도 확인 후 p=재개, q=끝내고 저장')
                    return True
                self.say(msg + ' → 즉시 재계획')
        self.pose = new
        return True

    def scan_lo(self, s):
        """빔별 최소 유효 거리: 마스크가 있으면 각도별, 없으면 self_filter 하나."""
        if self.mask is not None:
            return self.mask.lo(s, self.a.self_filter)
        return max(s.range_min, self.a.self_filter)

    def blind_front(self):
        """±near_ahead_deg(근접 전진 금지 판정 범위)에서 '몸으로 보고 안 보는' 거리의 최대값(근접 정지 하한 계산용)."""
        s = self.scan
        if self.mask is None or s is None:
            return self.a.self_filter
        lo = np.broadcast_to(self.scan_lo(s), (len(s.ranges),))
        ang = s.angle_min + np.arange(len(lo)) * s.angle_increment - math.radians(self.a.front_offset_deg)
        front = np.abs(np.arctan2(np.sin(ang), np.cos(ang))) <= math.radians(self.a.near_ahead_deg)
        return float(lo[front].max()) if front.any() else self.a.self_filter

    def report_mask(self):
        """시작 때 한 번: 마스크로 정해지는 좁은 길 근접 정지 하한을 기록(검토 조건)."""
        self.mask_reported = True
        blind = self.blind_front()
        floor = blind + self.a.v * (1.0 / self.a.rate + 0.3)
        tight = max(min(self.a.near_stop, self.a.inflate - 0.02), floor)
        self.say(f'몸 마스크 {self.mask.path}: ±{self.a.near_ahead_deg:.0f}° 안 최대 무시거리 {blind:.3f} m, '
                 f'좁은 길 하한 {floor:.3f} m → 좁은 길 near_stop {tight:.3f} m (평소 {self.a.near_stop:.2f})')
        self.log.set('self_mask', dict(file=self.mask.path, arm=self.mask.arm, blind_front=round(blind, 3), floor=round(floor, 3), tight_near_stop=round(tight, 3)))
        if floor > self.a.near_stop:
            self.say(f'경고: 좁은 길 하한 {floor:.3f} m > 평소 near_stop {self.a.near_stop:.2f} m — 앞쪽에 크게 잡힌 마스크 구간 확인'
                     f'(좁은 길에서 더 자주 설 수 있음)')
        if self.mask.arm and self.mask.arm != 'home':
            self.say(f'경고: 마스크를 팔 "{self.mask.arm}" 자세로 만듦 — 주행은 home 자세 기준')

    def body_points(self, max_r=0.40):
        """base_link 기준 가까운 스캔 점 (N,2). 몸 마스크·self_filter 반영."""
        s = self.scan
        if s is None:
            return np.zeros((0, 2))
        r = np.asarray(s.ranges, dtype=np.float32)
        ang = s.angle_min + np.arange(len(r)) * s.angle_increment - math.radians(self.a.front_offset_deg)
        ok = np.isfinite(r) & (r > self.scan_lo(s)) & (r <= min(s.range_max, max_r))
        return np.stack([r[ok] * np.cos(ang[ok]) + self.a.lidar_x, r[ok] * np.sin(ang[ok])], axis=1)

    def sweep_hit(self, turn):
        """제자리에서 turn(rad, 부호=방향)만큼 돌 때 footprint(+여유)에 들어오는 스캔 점이 2개 이상이면
        가장 가까운 점 (라이다 기준 거리, 방향°), 아니면 None. 5°씩 돌려 봄."""
        p = self.body_points(self.a.spin_radius + self.a.sweep_margin + 0.05)
        if len(p) < 2:
            return None
        m = self.a.sweep_margin
        x0, x1, hw = self.a.foot_rear - m, self.a.foot_front + m, self.a.foot_half_w + m
        n = max(1, int(abs(turn) / math.radians(5.0)))
        inside = np.zeros(len(p), dtype=bool)
        for k in range(1, n + 1):
            th = turn * k / n
            c, sn = math.cos(-th), math.sin(-th)            # 몸을 th 돌림 = 점을 -th 돌림
            qx = c * p[:, 0] - sn * p[:, 1]
            qy = sn * p[:, 0] + c * p[:, 1]
            inside |= (qx > x0) & (qx < x1) & (np.abs(qy) < hw)
        if inside.sum() < 2:
            return None
        q = p[inside]
        lx, ly = q[:, 0] - self.a.lidar_x, q[:, 1]
        i = int(np.argmin(np.hypot(lx, ly)))
        return float(math.hypot(lx[i], ly[i])), float(math.degrees(math.atan2(ly[i], lx[i])))

    def lane_clear(self, direction, length):
        """차체 폭(+여유) 통로에 스캔 점이 없나. direction +1=앞(앞 끝부터 length), -1=뒤(뒤 끝부터 length)."""
        m = self.a.sweep_margin
        p = self.body_points(max(abs(self.a.foot_rear), self.a.foot_front) + m + length + 0.1)
        if len(p) == 0:
            return True
        if direction > 0:
            sel = (p[:, 0] > self.a.foot_front) & (p[:, 0] <= self.a.foot_front + m + length)
        else:
            sel = (p[:, 0] < self.a.foot_rear) & (p[:, 0] >= self.a.foot_rear - m - length)
        sel &= np.abs(p[:, 1]) < self.a.foot_half_w + m
        return int(sel.sum()) < 2

    def turn_creep(self, hit, wz_max):
        """제자리 회전 공간이 없을 때: 점이 뒤쪽이면 짧게 전진, 앞쪽이면 짧게 후진(최대 creep_max), 안 되면 막힘."""
        x, y, _ = self.pose
        d, b = hit
        if self.creep is None:
            self.creep = (x, y)
            self.stats['turn_creeps'] += 1
            self.say(f'제자리 회전 공간 없음(몸이 {d:.2f} m @ {b:.0f}° 점에 닿음) → '
                     f'{"전진" if abs(b) > 90 else "후진"}해서 공간 만들기(최대 {self.a.creep_max:.2f} m)')
        moved = math.hypot(x - self.creep[0], y - self.creep[1])
        ok = False
        if moved < self.a.creep_max:
            # 통로 검사 길이: 매 주기 다시 보므로 한 주기+응답 지연 동안 갈 거리(최소 5 cm)만 봄.
            # 남은 creep 전체를 보면 뒤에 0.3 m쯤 떨어진 벽에도 '못 감'이 돼 좁은 곳에서 바로 막힘 처리됨(모의)
            left = max(0.05, self.a.creep_v * (1.0 / self.a.rate + 0.5))
            if abs(b) > 90:
                near_d, _ = self.sector_near(0, self.a.near_ahead_deg)
                ok = self.sector_min(0, self.a.front_half) >= self.a.front_stop and near_d >= self.a.near_stop \
                    and self.lane_clear(+1, left)
                v = self.a.creep_v
            else:
                # 뒤 ±30° 거리 + 차체 폭 통로(뒤 모서리는 라이다 기준 180°±41° 약 0.24 m라 ±30°만으로는 못 봄 — 검토)
                ok = self.sector_min(180, 30) >= self.a.creep_rear_clear and self.lane_clear(-1, left)
                v = -self.a.creep_v
        if ok:
            self.send(v, 0.0)
            self.blocked_since = None
            self.turn_watch = None      # creep 동안은 회전 멈춤 감시를 세지 않음(안 하면 긴 creep 뒤 첫 회전에서 헛 'stall')
            return None
        self.stats['turn_blocked'] += 1
        self.say(f'제자리 회전 공간을 못 만듦({moved:.2f} m 움직임) → 막힘 처리')
        self.creep, self.turn_dir, self.turn_watch = None, 0, None
        self.block_hint = (d, b)
        return 'blocked'

    def spin_clearance(self):
        """base_link(회전 중심)에서 가장 가까운 스캔 점까지 거리(3번째 최소)와 방향°. 몸 마스크·self_filter 반영."""
        s = self.scan
        if s is None:
            return INF, 0.0
        r = np.asarray(s.ranges, dtype=np.float32)
        ang = s.angle_min + np.arange(len(r)) * s.angle_increment - math.radians(self.a.front_offset_deg)
        ok = np.isfinite(r) & (r > self.scan_lo(s)) & (r <= s.range_max)
        if ok.sum() < 3:
            return INF, 0.0
        x = r[ok] * np.cos(ang[ok]) + self.a.lidar_x
        y = r[ok] * np.sin(ang[ok])
        d = np.hypot(x, y)
        k = np.argsort(d)[2]
        return float(d[k]), float(np.degrees(np.arctan2(y[k], x[k])))

    def sector_min(self, center_deg, half_deg):
        """라이다 섹터 최소 거리(3번째 최소값으로 단발 노이즈 무시). 0°=정면, 왼쪽 +."""
        s = self.scan
        if s is None:
            return INF
        r = np.asarray(s.ranges, dtype=np.float32)
        ang = s.angle_min + np.arange(len(r)) * s.angle_increment - math.radians(self.a.front_offset_deg)
        d = np.degrees(np.arctan2(np.sin(ang - math.radians(center_deg)), np.cos(ang - math.radians(center_deg))))
        ok = np.isfinite(r) & (r > self.scan_lo(s)) & (r <= s.range_max) & (np.abs(d) <= half_deg)
        v = np.sort(r[ok])
        return float(v[2]) if len(v) >= 3 else INF

    def sector_near(self, center_deg, half_deg):
        """섹터 최소 거리와 그 방향(deg, 3번째 최소값)."""
        s = self.scan
        if s is None:
            return INF, 0.0
        r = np.asarray(s.ranges, dtype=np.float32)
        ang = s.angle_min + np.arange(len(r)) * s.angle_increment - math.radians(self.a.front_offset_deg)
        d = np.degrees(np.arctan2(np.sin(ang - math.radians(center_deg)), np.cos(ang - math.radians(center_deg))))
        ok = np.isfinite(r) & (r > self.scan_lo(s)) & (r <= s.range_max) & (np.abs(d) <= half_deg)
        idx = np.nonzero(ok)[0]
        if len(idx) < 3:
            return INF, 0.0
        k = idx[np.argsort(r[idx])[2]]
        return float(r[k]), float(np.degrees(np.arctan2(np.sin(ang[k]), np.cos(ang[k]))))

    def openings(self):
        """4방향(앞·좌·뒤·우) 중 1.2 m 넘게 트인 방향 수 → 3 이상이면 교차점·방 입구로 봄."""
        n = 0
        for c in (0, 90, 180, -90):
            if self.sector_min(c, 20) > 1.2:
                n += 1
        return n

    # ---------- 계획 ----------
    def grid(self):
        now = time.monotonic()
        self.virtual = [v for v in self.virtual if now - v[3] < self.a.virtual_s]
        return Grid(self.map_msg, self.a.inflate, [(x, y, r) for (x, y, r, _) in self.virtual],
                    robot=self.pose[:2], free_max=self.a.free_max)

    def blacklisted(self, x, y):
        return any(math.hypot(x - bx, y - by) < self.a.blacklist_r for (bx, by) in self.blacklist)

    def plan_frontier(self):
        """가장 좋은 프런티어 선택 + 경로. 여유 팽창(--inflate-pref)으로 먼저, 안 되면 좁은 팽창(--inflate).
        → ((gx, gy), path, d_m, size, tight) | None | 'nostart'"""
        t0 = time.monotonic()
        g = self.grid()
        x, y, _ = self.pose
        fronts = g.frontiers(max(2, int(round(self.a.min_frontier / g.res))),
                             int(self.a.hole_area / (g.res * g.res)), self.a.frontier_max)
        self.fr_pts = [g.world(int(r), int(c)) for rr, cc in fronts for r, c in list(zip(rr, cc))[::2]]
        result, any_start = None, False
        for infl, tight in ((self.a.inflate_pref, False), (self.a.inflate, True)):
            g.use(infl)
            start = g.nearest_trav(*g.cell(x, y))
            if start is None:
                continue
            any_start = True
            dist, parent = g.dijkstra(start, self.a.inflate_pref) if tight else g.bfs(start)
            cands = []
            for rr, cc in fronts:
                # 덩어리 주변(3칸) 중 도달 가능하고 로봇에서 충분히 먼 셀 → 덩어리 가운데에 가장 가까운 셀이 목표
                # (그림자 경계처럼 로봇에서 뻗어 나가는 긴 프런티어는 가장 가까운 끝이 로봇 바로 옆이라 가운데를 노림)
                cxw, cyw = g.world(int(round(rr.mean())), int(round(cc.mean())))
                m = np.zeros_like(g.trav)
                m[rr, cc] = True
                m = ndimage.binary_dilation(m, iterations=3) & (dist >= 0)
                if not m.any():
                    continue
                mr, mc = np.nonzero(m)
                wx, wy = g.ox + (mc + 0.5) * g.res, g.oy + (mr + 0.5) * g.res
                far = np.hypot(wx - x, wy - y) >= self.a.goal_tol + 0.1
                if not far.any():              # 덩어리 전체가 로봇 옆인데 아직 프런티어 = 안 보이는 곳(유리·먼 곳)
                    if not self.blacklisted(cxw, cyw):     # 재계획마다 같은 점이 중복으로 쌓이지 않게
                        self.blacklist.append((cxw, cyw))
                    continue
                mr, mc, wx, wy = mr[far], mc[far], wx[far], wy[far]
                k = int(np.argmin(np.hypot(wx - cxw, wy - cyw)))
                gr, gc = int(mr[k]), int(mc[k])
                gx, gy = float(wx[k]), float(wy[k])
                if self.blacklisted(gx, gy):
                    continue
                d_m = dist[gr, gc] * g.res
                cands.append((d_m - self.a.gain * len(rr) * g.res, gr, gc, gx, gy, d_m, len(rr)))
            if not cands:
                continue
            self.frontier_n = len(cands)
            best = min(cands)
            # 망설임 방지: 지금 목표(근처 후보)가 최선보다 switch_margin 이내로만 나쁘면 계속 감
            if self.goal is not None and self.goal[2] == 'frontier':
                near = [c for c in cands if math.hypot(c[3] - self.goal[0], c[4] - self.goal[1]) < 1.5]
                if near:
                    cur = min(near)
                    if cur[0] <= best[0] + self.a.switch_margin:
                        best = cur
            _, gr, gc, gx, gy, d_m, size = best
            result = ((gx, gy), g.path_to(parent, (gr, gc)), d_m, size, tight)
            break
        self.plan_ms.append(time.monotonic() - t0)
        if result is None:
            self.frontier_n = 0
            if not any_start:
                self.say('계획 실패: 로봇 주변에 통행 가능한 칸이 없음(팽창 반경 확인)')
                return 'nostart'
        return result

    def plan_to(self, gx, gy):
        """경유점까지 경로. 여유 팽창 먼저, 안 되면 좁은 팽창. → (path, d_m, tight) | None"""
        t0 = time.monotonic()
        g = self.grid()
        x, y, _ = self.pose
        out = None
        for infl, tight in ((self.a.inflate_pref, False), (self.a.inflate, True)):
            g.use(infl)
            start = g.nearest_trav(*g.cell(x, y))
            goal = g.nearest_trav(*g.cell(gx, gy), max_m=0.6)
            if start is None or goal is None:
                continue
            dist, parent = g.dijkstra(start, self.a.inflate_pref) if tight else g.bfs(start)
            if dist[goal] >= 0:
                out = (g.path_to(parent, goal), dist[goal] * g.res, tight)
                break
        self.plan_ms.append(time.monotonic() - t0)
        return out

    # ---------- 목표 관리 ----------
    def set_goal(self, xy, path, d_m, kind, info=''):
        self.goal = (xy[0], xy[1], kind)
        self.path, self.path_i = path, 0
        self.goal_t0 = time.monotonic()
        self.goal_p0 = self.pose
        self.goal_timeout = d_m / max(0.02, self.a.v) * 2.5 + 40.0
        self.blocks = 0
        self.osc = None
        self.turn_dir, self.turn_watch, self.creep = 0, None, None
        if self.tight:
            self.stats['tight_goals'] += 1
        self.goal_rec = self.log.step_start(kind, goal=[round(xy[0], 2), round(xy[1], 2)],
                                            path_m=round(d_m, 2), info=info)
        self.say(f'목표({kind}) ({xy[0]:.2f},{xy[1]:.2f}) 경로 {d_m:.2f} m {info}')

    def end_goal(self, result):
        if self.goal is None:
            return
        kind = self.goal[2]
        if self.goal_rec is not None:
            self.log.step_end(self.goal_rec, result)
        if kind == 'frontier':
            failed = result in ('blocked', 'timeout', 'dry_skip')
            self.stats['goals_fail' if failed else 'goals_ok'] += 1
            if failed or result == 'reached':     # 도착했는데도 남은 프런티어는 거기서 안 보이는 곳 → 다시 안 고름
                self.blacklist.append(self.goal[:2])
        else:
            self.stats['crumbs_ok' if result == 'reached' else 'crumbs_skip'] += 1
        self.say(f'목표({kind}) 끝: {result}')
        self.goal, self.path, self.goal_rec = None, [], None

    def start_return(self, why):
        self.end_goal('cancel_for_return') if self.goal else None
        crumbs = list(self.crumbs)
        if self.a.return_mode == 'junctions':
            crumbs = [c for i, c in enumerate(crumbs) if i == 0 or c[2]]
        back = []
        for c in reversed(crumbs):           # 같은 곳을 두 번 지난 경유점은 한 번만
            if c is crumbs[0] or all(math.hypot(c[0] - b[0], c[1] - b[1]) > 0.9 * self.a.crumb for b in back):
                back.append(c[:2])
        if back[-1] != crumbs[0][:2]:
            back.append(crumbs[0][:2])
        fwd = list(reversed(back))
        route = list(back)
        for _ in range(self.a.laps - 1):
            route += fwd[1:] + back[1:]
        self.route = deque(route)
        self.state = 'return'
        self.say(f'복귀 시작({why}): 경유점 {len(self.crumbs)}개(중복 뺀 {len(back)}) → 경로 {len(self.route)}점, laps={self.a.laps}')

    def drop_crumb(self):
        x, y, _ = self.pose
        if not self.crumbs or math.hypot(x - self.crumbs[-1][0], y - self.crumbs[-1][1]) >= self.a.crumb:
            j = self.openings() >= 3
            self.crumbs.append((x, y, j))
            if j:
                self.log.event(f'경유점 #{len(self.crumbs) - 1} 교차점 ({x:.2f},{y:.2f})')

    # ---------- 주행 제어 ----------
    def wz_cap(self, base):
        hz = self.scan_hz()
        if hz <= 0:
            return base
        cap = max(0.05, math.radians(2.0) * hz)
        if cap < base:
            self.stats['wz_capped_loops'] += 1
            return cap
        return base

    def follow(self, wz_max):
        """경로 추종 + 라이다 반응형 회피. → 'reached' | 'blocked' | None."""
        x, y, yaw = self.pose
        gx, gy, _ = self.goal
        if math.hypot(gx - x, gy - y) < self.a.goal_tol:
            return 'reached'
        # 진행 인덱스: 가장 가까운 점(뒤로는 안 감)
        best_i, best_d = self.path_i, INF
        for i in range(self.path_i, min(len(self.path), self.path_i + 40)):
            d = math.hypot(self.path[i][0] - x, self.path[i][1] - y)
            if d < best_d:
                best_i, best_d = i, d
        self.path_i = best_i
        tx, ty = self.path[-1]
        look = min(self.a.lookahead, 0.25) if self.tight else self.a.lookahead   # 좁은 길: 가운데를 바짝 따라감
        for i in range(self.path_i, len(self.path)):
            if math.hypot(self.path[i][0] - x, self.path[i][1] - y) >= look:
                tx, ty = self.path[i]
                break
        err = wrap(math.atan2(ty - y, tx - x) - yaw)

        front = self.sector_min(0, self.a.front_half)
        if abs(err) > math.radians(self.a.turn_in_place_deg):
            # 제자리 회전 전에 차체(footprint)가 쓸고 갈 자리에 스캔 점이 있는지 봄(뒤 모서리가 벽·상자에 걸림 방지)
            turn = err if self.turn_dir == 0 else (err if err * self.turn_dir > 0 else err + self.turn_dir * 2 * math.pi)
            hit = self.sweep_hit(turn)
            if hit is not None and self.turn_dir == 0:
                other = err - math.copysign(2 * math.pi, err)        # 반대쪽(긴 쪽)으로 돌기
                if self.sweep_hit(other) is None:
                    self.turn_dir = 1 if other > 0 else -1
                    self.stats['turn_long_way'] += 1
                    self.say(f'제자리 회전: 짧은 쪽({math.degrees(err):.0f}°)은 몸이 {hit[0]:.2f} m 점에 닿음 → 반대쪽({math.degrees(other):.0f}°)으로')
                    turn, hit = other, None
            if hit is not None:
                return self.turn_creep(hit, wz_max)
            # creep 시작점은 이 회전이 끝날 때(경로 방향을 맞출 때)까지 유지 → 한 번의 회전에 쓴 총 이동을 creep_max로 제한, 로그도 한 번만
            wz = clamp(1.0 * turn, -wz_max, wz_max)
            wmin = min(self.a.wz_min, wz_max)     # 스캔이 느려 상한이 낮아지면 최저치도 상한에 맞춤
            if abs(wz) < wmin:
                wz = math.copysign(wmin, turn)
            self.send(0.0, wz)
            self.blocked_since = None
            if self.osc:
                self.osc['in_avoid'] = False      # 회피에서 경로 쪽으로 다시 도는 중(반복 감시는 유지)
            # 진행 감시: no_motion_s 동안 3° 안 돌면 걸린 것 → 막힘 처리
            now = time.monotonic()
            if self.turn_watch is None or abs(wrap(yaw - self.turn_watch[1])) > math.radians(3.0):
                self.turn_watch = (now, yaw)
            elif now - self.turn_watch[0] > self.a.no_motion_s:
                self.stats['turn_stalls'] += 1
                self.say(f'제자리 회전이 {self.a.no_motion_s:.0f}초 동안 안 됨(걸림?) → 막힘 처리')
                self.turn_watch, self.turn_dir = None, 0
                return 'blocked'
            return None
        self.turn_dir, self.turn_watch, self.creep = 0, None, None

        near_d, near_b = self.sector_near(0, 90)
        # 좁은 길이면 근접 정지를 낮추되, self_filter(0.22, 이 안쪽은 '몸'으로 보고 안 보임)에
        # 한 주기+응답 지연 동안 갈 거리를 더한 값 밑으로는 안 내림(장애물이 보이는 구간을 건너뛰지 않게)
        floor = self.blind_front() + self.a.v * (1.0 / self.a.rate + 0.3)
        near_stop = max(min(self.a.near_stop, self.a.inflate - 0.02), floor) if self.tight else self.a.near_stop
        near = near_d < near_stop
        near_ahead = near and abs(near_b) <= self.a.near_ahead_deg
        if near_ahead and front >= self.a.front_stop and self.blocked_since is None:
            self.stats['near_stops'] += 1
        if front < self.a.front_stop or near_ahead:
            # 정면 ±25°가 가깝거나, 몸 가까이(near-stop) 붙은 것이 ±60° 안이면 전진 금지
            # (전진+회전 중 옆 장애물이 정면으로 들어오거나, 0.22 m 안쪽은 몸으로 보고 무시돼 안 보이게 되는 것 방지)
            # 가까운 것이 있으면 그 반대쪽으로 제자리 회전해 빠져나옴(가만히 서 있으면 영영 못 빠져나옴 — 좁은 문 모의)
            away = -math.copysign(0.5 * wz_max, near_b) if near_ahead else 0.0
            self.send(0.0, away)
            now = time.monotonic()
            # 반복 감시: 회피 회전 → (경로 방향 제자리 회전 → blocked_since 초기화) → 다시 회피 …가 되풀이되면
            # blocked(2 s 연속)·no_motion(회전도 움직임) 둘 다 안 걸려 목표 시한까지 흔들림 → 횟수·시간 상한이면 막힘 처리
            if self.osc is None:
                self.osc = {'t0': now, 'x': x, 'y': y, 'n': 1, 'in_avoid': True}
            elif not self.osc['in_avoid']:
                self.osc['n'] += 1
                self.osc['in_avoid'] = True
            if self.osc['n'] >= self.a.osc_n or now - self.osc['t0'] > self.a.osc_s:
                self.stats['oscillations'] += 1
                self.say(f'근접 회피 반복 {self.osc["n"]}회·{now - self.osc["t0"]:.0f} s '
                         f'(제자리에서 {math.hypot(x - self.osc["x"], y - self.osc["y"]):.2f} m) → 막힘 처리')
                self.osc = None
                return 'blocked'
            if self.blocked_since is None:
                self.blocked_since = now
            elif now - self.blocked_since > self.a.block_s:
                return 'blocked'
            return None
        self.blocked_since = None
        if self.osc:
            self.osc['in_avoid'] = False
            if math.hypot(x - self.osc['x'], y - self.osc['y']) > self.a.osc_clear_m:
                self.osc = None                   # 실제로 빠져나가 전진함 → 반복 감시 해제

        vx = self.a.v * max(0.3, math.cos(err))
        if self.a.front_slow > self.a.front_stop and front < self.a.front_slow:   # 감속(기본 끔)
            vx *= max(0.35, (front - self.a.front_stop) / (self.a.front_slow - self.a.front_stop))
        wz = 1.2 * err
        # 옆이 가까우면 반대쪽으로 살짝
        left, right = self.sector_min(55, 30), self.sector_min(-55, 30)
        if near and wz * near_b > 0:          # 60~90°에 붙은 것: 옆으로 스쳐 지나가되 그쪽으로는 안 꺾음
            wz = -math.copysign(0.3 * wz_max, near_b)
        if left < self.a.side_clear:
            wz -= 0.5 * wz_max * (self.a.side_clear - left) / self.a.side_clear
        if right < self.a.side_clear:
            wz += 0.5 * wz_max * (self.a.side_clear - right) / self.a.side_clear
        self.send(vx, clamp(wz, -wz_max, wz_max))
        return None

    def on_blocked(self):
        """전방이 계속 막힘 → 막힌 지점을 임시 장애물로 넣고 재계획. 반복되면 목표 포기."""
        x, y, yaw = self.pose
        d, b = self.sector_near(0, 90)              # 앞쪽 반원에서 가장 가까운 점(정면 막힘이면 보통 정면)
        if self.block_hint is not None:             # 제자리 회전이 막힌 경우: 몸이 쓸고 갈 자리의 점
            d, b = self.block_hint
            self.block_hint = None
        if not math.isfinite(d):
            d, b = 1.0, 0.0
        d = min(d, 1.0)
        a = yaw + math.radians(b)
        bx, by = x + (d + 0.1) * math.cos(a), y + (d + 0.1) * math.sin(a)
        self.virtual.append((bx, by, 0.15, time.monotonic()))
        self.blocks += 1
        self.stats['blocks'] += 1
        self.blocked_since = None
        self.osc = None
        self.say(f'전방 막힘 {d:.2f} m @ {b:.0f}° → 임시 장애물 ({bx:.2f},{by:.2f}) 넣고 재계획 ({self.blocks}회)')
        if self.blocks >= 3:
            self.end_goal('blocked')
        else:
            self.last_plan = 0.0        # 즉시 재계획

    # ---------- 메인 루프 ----------
    def loop(self):
        now = time.monotonic()
        if self.req['snapshot']:
            self.req['snapshot'] = False
            self.save_map(self.a.map_out + '_snapshot')
        if self.req['quit'] and self.state != 'done':
            self.finish('user_quit')
            return
        if self.state in ('done', 'paused'):
            self.stop()
            return

        if self.mask is not None and not self.mask_reported and self.scan is not None:
            self.report_mask()

        # 센서·TF 확인
        have_pose = self.update_pose()
        scan_age = now - self.scan_t if self.scan_t else INF
        map_age = now - self.map_t if self.map_t else INF
        if self.scan is None or self.map_seq < 2 or not have_pose or scan_age > self.a.scan_timeout \
                or map_age > self.a.map_timeout:
            self.stop()
            if now - self.last_print > 2.0:
                self.last_print = now
                tf_s = 'ok' if have_pose else ('멈춤(위치 갱신 없음, Cartographer 확인)'
                                              if self.tf_stamp and now - self.tf_stamp_t > self.a.tf_timeout else '없음')
                self.say(f'대기(정지): scan={"ok" if self.scan else "없음"}(나이 {scan_age:.1f}s) '
                         f'map={"ok" if self.map_msg else "없음"}(나이 {map_age:.1f}s) tf={tf_s}'
                         f'({self.a.map_frame}->{self.a.base_frame})')
            return
        self.log_scan_age(scan_age)
        self.check_move_probe()
        if self.state == 'paused':          # 점프·무응답으로 방금 일시정지됨
            self.stop()
            return

        if self.state == 'wait':
            self.state = 'spin' if self.a.spin else 'explore'
            self.crumbs.append((self.pose[0], self.pose[1], True))   # 시작점 = 경유점 0
            self.say(f'센서 준비 완료(스캔 {self.scan_hz():.1f} Hz). 시작점 ({self.pose[0]:.2f},{self.pose[1]:.2f})')
            self.spin_last = self.pose[2]

        if self.state == 'spin':
            self.spin_acc += wrap(self.pose[2] - self.spin_last)   # 부호 있게: 뒤로 흔들린 만큼은 빼기
            self.spin_last = self.pose[2]
            if self.spin_best_t == 0.0:
                self.spin_best, self.spin_best_t = self.spin_acc, now
            elif self.spin_acc > self.spin_best + math.radians(3.0):
                self.spin_best, self.spin_best_t = self.spin_acc, now
            why = None
            if not self.a.dry:
                cd, cb = self.spin_clearance()
                if cd < self.a.spin_radius + self.a.spin_margin:
                    # 제자리 회전하면 차체 모서리(외접원 반경)가 닿을 수 있음(모의: 확인 회전 중 뒤 모서리가 상자에 걸려 계속 돎)
                    why = f'회전 반경 안 장애물 {cd:.2f} m @ {cb:.0f}° (외접원 {self.a.spin_radius:.2f}+{self.a.spin_margin:.2f})'
                elif now - self.spin_best_t > self.a.no_motion_s:
                    why = f'{self.a.no_motion_s:.0f}초 동안 회전이 안 늘어남(걸림?)'
            if why is not None:
                self.stop()
                self.stats['spin_skips'] += 1
                self.state, self.last_plan, self.spin_best_t = 'explore', 0.0, 0.0
                if self.spin_why == 'verify':
                    self.verified, self.no_frontier, self.nf_seq = True, 0, self.map_seq
                self.say(f'{"확인 회전" if self.spin_why == "verify" else "처음 한 바퀴"} 그만둠({math.degrees(self.spin_acc):.0f}° 돎): {why}'
                         ' → 탐색 계속')
                self.status(now)
                return
            if self.spin_acc >= 2 * math.pi or self.a.dry:
                self.spin_best_t = 0.0
                self.stop()
                self.state = 'explore'
                self.last_plan = 0.0
                if self.spin_why == 'verify':
                    self.verified, self.no_frontier, self.nf_seq = True, 0, self.map_seq
                    self.say('확인 회전 끝 → 프런티어 다시 확인')
                else:
                    self.say('제자리 한 바퀴 끝 → 탐색')
            else:
                self.send(0.0, self.wz_cap(self.a.wz))
            self.status(now)
            return

        if self.req['return'] and self.state == 'explore':
            self.req['return'] = False
            self.start_return('사용자 r')

        if self.state == 'explore':
            self.drop_crumb()
            if self.goal is None or now - self.last_plan > self.a.replan_s:
                self.last_plan = now
                p = self.plan_frontier()
                if p == 'nostart':
                    self.stop()
                elif p is None:
                    if self.goal is None:
                        self.stop()
                        # 새 지도마다, 그리고 1.5 s 이상 간격으로만 셈(지도·스캔이 몰려 와 1초에 3번 세고 끝난 실물 1차 문제)
                        if self.map_seq != self.nf_seq and now - self.nf_t >= self.a.done_gap_s:
                            self.nf_seq, self.nf_t = self.map_seq, now
                            self.no_frontier += 1
                            self.say(f'프런티어 없음 ({self.no_frontier}/{self.a.done_maps}, 지도 #{self.map_seq}'
                                     f'{", 확인 회전 후" if self.verified else ""})')
                        if self.no_frontier >= self.a.done_maps and not self.verified and self.a.verify_spin:
                            # 바로 끝내지 않고 제자리 한 바퀴 돌며 지도를 새로 채운 뒤 다시 봄
                            self.say('프런티어 없음 → 확인 회전(한 바퀴) 후 다시 확인')
                            self.state, self.spin_why = 'spin', 'verify'
                            self.spin_acc, self.spin_last = 0.0, self.pose[2]
                            return
                        if self.no_frontier >= self.a.done_maps:
                            left = len(self.blacklist)
                            self.say('프런티어 없음 → 탐색 끝' + (f' (포기·도달 후 제외한 프런티어 {left}곳 — '
                                     '막힘·좁은 길로 못 간 곳이 있으면 지도에서 미탐색으로 남음)' if left else ''))
                            if self.a.laps > 0:
                                self.start_return('탐색 완료')
                            else:
                                self.finish('explored')
                            return
                    elif self.goal is not None:
                        self.end_goal('frontier_gone')
                else:
                    self.no_frontier = 0
                    self.verified = False          # 새 프런티어가 나왔으니 다음에 끝낼 땐 다시 확인 회전
                    xy, path, d_m, size, self.tight = p
                    if self.goal is None or math.hypot(xy[0] - self.goal[0], xy[1] - self.goal[1]) > 1.5:
                        if self.goal is not None:
                            self.end_goal('switched')
                        self.set_goal(xy, path, d_m, 'frontier',
                                      f'(덩어리 {size}칸, 후보 {self.frontier_n}{", 좁은 길" if self.tight else ""})')
                    else:                       # 같은 프런티어가 물러난 것 → 조용히 갱신
                        self.goal = (xy[0], xy[1], 'frontier')
                        self.path, self.path_i = path, 0
                        if math.hypot(self.pose[0] - self.goal_p0[0], self.pose[1] - self.goal_p0[1]) > 0.3:
                            self.goal_t0, self.goal_p0 = now, self.pose      # 진행 중이면 시한 연장
                            self.goal_timeout = d_m / max(0.02, self.a.v) * 2.5 + 40.0
            if self.goal is not None and not self.a.dry:
                self.drive(self.wz_cap(self.a.wz))
            elif self.a.dry and self.goal is not None:
                self.goal_dry_check()

        elif self.state == 'return':
            if self.goal is None:
                if not self.route:
                    self.say('시작점 복귀 끝')
                    self.finish('explored_and_returned')
                    return
                gx, gy = self.route.popleft()
                r = self.plan_to(gx, gy)
                if r is None:
                    self.stats['crumbs_skip'] += 1
                    self.say(f'경유점 ({gx:.2f},{gy:.2f}) 경로 없음 → 건너뜀')
                    return
                self.tight = r[2]
                self.set_goal((gx, gy), r[0], r[1], 'revisit', f'(남은 {len(self.route)}{", 좁은 길" if r[2] else ""})')
                self.last_plan = now
            elif now - self.last_plan > self.a.replan_s:
                self.last_plan = now
                r = self.plan_to(self.goal[0], self.goal[1])
                if r is not None:
                    self.path, self.path_i, self.tight = r[0], 0, r[2]
            if self.goal is not None:
                if self.a.dry:
                    self.goal_dry_check()
                else:
                    self.drive(self.wz_cap(self.a.wz_revisit))
        self.status(now)

    def drive(self, wz_max):
        res = self.follow(wz_max)
        if res == 'reached':
            self.stop()
            self.end_goal('reached')
            self.last_plan = 0.0
        elif res == 'blocked':
            self.stop()
            self.on_blocked()
        elif time.monotonic() - self.goal_t0 > self.goal_timeout:
            self.stop()
            self.end_goal('timeout')

    def goal_dry_check(self):
        """--dry: 움직이지 않으므로 목표를 하나 보여 준 뒤 블랙리스트 처리해 다음 후보를 봄."""
        if time.monotonic() - self.goal_t0 > 3.0:
            self.end_goal('dry_skip')

    def status(self, now):
        if now - self.last_print < 1.0:
            return
        self.last_print = now
        x, y, yaw = self.pose
        g = f'goal=({self.goal[0]:.2f},{self.goal[1]:.2f}) d={math.hypot(self.goal[0] - x, self.goal[1] - y):.2f}' \
            if self.goal else 'goal=-'
        print(f'  [{self.state}] pose=({x:.2f},{y:.2f},{math.degrees(yaw):.0f}°) {g} '
              f'front={self.sector_min(0, self.a.front_half):.2f} cmd=({self.cmd[0]:.2f},{self.cmd[1]:.2f}) '
              f'scan={self.scan_hz():.1f}Hz frontiers={self.frontier_n} crumbs={len(self.crumbs)}', flush=True)

    # ---------- rviz 표시 (/lidar_explore/markers, frame map) ----------
    def publish_markers(self):
        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()

        def mk(ns, mid, mtype, rgba, scale, pts=None, pose=None, text=None):
            m = Marker()
            m.header.frame_id, m.header.stamp = self.a.map_frame, stamp
            m.ns, m.id, m.type = ns, mid, mtype
            pts = pts or []
            need = 2 if mtype == Marker.LINE_STRIP else 1
            if (mtype in (Marker.LINE_STRIP, Marker.POINTS, Marker.SPHERE_LIST) and len(pts) < need) or \
                    (mtype in (Marker.SPHERE, Marker.TEXT_VIEW_FACING) and pose is None):
                m.action = Marker.DELETE
                arr.markers.append(m)
                return
            m.action = Marker.ADD
            m.pose.orientation.w = 1.0
            if pose is not None:
                m.pose.position.x, m.pose.position.y, m.pose.position.z = pose
            m.scale.x = m.scale.y = m.scale.z = scale
            if mtype == Marker.TEXT_VIEW_FACING:
                m.scale.z, m.text = 0.15, text or ''
            m.color.r, m.color.g, m.color.b, m.color.a = rgba
            m.points = [Point(x=float(x), y=float(y), z=0.02) for x, y in pts]
            arr.markers.append(m)

        g = self.goal
        mk('goal', 0, Marker.SPHERE, (1.0, 0.9, 0.0, 0.9), 0.15, pose=(g[0], g[1], 0.05) if g else None)
        mk('path', 0, Marker.LINE_STRIP, (1.0, 0.5, 0.0, 0.9) if self.tight else (0.0, 0.8, 1.0, 0.9), 0.03,
           pts=list(self.path[self.path_i:]) if g else [])
        mk('frontier', 0, Marker.POINTS, (1.0, 0.1, 0.1, 0.9), 0.05, pts=self.fr_pts if self.state == 'explore' else [])
        mk('crumbs', 0, Marker.SPHERE_LIST, (0.1, 0.9, 0.1, 0.9), 0.10, pts=[c[:2] for c in self.crumbs if not c[2]])
        mk('crumbs', 1, Marker.SPHERE_LIST, (0.9, 0.1, 0.9, 0.9), 0.12, pts=[c[:2] for c in self.crumbs if c[2]])
        mk('route', 0, Marker.LINE_STRIP, (0.6, 0.6, 1.0, 0.6), 0.02,
           pts=([self.goal[:2]] if g else []) + list(self.route) if self.state == 'return' else [])
        mk('virtual', 0, Marker.SPHERE_LIST, (1.0, 0.4, 0.0, 0.6), 0.30, pts=[v[:2] for v in self.virtual])
        mk('blacklist', 0, Marker.POINTS, (0.5, 0.5, 0.5, 0.9), 0.08, pts=self.blacklist)
        if self.pose:
            txt = f'{self.state}' + (f' {self.goal[2]}' if g else '') + (' (좁은 길)' if self.tight and g else '')
            mk('text', 0, Marker.TEXT_VIEW_FACING, (1.0, 1.0, 1.0, 1.0), 0.15,
               pose=(self.pose[0], self.pose[1], 0.4), text=txt)
        self.mk_pub.publish(arr)

    # ---------- 응답속도 ----------
    def log_scan_age(self, age):
        if not hasattr(self, '_ages'):
            self._ages = deque(maxlen=3000)
        self._ages.append(age)

    def check_move_probe(self):
        if self.move_probe is None or self.pose is None:
            return
        t0, p0 = self.move_probe
        moved = math.hypot(self.pose[0] - p0[0], self.pose[1] - p0[1]) > 0.01 or \
            abs(wrap(self.pose[2] - p0[2])) > math.radians(1.0)
        if moved:
            self.move_lat.append(time.monotonic() - t0)
            self.move_probe = None
        elif time.monotonic() - t0 > self.a.no_motion_s:
            self.move_probe = None
            self.stats['no_motion'] += 1
            self.pause(f'명령을 {self.a.no_motion_s:.0f}초 보냈는데 위치가 안 바뀜 → 일시정지. '
                       'Pi 실행기(pi_exec_cont)·ROS_DOMAIN_ID·diff_drive 활성·배터리 확인 후 p로 재개')

    def metrics(self):
        return {
            'scan_hz': round(self.scan_hz(), 2),
            'scan_interval': summarize_ms(self.scan_dt),
            'scan_age_at_control': summarize_ms(getattr(self, '_ages', [])),
            'map_update_interval': summarize_ms(self.map_dt),
            'plan_time': summarize_ms(self.plan_ms),
            'cmd_to_motion': summarize_ms(self.move_lat),
            'tf_lookup_fail': self.tf_fail,
            'tf_stale_loops': self.tf_stale,
            **self.stats,
            'blacklisted': len(self.blacklist),
            'crumbs': len(self.crumbs),
            'junctions': sum(1 for c in self.crumbs if c[2]),
            'elapsed_s': round(time.monotonic() - self.t_start, 1),
        }

    # ---------- 끝내기·저장 ----------
    def finish(self, reason):
        self.end_goal('cancel') if self.goal else None
        self.stop()
        self.state = 'done'
        self.done_reason = reason
        self.say(f'끝: {reason}')

    def save_map(self, base):
        if self.map_msg is None:
            self.say('저장 실패: /map 없음')
            return None
        base = os.path.expanduser(base)
        Path(base).parent.mkdir(parents=True, exist_ok=True)
        m = self.map_msg
        a = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        img = np.full(a.shape, 205, dtype=np.uint8)
        img[(a >= 0) & (a < FREE_MAX)] = 254
        img[a >= OCC_MIN] = 0
        img = np.flipud(img)
        with open(base + '.pgm', 'wb') as f:
            f.write(f'P5\n# lidar_explore {self.log.id}\n{m.info.width} {m.info.height}\n255\n'.encode())
            f.write(img.tobytes())
        o = m.info.origin.position
        Path(base + '.yaml').write_text(
            f'image: {Path(base).name}.pgm\nmode: trinary\nresolution: {m.info.resolution}\n'
            f'origin: [{o.x}, {o.y}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
        np.savez_compressed(base + '_raw.npz', data=a.astype(np.int8), res=m.info.resolution,
                            origin=[o.x, o.y], pose=list(self.pose or ()), crumbs=np.array(self.crumbs, dtype=float))
        cell = m.info.resolution ** 2
        known = float((a >= 0).sum()) * cell
        free_saved = float(((a >= 0) & (a < FREE_MAX)).sum()) * cell
        free_explore = float(((a >= 0) & (a < self.a.free_max)).sum()) * cell
        self.say(f'지도 저장: {base}.pgm/.yaml ({m.info.width}x{m.info.height}) 관측 {known:.1f} m², '
                 f'빈칸: 저장 기준(<{FREE_MAX}) {free_saved:.1f} m² / 탐색 기준(<{self.a.free_max}) {free_explore:.1f} m²')
        return base


def stdin_thread(node):
    keys = {'r': 'return', 'q': 'quit', 's': 'snapshot'}
    for line in sys.stdin:
        c = line.strip().lower()[:1]
        if c == 'p':
            if node.state == 'paused':
                node.state = node.paused_from or 'explore'
                node.move_probe = None
                node.spin_best_t = 0.0                 # 일시정지 시간을 '회전 안 늘어남'으로 세지 않게
                if node.pose is not None:
                    node.spin_last = node.pose[2]      # 일시정지 중 바뀐 yaw를 회전 누적에 한 번에 더하지 않게
                node.last_plan = 0.0
                node.say(f'재개 → {node.state}')
            elif node.state != 'done':
                node.pause('사용자 p (p로 재개)')
        elif c in keys:
            node.req[keys[c]] = True


def call(node, srv_type, name, req, timeout=10.0):
    cli = node.create_client(srv_type, name)
    if not cli.wait_for_service(timeout_sec=3.0):
        node.say(f'서비스 없음: {name}')
        return None
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
    return fut.result()


def finalize(node, a, log):
    """finish_trajectory → 최적화된 지도 기다렸다 저장 → pbstream."""
    for _ in range(5):
        node.last_stop_t = 0.0
        node.stop()
        rclpy.spin_once(node, timeout_sec=0.05)
    if a.dry:
        node.save_map(a.map_out + '_dry')
        return
    if a.finish:
        from cartographer_ros_msgs.srv import FinishTrajectory, WriteState, GetTrajectoryStates
        seq0 = node.map_seq
        tid = a.trajectory_id
        if tid < 0:     # 자동: ACTIVE 궤적(이어 그리기면 1 이상, 처음이면 0)
            st = call(node, GetTrajectoryStates, '/get_trajectory_states', GetTrajectoryStates.Request(), 10.0)
            act = [i for i, s in zip(st.trajectory_states.trajectory_id, st.trajectory_states.trajectory_state)
                   if s == 0] if st is not None else []
            tid = max(act) if act else 0
        r = call(node, FinishTrajectory, '/finish_trajectory', FinishTrajectory.Request(trajectory_id=tid), 30.0)
        node.say(f'finish_trajectory({tid}): {getattr(r, "status", None)}')
        t_end = time.monotonic() + a.finish_wait
        while time.monotonic() < t_end and node.map_seq < seq0 + 2:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.save_map(a.map_out)
        pb = os.path.expanduser(a.map_out) + '.pbstream'
        r = call(node, WriteState, '/write_state',
                 WriteState.Request(filename=pb, include_unfinished_submaps=True), 30.0)
        node.say(f'write_state {pb}: {getattr(r, "status", None)}')
    else:
        node.save_map(a.map_out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--v', type=float, default=0.08, help='전진 m/s')
    ap.add_argument('--wz', type=float, default=0.20, help='회전 rad/s(탐색)')
    ap.add_argument('--wz-revisit', type=float, default=0.15, help='회전 rad/s(복귀·재방문)')
    ap.add_argument('--wz-min', type=float, default=0.08, help='제자리 회전 최저 rad/s(모터 멈춤 방지)')
    ap.add_argument('--laps', type=int, default=1, help='탐색 후 경유점 왕복 횟수(0=복귀 없이 저장)')
    ap.add_argument('--return-mode', choices=['crumbs', 'junctions'], default='crumbs',
                    help='crumbs=지나온 경유점 전부, junctions=교차점·방 입구만')
    ap.add_argument('--crumb', type=float, default=0.8, help='경유점 간격 m')
    ap.add_argument('--no-spin', dest='spin', action='store_false', help='처음 한 바퀴 생략')
    ap.add_argument('--inflate-pref', type=float, default=0.35, help='먼저 쓰는 여유 팽창 m(벽에서 떨어져 다님)')
    ap.add_argument('--inflate', type=float, default=0.25, help='여유 경로가 없을 때 쓰는 최소 팽창 m(좁은 길)')
    ap.add_argument('--switch-margin', type=float, default=0.8,
                    help='새 프런티어 점수가 지금 목표보다 이 m 이상 좋아야 바꿈(망설임 방지)')
    ap.add_argument('--min-frontier', type=float, default=0.30, help='프런티어 최소 길이 m')
    ap.add_argument('--free-max', type=int, default=50, help='탐색용 빈칸 기준(지도 값 0~100 중 미만)')
    ap.add_argument('--frontier-max', type=int, default=OCC_MIN,
                    help='프런티어 판정 때 빈칸 쪽 기준(지도 값 미만). 기본 65=장애물 아님. 50이면 예전 방식')
    ap.add_argument('--hole-area', type=float, default=0.25, help='이보다 작은 닫힌 미탐색 구멍은 무시 m²')
    ap.add_argument('--gain', type=float, default=0.3, help='큰 프런티어 가산(점수=거리-gain×길이)')
    ap.add_argument('--goal-tol', type=float, default=0.30)
    ap.add_argument('--lookahead', type=float, default=0.35)
    ap.add_argument('--turn-in-place-deg', type=float, default=40.0, help='이보다 크게 틀어지면 제자리 회전')
    ap.add_argument('--front-half', type=float, default=25.0, help='전방 섹터 ±deg')
    ap.add_argument('--front-stop', type=float, default=0.40, help='PC 쪽 전방 정지 m(Pi 0.30보다 먼저)')
    ap.add_argument('--front-slow', type=float, default=0.0,
                    help='PC 쪽 감속 시작 m(0=끔). Pi가 이미 0.30~0.70 m 감속 → 둘 다 켜면 곱해져 0.01 m/s까지 느려짐')
    ap.add_argument('--near-stop', type=float, default=0.27,
                    help='앞쪽 반원(±90°)에 이보다 가까우면 전진 금지(제자리 회전만). self-filter보다 커야 함')
    ap.add_argument('--near-ahead-deg', type=float, default=60.0,
                    help='near-stop 안의 것이 이 각도 안이면 전진 금지+반대로 회전, 밖(~90°)이면 그쪽으로 안 꺾고 지나감')
    ap.add_argument('--side-clear', type=float, default=0.30)
    ap.add_argument('--self-filter', type=float, default=0.22, help='이 거리 이하는 로봇 몸/팔로 보고 무시(--self-mask 없을 때)')
    ap.add_argument('--self-mask', default='',
                    help='각도별 몸 마스크 JSON(self_mask.py capture). 주면 --self-filter 대신 씀(팔 home 자세 전용)')
    ap.add_argument('--mask-min-r', type=float, default=0.12,
                    help='마스크 밖 빔도 이보다 가까우면 버림(라이다→차체 가장자리 최소 약 0.15 m, LDS range_min 0.05 근처 잡음 거름)')
    ap.add_argument('--front-offset-deg', type=float, default=0.0, help='라이다 0°가 정면이 아니면 보정')
    ap.add_argument('--block-s', type=float, default=2.0, help='전방 막힘이 이 시간 지속되면 재계획')
    ap.add_argument('--osc-n', type=int, default=4,
                    help='근접 회피 회전에 이 횟수 다시 들어가면(사이에 경로 방향 회전) 막힘 처리')
    ap.add_argument('--osc-s', type=float, default=15.0, help='근접 회피 반복이 이 시간 넘게 이어지면 막힘 처리')
    ap.add_argument('--osc-clear-m', type=float, default=0.20, help='반복 시작점에서 이만큼 전진해 벗어나면 감시 해제')
    ap.add_argument('--virtual-s', type=float, default=90.0, help='임시 장애물 유지 시간')
    ap.add_argument('--blacklist-r', type=float, default=0.4)
    ap.add_argument('--done-maps', type=int, default=3, help='새 지도 이만큼 연속 프런티어 없으면 탐색 끝(확인 회전 후)')
    ap.add_argument('--done-gap-s', type=float, default=1.5, help='프런티어 없음을 셀 때 최소 간격 s')
    ap.add_argument('--no-verify-spin', dest='verify_spin', action='store_false',
                    help='프런티어 없음 뒤 확인 회전 없이 바로 끝냄')
    ap.add_argument('--jump-m', type=float, default=0.3, help='한 주기 위치 변화가 이보다 크면 SLAM 점프로 기록')
    ap.add_argument('--jump-pause-m', type=float, default=1.0, help='이보다 큰 SLAM 점프면 일시정지')
    ap.add_argument('--replan-s', type=float, default=5.0, help='목표·경로 다시 계산 간격 s(사용자 12-01: 3→5, 경로가 너무 자주 바뀜)')
    ap.add_argument('--no-motion-s', type=float, default=6.0, help='명령 후 이 시간 안 움직이면 경고+일시정지')
    ap.add_argument('--spin-radius', type=float, default=0.26, help='제자리 회전 때 차체가 쓰는 반경(공식 footprint 외접원)')
    ap.add_argument('--spin-margin', type=float, default=0.03, help='제자리 한 바퀴(처음·확인) 중 이 여유 안에 뭐가 있으면 그만둠')
    ap.add_argument('--lidar-x', type=float, default=-0.024, help='base_link 기준 라이다 x(URDF scan_joint)')
    ap.add_argument('--foot-front', type=float, default=0.125, help='footprint 앞 끝 x(base_link 기준, nav2_lab_params와 같음)')
    ap.add_argument('--foot-rear', type=float, default=-0.205, help='footprint 뒤 끝 x')
    ap.add_argument('--foot-half-w', type=float, default=0.16, help='footprint 반폭')
    ap.add_argument('--sweep-margin', type=float, default=0.03, help='경로 방향 제자리 회전 때 footprint 여유')
    ap.add_argument('--creep-v', type=float, default=0.04, help='회전 공간 만들기 전진·후진 속도 m/s')
    ap.add_argument('--creep-max', type=float, default=0.20, help='회전 공간 만들기 최대 이동 m(넘으면 막힘 처리)')
    ap.add_argument('--creep-rear-clear', type=float, default=0.35, help='후진할 때 뒤 ±30° 라이다 거리 최소값')
    ap.add_argument('--tf-timeout', type=float, default=1.0, help='map->base 위치가 이 시간 안 바뀌면 정지')
    ap.add_argument('--map-timeout', type=float, default=10.0, help='/map이 이 시간 안 오면 정지')
    ap.add_argument('--scan-timeout', type=float, default=0.5, help='스캔이 이보다 오래 안 오면 정지')
    ap.add_argument('--rate', type=float, default=10.0, help='제어·명령 Hz(Pi twist lease 0.6 s)')
    ap.add_argument('--map-topic', default='/map')
    ap.add_argument('--map-frame', default='map')
    ap.add_argument('--base-frame', default='base_footprint')
    ap.add_argument('--map-out', default='~/lab_map', help='저장 경로(확장자 없이)')
    ap.add_argument('--no-finish', dest='finish', action='store_false', help='finish_trajectory 안 함')
    ap.add_argument('--trajectory-id', type=int, default=-1,
                    help='끝낼 Cartographer 궤적 번호(-1=ACTIVE 자동, 이어 그리기 때 1 이상)')
    ap.add_argument('--finish-wait', type=float, default=8.0, help='finish 후 최적화 지도 기다리는 초')
    ap.add_argument('--max-time', type=float, default=0.0, help='전체 제한 시간 s(0=없음)')
    ap.add_argument('--dry', action='store_true', help='명령은 stop만 보내고 계획만 출력')
    a = ap.parse_args()

    log = RequestLog('lidar SLAM explore', 'lidar_explore', environment=os.environ.get('WAFFLE_ENV', 'real'),
                     input_source='lidar', meta={k: v for k, v in vars(a).items()})
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = LidarExplore(a, log)
    threading.Thread(target=stdin_thread, args=(node,), daemon=True).start()
    print(f'request_id={log.id}  (p=일시정지 r=복귀 q=끝+저장 s=스냅샷, Ctrl+C=정지+스냅샷)', flush=True)
    result = None
    try:
        while rclpy.ok() and node.state != 'done':
            rclpy.spin_once(node, timeout_sec=0.05)
            if a.max_time and time.monotonic() - node.t_start > a.max_time:
                node.finish('max_time')
        result = node.done_reason
        finalize(node, a, log)
    except KeyboardInterrupt:
        result = 'interrupted'
        node.say('Ctrl+C → 정지')
        try:
            for _ in range(5):
                node.last_stop_t = 0.0
                node.stop()
                rclpy.spin_once(node, timeout_sec=0.05)
            node.save_map(a.map_out + '_snapshot')
        except Exception as e:  # noqa: BLE001
            print('정지 중 오류:', e)
    finally:
        m = node.metrics()
        log.set('metrics', m)
        log.finish(result)
        print('지표:', json.dumps(m, ensure_ascii=False), flush=True)
        print(f'기록: {log.path}', flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
