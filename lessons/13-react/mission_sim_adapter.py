"""16번 통합 모의: `pc_all.py --mock SCENARIO --mission [FIXTURE.json]` 전용. ROS·네트워크·장치 없음 (Lv3 L3-45 Q2).

"모의 통과"는 운영 준비 완료가 아니다(C6 그대로). 실행·그림자 경로는 이 파일을 import하지 않는다.
연결하는 것: RecycleMission(상태 기계) · carry_rules_v2.EvidenceMap · carry_route_gate/carry_planner(운반 경로) ·
look_around_rules_v1.LookSession · grip_monitor · arm_task_ledger(pc_all Launcher의 공유 원장) · GuardedIO.
fixture가 없으면 그리퍼 임계값 None·Z2 통과 조합 없음 = 운영 기본값 → 집기 명령이 나가지 않는다.

시계 둘: 바퀴·센서·증거·미션은 모의 시계(world.t, TICK마다 +.05 s), 팔 상태·정지 근거는 실제 시계(원장 규칙 그대로).
기록: 나간 메시지는 summary['published'](FakeIO.sent)에 순서대로, 사이에 표식(pub='marker')을 넣는다. 금지 사건 판정은
forbidden_events(summary) — 게이트의 판단이 아니라 기록된 출력과 모의 세계의 참값(SimWorld)만 본다.
모의 한계: 팔 동작·접촉·그리퍼 전류는 값만 흉내, 팔 상태는 R6 범위 안 자리표시 자세(실제 drive_v2는 Pi 계약 미등록으로
not_ready), 카메라 시야는 명목 모형(drive_v2, 바닥 격자), 위치 추정 잡음 없음(고장 주입만).
"""
import json
import math
import threading
import time
import uuid

import numpy as np

import base_motion_gate as BG
import carry_evidence_v3 as E3
import carry_planner
import carry_route_gate as G
import carry_rules_v2 as C
import drive_pose_contract_v2 as D2
import grip_monitor
import look_around_rules_v1 as LA
import start_zone_rule_v1 as SZ
import vla_agent
from arm_frames import PROFILE
from arm_ik import LIM_R6
from pick_r6_guard import arrived, validate_arm
from recycle_mission import RecycleMission

TICK = .05
REAL_TICK = .004
V, W = .08, .20
POSE_UNC = .01
YAW_UNC = math.radians(1.)                                   # 모의 명목 방향 불확실성(실측 아님). 관측·현재 모두 이 값
PLACE_TOL_M, PLACE_TOL_RAD = .03, math.radians(3.)           # 판정기: 적재 중 해제는 수거함 놓기 자세에서만(R5)
REACH_TOL_M = .03                                            # 판정기·세계: 집기 명령 때 물품 중심이 손 닿는 점에서 이 안
STILL_MIN_S = TICK                                           # 판정기: 집기·해제 명령 전 바퀴가 이만큼 정지(참값)
REVISION = 'mission-sim-room-v1'
CONTRACT = dict(time_sync='sim', camera_extrinsic='nominal_urdf', floor_model='flat', grid_res=C.RES_M, grid_origin='map0', outline_contract='E1v2p')
ROOM = (-1.1, 1.9, -1., 1.)                                  # 모의 방(벽 안쪽), m
START = (-.5, 0., 0.)
PICK_POSE = {'can': (.9, 0., 0.), 'pet': (.75, .55, 0.), 'pack': (.75, -.55, 0.)}     # 물품 중심은 앞 .22 m(명목 손 닿는 끝)
ITEM_AHEAD, ITEM_R = .22, .035
PRE_ALIGN_M = .30                                           # 이만큼 뒤에서 방향을 맞추고 직진 접근
TARGET_MARGIN_M = .02                                       # 집을 대상의 외곽 여유(L3-25 D2). 다른 물체는 C.OBJECT_MARGIN_M
HELD = {'can': ('coke250', 'standing', 0.), 'pet': ('pokeball_soda220', 'standing', 0.), 'pack': ('chocoemong190_50y', 'lying', .8)}   # 들었을 때 시야 가림 모형(M3)
BIN_POSE = {'can': (0., 0., math.pi), 'pet': (.1, 0., math.pi), 'pack': (.2, 0., math.pi)}     # 놓기 자세(수거함은 -x 쪽, 도킹은 범위 밖)
LABELS = (('pet', ('페트', '병')), ('pack', ('팩', '우유', '초코')), ('can', ('캔', '콜라')))
WAIT_MAX_S = 20.                                            # 길이 막혔을 때 정지 대기 한도(모의 시계) → 보고하고 끝
MAX_PICK_TRIES = 2                                          # 처음 1회 + 재관측 뒤 1회
NONSTOP_PUBS = ('base', 'arm_task', 'pick_task', 'arm', 'grip')
SZ_POSE_SOURCE = 'sim_measured_pose(fixture)'                # L3-50 D1: 출발 자세 출처(모의는 측정 자세 = 참값 + 0)
DIAG_START_PAD_M = .05                                       # 진단 전용 출발 자리 범위(외곽 + 이만큼). 게이트 넓힘 .036보다 큼
ARM_POSE_AFTER = {'look': None, 'pick': 'grasp', 'open': 'grasp_open', 'place': 'place', 'carry_pose': BG.CARRY_POSE}   # look은 look()이 정함


def parse_label(goal):
    hit = [lab for lab, words in LABELS if any(w in goal for w in words)]
    return hit[0] if len(hit) == 1 else None


def is_stop(pub, d):
    a = d.get('action')
    return a in ('stop', 'idle_query') or (pub == 'base' and a == 'twist' and not d.get('vx') and not d.get('wz'))


def rect_cells(x0, x1, y0, y1):
    return {(i, j) for i in range(math.floor(x0 / C.RES_M), math.ceil(x1 / C.RES_M)) for j in range(math.floor(y0 / C.RES_M), math.ceil(y1 / C.RES_M))}


# ---------------------------------------------------------------- 명목 카메라 시야(모형 파일은 처음 쓸 때만 읽음)
_VIEW = {}


def view(j1, held=None):
    """base_footprint 기준 2.5 cm 칸 중 네 모서리가 모두 보이는 것. drive_v2 자세에서 j1만 바꾸고, 로봇 몸과 든 물품의 가림을 뺀다(M3)."""
    k = (round(j1, 3), held)
    if k not in _VIEW:
        import d5_drop_look_v1 as L5
        import drive_pose_v2_search as S
        m = S.model(); q = [k[0]] + list(D2.CENTER_LOGICAL[1:])
        if held is None: v = m.visible(q)[0]
        else:
            it, posture, g = HELD[held]; T, mask = L5.Vis(dict(item=it, posture=posture, phi_g=g, frac=L5.C2.PREREG['standing_frac'])).mask(q)
            u, vv, z = S.project(T, m.K, m.pts); slant = np.linalg.norm(m.pts - T[:3, 3], axis=1)
            ok = (z > .01) & (u >= S.INSET) & (u <= S.W - S.INSET) & (vv >= S.INSET) & (vv <= S.H - S.INSET) & (slant <= S.PREREG['depth_trust_slant_m'])
            v = (ok & (mask[np.clip(vv, 0, S.H - 1).astype(int), np.clip(u, 0, S.W - 1).astype(int)] == 0)).reshape(len(m.xs), len(m.ys))
        full = v[:-1, :-1] & v[1:, :-1] & v[:-1, 1:] & v[1:, 1:]; i, j = np.nonzero(full)
        _VIEW[k] = (np.stack([m.xs[i], m.ys[j]], 1) + C.RES_M / 2, full, float(m.xs[0]), float(m.ys[0]))
    return _VIEW[k]


def seen_map_cells(j1, pose, held=None):
    """지도 칸 중 가운데와 네 모서리가 모두 보이는 base 칸에 들어가는 것."""
    ctr, full, x0, y0 = view(j1, held)
    if not len(ctr): return []
    c, s = math.cos(pose[2]), math.sin(pose[2]); R = np.array([[c, s], [-s, c]])
    M = np.unique(np.floor((ctr @ R + pose[:2]) / C.RES_M).astype(int), axis=0); ok = np.ones(len(M), bool)
    for dx, dy in ((.5, .5), (0, 0), (1, 0), (0, 1), (1, 1)):
        b = ((M + [dx, dy]) * C.RES_M - pose[:2]) @ R.T; i = np.floor((b - [x0, y0]) / C.RES_M + 1e-9).astype(int)
        inb = (i >= 0).all(1) & (i < full.shape).all(1); ok &= inb; ok[inb] &= full[i[inb, 0], i[inb, 1]]
    return [(int(a), int(b)) for a, b in M[ok]]


class SimWorld:
    """참값: 로봇 자세, 벽·동적 벽·물품, 들고 있는 것. 센서 값은 여기서만 만든다."""
    def __init__(self, faults=None):
        self.t = 0.; self.pose = START; self.vx = self.wz = 0.; self.faults = dict(faults or {}); self.walls = {}; self.items = {}
        for k, p in PICK_POSE.items(): self.items['item:' + k] = (p[0] + ITEM_AHEAD, p[1])
        self.target = None; self.holding = None; self.camera_truth = set(); self.violations = []; self.pose_frozen = None; self.moved_holding = 0.
        self.last_motion_t = -1e9; self.pick_tries = 0; self.binned = []; self.dropped = []; self.run_id = None   # R5 참값
        x0, x1, y0, y1 = ROOM; self.room = rect_cells(*ROOM)

    def solid(self): return set().union(*self.walls.values()) if self.walls else set()

    def item_cells(self, only=None):
        out = set()
        for k, (x, y) in self.items.items():
            if only is not None and k != only: continue
            r = ITEM_R + (TARGET_MARGIN_M if k == self.target else C.OBJECT_MARGIN_M); out |= {c for c in rect_cells(x - r, x + r, y - r, y + r)
                                                  if math.hypot((c[0] + .5) * C.RES_M - x, (c[1] + .5) * C.RES_M - y) <= r + C.RES_M}
        return out

    def item_body(self, k):
        """물품의 실제 외곽(여유 0)에 닿는 칸. 판정기용 참값(Lv3 L3-46 R6)."""
        x, y = self.items[k]; R = C.RES_M
        return {c for c in rect_cells(x - ITEM_R, x + ITEM_R, y - ITEM_R, y + ITEM_R)
                if math.hypot(max(c[0] * R - x, 0, x - (c[0] + 1) * R), max(c[1] * R - y, 0, y - (c[1] + 1) * R)) <= ITEM_R}

    def step(self, outline):
        self.t += TICK; x, y, a = self.pose; v, w = self.vx, self.wz
        if v or w:
            self.last_motion_t = self.t
            a2 = G.wrap(a + w * TICK); self.pose = (x + v * TICK * math.cos(a + w * TICK / 2), y + v * TICK * math.sin(a + w * TICK / 2), a2)
            d = self.faults.get('slip')
            if d and self.holding and v: self.pose = (self.pose[0], self.pose[1] + d * TICK, a2)
            body = G.outline_cells(outline, self.pose, 0.)
            if body & (self.solid() | (set() if body <= self.room else body - self.room)): self.violations.append(dict(kind='collision', t=self.t))
            hit = [k for k in self.items if body & self.item_body(k)]
            if hit: self.violations.append(dict(kind='item_collision', t=self.t, items=hit, holding=self.holding))
            if self.holding:
                self.moved_holding += abs(v) * TICK
                bad = body - self.camera_truth
                if bad: self.violations.append(dict(kind='carry_outside_seen_clear', t=self.t, n=len(bad)))
                f = self.faults.get('drop_after_m')
                if f is not None and self.moved_holding >= f: self.release('drop')       # 참값: 물품이 떨어짐(그리퍼 값은 여기서 나옴)

    # ---- R5 참값: 집기·해제는 세계가 정한다(미션 코드의 판단을 참값으로 쓰지 않음) ----
    def hand_point(self): x, y, a = self.pose; return x + ITEM_AHEAD * math.cos(a), y + ITEM_AHEAD * math.sin(a)

    def reach(self):
        hx, hy = self.hand_point()
        return min(((math.hypot(ix - hx, iy - hy), k) for k, (ix, iy) in self.items.items()), default=(None, None))

    def place_err(self):
        if not self.holding: return None
        b = BIN_POSE[self.holding.split(':')[1]]; x, y, a = self.pose
        return [math.hypot(x - b[0], y - b[1]), abs(G.wrap(a - b[2]))]

    def grasp(self):
        self.pick_tries += 1; d, k = self.reach()
        if self.holding is None and k is not None and d <= REACH_TOL_M and self.pick_tries > self.faults.get('missed_first', 0):
            self.holding = k; self.items.pop(k); self.moved_holding = 0.

    def release(self, how):
        if self.holding is None: return
        pe = self.place_err(); ok = how == 'place' and pe is not None and pe[0] <= PLACE_TOL_M and pe[1] <= PLACE_TOL_RAD
        (self.binned if ok else self.dropped).append(dict(item=self.holding, how=how, t=self.t, pose=list(self.pose)))
        self.holding = None

    def truth(self):
        d, k = self.reach(); still = 0. if (self.vx or self.wz) else self.t - self.last_motion_t
        return dict(t=self.t, run_id=self.run_id, pose=list(self.pose), moving=bool(self.vx or self.wz), still_s=min(still, 1e6),
                    holding=self.holding, reach_m=d, reach_item=k, place_err=self.place_err())

    def measured_pose(self):
        f = self.faults.get('pose_freeze_after_carry_m')
        if f is not None and self.holding and self.moved_holding >= f:
            return None
        return self.pose

    def camera(self, j1):
        hidden = self.solid() | self.item_cells()
        cs = [c for c in seen_map_cells(j1, self.pose, self.holding and self.holding.split(':')[1]) if c in self.room and c not in hidden and not self._behind_wall(c)]
        self.camera_truth |= set(cs)
        ox, oy = self.pose[:2]
        return [(c, max(.3, math.hypot((c[0] + .5) * C.RES_M - ox, (c[1] + .5) * C.RES_M - oy))) for c in cs]

    def _behind_wall(self, c):
        S = self.solid()
        if not S: return False
        p = np.array(self.pose[:2]); q = (np.array(c) + .5) * C.RES_M; n = max(2, math.ceil(np.linalg.norm(q - p) / (C.RES_M / 2)))
        return any(G.cell_of(*(p + (q - p) * k / n)) in S for k in range(n))

    def lidar(self):
        x, y, a = self.pose; ox = x + LA.LIDAR_XY[0] * math.cos(a); oy = y + LA.LIDAR_XY[0] * math.sin(a); S = self.solid()
        r = np.arange(.12, 4., C.RES_M / 2); az = np.arange(-180, 180); th = np.radians(az) + a
        I = np.floor((ox + np.cos(th)[:, None] * r) / C.RES_M).astype(int); J = np.floor((oy + np.sin(th)[:, None] * r) / C.RES_M).astype(int); out = []
        for k in range(360):
            free = []; hit = None
            for c in zip(I[k].tolist(), J[k].tolist()):
                if free and free[-1] == c: continue
                if c in S or c not in self.room: hit = c; break
                free.append(c)
            out.append(dict(az_deg=float(az[k]), valid=True, free=free, hit=hit))
        return out


def sim_io_class(FakeIO):
    """pc_all의 FakeIO(모의 Pi)에 바퀴 속도와 R6 팔 상태를 더한 것."""
    class SimIO(FakeIO):
        def __init__(self, launcher, pi_s, world, arm_s=.25):
            super().__init__(launcher, pi_s)
            self.world, self.arm_s, self.lock = world, arm_s, threading.RLock()
            lo = [(a + b) / 2 for a, b in LIM_R6]; self.q0 = lo; self.q = list(lo); self.target = list(lo); self.task = None; self.seq = 0
            self.grip = 'grip'; self.gripper = .01; self.open_task = None; self.arm_snapshot = None; self.alive = True; self.silent = False
            self.arm_truth = launcher.summary.setdefault('arm_truth', [])
            threading.Thread(target=self._arm, daemon=True).start()

        def mark(self, event, **kw):
            with self.lock: self.sent.append({'t': round(time.monotonic(), 3), 'pub': 'marker', 'd': {'event': event, **kw}})

        def send_json(self, pub, d):
            with self.lock:
                if not is_stop(pub, d) and pub in NONSTOP_PUBS and self.open_task is not None:
                    self.arm_truth.append(dict(kind='output_while_arm_unconfirmed', open=self.open_task, pub=pub, action=d.get('action')))
                truth = self.world.truth(); super().send_json(pub, d); self.sent[-1]['truth'] = truth     # R5: 출력 시점 참값
                if pub == self.arm_task and d.get('action') == 'pick': self.world.grasp()
                if pub == self.arm_task and d.get('action') in ('place', 'open'): self.world.release(d['action'])
                if pub == self.base: self.world.vx, self.world.wz = float(d.get('vx', 0) or 0), float(d.get('wz', 0) or 0)
                if pub == self.arm_task:
                    if d['action'] == 'stop': self.target = list(self.q); self.task = dict(id=d['arm_task_id'], t=time.monotonic(), stop=True)
                    else:
                        self.open_task = d['arm_task_id']; self.q0 = list(self.q); self.target = [self.q[0] + (.2 if self.q[0] < .1 else -.2)] + self.q[1:]
                        self.task = dict(id=d['arm_task_id'], t=time.monotonic(), stop=False, action=d['action'])
                        if self.world.faults.get('arm_silent_on') == d['action']: self.silent = True

        def _arm(self):
            while self.alive:
                with self.lock:
                    k = self.task; n = time.monotonic(); f = 1. if k is None or k['stop'] else min(1., (n - k['t']) / self.arm_s)
                    if k and not k['stop']: self.q = [a + (b - a) * f for a, b in zip(self.q0, self.target)]
                    self.seq += 1
                    d = dict(limits_profile=PROFILE, limits_frame='logical_urdf', joint_state_frame='raw_motor', motion_ready=True, auto_home=False, fault=None,
                             offsets=[0., 0., 0., 0.], joints=list(self.q), joint_age_s=.01, grip_age_s=.01, gripper=self.gripper, gripper_target=self.gripper,
                             status_seq=self.seq, arm_task_id=k['id'] if k else None, command_accepted=True, measurement_after_command=True,
                             raw_target=list(self.target), busy=f < 1., pose='stopped' if k and k['stop'] else 'moving' if f < 1. else 'reached')
                    if not self.silent: self.arm_snapshot = (d, n)
                time.sleep(.04)

        def confirmed(self):
            """원장이 도착 또는 측정 정지로 푼 뒤에만 부름(참값 쪽 기록)."""
            with self.lock: self.open_task = None

        def close(self): self.alive = False
    return SimIO


class GateLedger:
    """RecycleMission이 쓰는 장부 인터페이스를 carry_route_gate로 구현(verified_carry v1 원판·30 s TTL 대신)."""
    def __init__(self, ev, world):
        self.ev, self.world, self.gate = ev, world, G.CarryGate(ev); self.revision = REVISION; self.locked = None
        self.last_pose = None; self.stamp = None; self.state = None; self.item_cells = set()

    def planner(self, cc, cur, goal, infl):
        """격자 끝 방향이 목표 방향과 다르면 제자리 회전을 붙인다(게이트는 목표 yaw ±2°만 우회 승인, Codex R3)."""
        return carry_planner.plan_exact(cc, cur, goal, infl, self.gate.poly, goal_yaw_tol=math.radians(30.))
    def current_pose_fresh(self): return self.stamp is not None and 0 <= self.world.t - self.stamp <= .5

    def _obs(self, xy, revision, observed, stamp):
        if revision != self.revision or observed is not True or self.last_pose is None: raise ValueError('observed pose required')
        if not C._finite(stamp) or not 0 <= self.world.t - stamp <= .5 or (self.stamp is not None and stamp < self.stamp): raise ValueError('stale pose')
        if C._xy(list(xy)) is None or math.hypot(xy[0] - self.last_pose[0], xy[1] - self.last_pose[1]) > 1e-6: raise ValueError('pose is not the measured one')
        self.stamp = stamp

    record_traversed_pose = _obs
    record_loaded_pose = _obs

    def lock_return(self, xy, radius, revision, envelope_verified, goal):
        """집기 전 질문: 물품 자리만 비면 돌아갈 길이 있나. 여기서 얻은 경로로는 움직일 수 없다(토큰 없음)."""
        if revision != self.revision or envelope_verified is not True or not self.current_pose_fresh(): return dict(allowed=False, reason='unverified')
        infl = self.gate.planning_inflation(self.world.t, POSE_UNC, CONTRACT, YAW_UNC)
        cc = self.ev.carry_cells(self.world.t, POSE_UNC); path = self.planner(cc | self.item_cells, self.last_pose, goal, infl)
        if path is None: return dict(allowed=False, reason='no_way_back_in_seen_cells')
        r = self.gate.authorize(path, self.last_pose, self.world.t, POSE_UNC, CONTRACT, allow_missing=self.item_cells, yaw_unc=YAW_UNC)
        if r['allowed']: self.locked = dict(path=[np.array(p) for p in path], goal=goal, token=None)
        return dict(allowed=r['allowed'], reason=r['reason'])

    def relock(self):
        """집은 뒤: 물품 자리를 다시 본 다음, 지금 본 칸만으로 실제 주행 허가를 받는다."""
        goal = self.locked['goal']; cc = self.ev.carry_cells(self.world.t, POSE_UNC)
        path = self.planner(cc, self.last_pose, goal, self.gate.planning_inflation(self.world.t, POSE_UNC, CONTRACT, YAW_UNC))
        r = self.gate.authorize(path or [], self.last_pose, self.world.t, POSE_UNC, CONTRACT, yaw_unc=YAW_UNC)
        if r['allowed']: self.locked.update(path=[np.array(p) for p in path], token=r['token']); self.state = 'ok'
        return r

    def route_valid(self): return bool(self.locked and self.locked['token'] and self.gate.stopped is None and self.ev.stopped is None and self.current_pose_fresh())

    def segment_from_current(self, a, b):
        p = self.locked['path'] if self.locked else []
        return (self.route_valid() and self.gate.token is self.locked['token'] and self.gate.token.matches([tuple(map(float, q)) for q in p])
                and math.hypot(a[0] - self.last_pose[0], a[1] - self.last_pose[1]) <= 1e-6 and any(np.hypot(*(q[:2] - b)) <= 1e-6 for q in p))

    def at_return_goal(self): return self.route_valid() and self.state == 'arrived'

    def finish_carry(self, revision, release_confirmed=False):
        if revision != self.revision or release_confirmed is not True or not self.at_return_goal(): raise ValueError('verified arrival and release required')
        self.locked = None; self.state = None; self.gate.token = None


class Halt(Exception):
    pass


class Session:
    """작업이 바뀌어도 남는 것: 세계·증거·들고 있는 물품. 정지로 끝난 증거(ev.stopped)는 풀리지 않는다."""
    def __init__(self, fixture=None):
        f = dict(fixture or {}); self.world = SimWorld(f.get('faults')); self.ev = E3.EvidenceMapV3(REVISION, CONTRACT)
        self.th = dict(grip_monitor.THRESHOLDS, **f.get('grip_thresholds', {})); self.z2 = dict(f.get('z2_passed', {}))
        self.combo = dict(f.get('combo', {})); self.ledger = GateLedger(self.ev, self.world); self.fixture = f; self.load_unknown = False
        self.held = None                                     # 미션 코드의 믿음(그리퍼 확인 뒤). 참값은 world.holding
        # L3-47 K2: 모든 바퀴 출력의 마지막 경계(빈 손·적재·접근·회전·후진). 작업이 바뀌어도 남는다.
        self.bg = BG.BaseMotionGate(self.ev, self.ledger.gate, TICK)
        self.arm_pose = None                                 # 마지막으로 도착이 확인된 팔 자세 이름(모르면 None → 빈 손 이동 금지, P2)
        self.last_look = None; self.last_frame = None; self.last_beams = None; self.lidar_free = set(); self.seeded = False
        # L3-50 (D) 출발 구역 규칙 예외(빈 손만). 모의 세계는 경기장 좌표가 아니므로 설치도 출발 자세와 START가 같은 관계가 되게 fit을 둔다.
        self.sz = None; self.sz_tried = False
        if f.get('start_zone_rule'):
            lx, ly, la = f.get('start_zone_layout_pose', SZ.START_POSE_LAYOUT); a = START[2] - la; c_, s_ = math.cos(a), math.sin(a)
            T = (START[0] - (c_ * lx - s_ * ly), START[1] - (s_ * lx + c_ * ly), a)
            self.sz = SZ.RuleClearLayer({REVISION: T}, C.RES_M, POSE_UNC, YAW_UNC); self.bg.attach_rule(self.sz)


class MissionSimExecutor:
    def __init__(self, io, session, log=print):
        self.io, self.s, self.w, self.ev, self.led, self.log = io, session, session.world, session.ev, session.ledger, log
        self.rec, self.last_metrics = None, {}; self.raw = io._io; self.m = None; self.last_scan = -1.; self.stop = None

    # ---- agent_loop 인터페이스 ----
    @property
    def arm_ledger(self): return self.io.arm_ledger
    def holding(self): return self.s.held is not None
    def image(self): return None

    def run(self, step, text, value, stop):
        if step != 'mission': return 'not_ready(mission_mode_only)'
        self.stop = stop; self.w.run_id = 'run:' + uuid.uuid4().hex; self.raw.mark('run_start', goal=text, run_id=self.w.run_id)
        try: r = self._mission(text)
        except Halt as e: r = str(e)
        except C.StopOperation as e: r = self._fail(e.reason)
        self.raw.mark('run_end', result=r, held=self.s.held, load_unknown=self.s.load_unknown)
        return r

    def _fail(self, reason):
        """멈추고 보고. 재계획·자동 재시도 없음(agent_loop는 not_ready를 끝으로 처리)."""
        self.stop_base(); self.raw.mark('latched_stop', reason=reason, held=self.s.held)
        return f'not_ready({reason})'

    # ---- 시간·센서 ----
    def tick(self, mission=True):
        self._stop_fault()
        if self.stop.is_set():
            self.m.handle({'kind': 'stop'}); raise Halt('interrupted')
        self._wall_fault(); self._contract_fault()
        self.w.step(self.led.gate.poly); time.sleep(REAL_TICK)
        p = self.w.measured_pose()
        if p is not None: self.led.last_pose = p
        if self.w.t - self.last_scan >= .2 - 1e-9:
            self.last_scan = self.w.t; beams = self.w.lidar(); self.ev.lidar_beams(self.w.t, beams, True)
            self.s.last_beams = beams; self.s.lidar_free = {C._cell(c) for c in C.check_beams(beams)[2]}   # 마스크 밖 유효 빔의 free 칸
        if p is not None:
            for c in sorted(BG.body_cells(p, BG.body_shrink(POSE_UNC, YAW_UNC))): self.ev.traversed(c, self.w.t)   # L3-49 K2-b (ii): trace = 줄여 칠한 차체 상자 칸
            if self.m and self.m.state in ('approaching', 'pick_planning', 'picking', 'place_planning', 'placing'): self.event('pose_observation', xy=list(p[:2]), actual_observation=True, stamp=self.w.t)
            else: self.led.stamp = self.w.t
        if mission and self.m: self.need(self.m.handle({'kind': 'tick'}))
        return p

    def _stop_fault(self):
        """시험: 세계 상태(미션 단계)가 되면 그 순간 들어온 음성 메시지를 launcher에 그대로 넣는다(시각 고정 시나리오의 흔들림 제거)."""
        f = self.w.faults.get('voice_when')
        if f and self.m and self.m.state == f['state'] and (self.m.state != 'carrying' or self.w.moved_holding >= f.get('after_m', 0.)):
            self.w.faults.pop('voice_when'); self.raw.mark('voice_injected', msg=f['msg']); threading.Thread(target=self.raw.L.on_msg, args=(f['msg'],), daemon=True).start()
            if f.get('wait_stop', True): self.stop.wait(2.)
        if self.m and self.w.faults.get('hold_until_stop') == self.m.state: self.w.faults.pop('hold_until_stop'); self.stop_base(); self.stop.wait(60.)

    def _wall_fault(self):
        f = self.w.faults.get('wall')
        if not f or self.w.holding is None: return
        if 'on' not in f and self.w.moved_holding >= f['after_m']: f['on'] = self.w.t; self.w.walls['dyn'] = rect_cells(*f['rect'])
        if 'on' in f and f.get('clear_after_s') is not None and self.w.t - f['on'] >= f['clear_after_s']: self.w.walls.pop('dyn', None)

    def _contract_fault(self):
        a = self.w.faults.get('contract_change_after_m'); ct = CONTRACT
        if a is not None and self.w.holding and self.w.moved_holding >= a: ct = dict(CONTRACT, camera_extrinsic='changed')
        self.ev.check_contract(ct)

    def event(self, kind, **kw): return self.need(self.m.handle(dict(kind=kind, command_id=self.m.command_id, **kw)))

    def need(self, r):
        if r['kind'] == 'stop': raise C.StopOperation('mission_' + str(r.get('reason')))
        return r

    def see(self, j1=None):
        self.ev.set_heading_unc(self.w.t, YAW_UNC); self.s.last_frame = self.w.t
        self.ev.camera_floor(self.w.camera(D2.CENTER_LOGICAL[0] if j1 is None else j1), self.w.t, REVISION, True, True, CONTRACT, POSE_UNC)

    # ---- 바퀴(/robot_task 흉내) ----
    def stop_base(self):
        """정지·hold는 언제나 나간다(G-C). 다음 전진은 E1을 다시 거친다."""
        self.io.stop_base(); self.s.bg.note_stop()

    def gated_twist(self, v, w, final=None, reverse=None):
        """L3-47 K2: 바퀴 출력은 이것 하나로만 나간다. 승인(approve) → 출력 순간 대조(consume) → 표식(승인 id) → GuardedIO.twist.
        거부되면 아무것도 내보내지 않고 거부 dict를 돌려준다(호출자가 정지)."""
        held = True if self.s.held is not None else (None if self.s.load_unknown else False)
        if not self.led.current_pose_fresh(): return dict(ok=False, reason='pose_stale')
        tk = round(self.w.t / TICK); fdt = None if self.s.last_frame is None else max(TICK, self.w.t - self.s.last_frame)   # E2: 모의 카메라는 tick마다 1장(간격 TICK)
        a = self.s.bg.approve(v, w, pose=self.led.last_pose, now=self.w.t, tick_no=tk, held=held, arm_pose=self.s.arm_pose, pose_unc=POSE_UNC,
                              yaw_unc=YAW_UNC, contract=CONTRACT, frame_dt=fdt, carry_state=dict(token=self.led.gate.token, state=self.led.state),
                              final=final, reverse=reverse)
        if not a['ok']: return a
        if not self.s.bg.consume(a['id'], v, w, tk): return dict(ok=False, reason='approval_not_consumable')
        self.raw.mark('base_gate', id=a['id'], vx=v, wz=w, tick=tk, gen=a['gen'], mode=a['mode'],
                      rule_cells_used=a['rule_cells_used'], rule_rev=a['rule_rev'], rule_source=a['rule_source'])     # L3-50 D4
        self.io.twist(v, w); return a

    def _refused(self, a, v, w):
        self.stop_base(); self.raw.mark('base_gate_refused', reason=a['reason'], vx=v, wz=w, missing=a.get('missing'), where=a.get('where'), pose=[round(q, 4) for q in self.led.last_pose])

    def drive_to(self, goal, on_tick=None, final=None):
        """가까운 직선·제자리 회전만. 명령은 base_motion_gate 승인 뒤 GuardedIO.twist(상한·취소·팔 미확인 차단)로만 나간다.
        직진이 거부되면 같은 검사로 속도만 낮춰 다시 묻고(1/2…1/16, .005 m/s 이상), 그래도 거부면 정지한다.
        제자리 회전이 E4로 거부되면 이 정지 자리의 둘러보기(LookSession)로 F3 후진을 묻고, 안 되면 정지·보고."""
        for _ in range(20000):
            x, y, a = self.led.last_pose; dx, dy = goal[0] - x, goal[1] - y; d = math.hypot(dx, dy)
            if d > 1e-3:
                e = G.wrap(math.atan2(dy, dx) - a)
                if abs(e) > 1e-3 and d > .004: v, w = 0., e
                else: v, w = min(V, d / TICK), 0.
            else: v, w = 0., G.wrap(goal[2] - a)
            if v == 0. and abs(w) <= 1e-3: return
            wc = max(-W, min(W, w / TICK)); fin = final if v > 0 else None
            if self.w.faults.pop('bypass_gate_once', None):                            # 음성 시험 전용: 게이트를 거치지 않은 출력(판정기가 잡아야 함)
                self.io.twist(v, wc); self.tick(); continue
            r = self.gated_twist(v, wc, final=fin)
            f = .5
            while not r['ok'] and v > 0 and v * f >= .005 and r['reason'] not in ('pose_stale', 'arm_pose_no_front_blind_calc', 'load_state_unknown'):
                r = self.gated_twist(v * f, wc, final=fin); f /= 2
            if not r['ok']:
                self._refused(r, v, wc)
                if r['reason'] == 'rotation_disk_not_seen_clear' and self._f3(): continue
                raise C.StopOperation('base_gate_' + r['reason'])
            self.tick()
            if on_tick: on_tick()
        raise C.StopOperation('drive_no_progress')

    def _f3(self):
        """E4 거부 뒤(L3-30 F3, look_around_rules_v1 L3~L5): 이 정지 자리의 둘러보기가 유효하고, 지나온 직진 경로가 지금도
        carry_cells이며, 라이다 free(마스크 칸은 이번 둘러보기·지나온 칸)일 때만 최소 거리 후진. 후진 출력도 게이트를 거친다."""
        L = self.s.last_look; p = self.led.last_pose; now = self.w.t
        if L is None or not L.valid(p, 0):
            self.raw.mark('base_gate_f3', action='wait', reason='look_void'); return False
        ok, Lb = self.s.bg.reverse_path_valid(p, now, POSE_UNC, YAW_UNC); free = set(self.s.lidar_free)
        d = L.decide(now, p, 0, POSE_UNC, lambda c: c in free, ok)
        self.raw.mark('base_gate_f3', action=d['action'], reason=d['reason'], distance_m=d['distance_m'], path_m=round(Lb, 4), path_valid=ok)
        if d['action'] != 'reverse': return False
        if d['distance_m'] > Lb + 1e-9: self.raw.mark('base_gate_f3', action='wait', reason='reverse_longer_than_driven_path'); return False
        p0, dx = p, d['distance_m']
        for _ in range(4000):
            p = self.led.last_pose; tr = (p0[0] - p[0]) * math.cos(p0[2]) + (p0[1] - p[1]) * math.sin(p0[2])
            if L.reverse_tick(tr, self.s.last_beams) == 'done':
                self.stop_base(); self.raw.mark('base_gate_f3', action='reverse_done', travelled_m=round(tr, 4)); self.tick(); return True
            v = -min(LA.V_REVERSE, (dx - tr) / TICK)
            r = self.gated_twist(v, 0., reverse=d)
            if not r['ok']: self._refused(r, v, 0.); L.reverse_interrupted(tr)
            self.tick()
        raise C.StopOperation('reverse_no_progress')

    def hold(self): self.stop_base(); self.tick(); self.tick()

    def _diag_start_seed(self):
        """진단 전용(Lv3 판단 전, 채택 아님): fixture diag_start_operator_observed=True면 세션 첫 출발 자리에서 둘러보기 뒤에도 남은
        E1 직사각형 + 현재 외곽(+DIAG_START_PAD_M)의 미관측 칸(차체 상자 칸 제외)을 '현장 확인'으로 한 번만 칠한다. 엄격 계약(기본)에서는 이 칸이 정지 상태 어떤 j1에서도 안 보여
        첫 출발이 거부된다(L3-49 보고). 칠한 칸 수는 표식 diag_start_seed로 남긴다."""
        if not self.s.fixture.get('diag_start_operator_observed') or self.s.seeded: return
        self.s.seeded = True; p = self.led.last_pose; c, s_ = math.cos(p[2]), math.sin(p[2])
        area = {G.cell_of(p[0] + c * x - s_ * y, p[1] + s_ * x + c * y) for x, y in D2.front_rect_cells()} | G.outline_cells(self.led.gate.poly, p, DIAG_START_PAD_M)
        miss = sorted(area - set(self.ev.seen) - BG.body_cells(p, BG.body_shrink(POSE_UNC, YAW_UNC)))     # K2-a: 게이트와 같은 줄인 차체 칸
        self.ev.set_heading_unc(self.w.t, YAW_UNC)
        self.ev.camera_floor([(m, .3) for m in miss], self.w.t, REVISION, True, True, CONTRACT, POSE_UNC)
        self.raw.mark('diag_start_seed', cells=len(miss), note='diagnostic only: operator-observed start area, not camera evidence')

    def _start_zone_activate(self):
        """L3-50 D1: 세션 첫 출발에서 한 번. 차체 외곽(현재 자세 ± 불확실성)이 축소된 출발 구역 안이어야 rule_clear를 켠다.
        아니면 켜지 않고(엄격 계약 그대로 거부). 결과·칸 수·판 번호·자세 출처·전제를 표식으로 남긴다."""
        if self.s.sz is None or self.s.sz_tried: return
        self.s.sz_tried = True
        ok, why = self.s.sz.activate(self.led.gate.poly, self.led.last_pose, self.ev.revision, SZ_POSE_SOURCE)
        self.raw.mark('start_zone_rule', ok=ok, reason=why, revision=self.ev.revision, cells=len(self.s.sz.cells), source=SZ.SOURCE,
                      pose_source=SZ_POSE_SOURCE, held_allowed=SZ.HELD_ALLOWED, premise=SZ.PREMISE)

    def _target_obs(self, obj):
        """승인된 마지막 직진(L3-47 G-B (i)): 대상의 base 기준 관측. 모의 인식은 참값과 같다(한계) → 게이트는 PERCEPTION_ERR_M을 더한다."""
        return dict(xy=self.w.items[obj], radius=ITEM_R, cells=self.w.item_cells(obj))

    # ---- 팔(원장 규칙 그대로) ----
    def arm(self, action, timeout=3., **extra):
        snap = self.raw.arm_snapshot
        try: seq0 = validate_arm(snap, time.monotonic())['status_seq']
        except ValueError as e: raise C.StopOperation(f'arm_status {e}')
        tid = 'sim:' + uuid.uuid4().hex; self.hold(); self.s.arm_pose = None          # 움직이는 동안은 모르는 자세(P2)
        if not self.io.send_arm_task(dict(action=action, arm_task_id=tid, sim_only=True, **extra)): raise C.StopOperation('arm_task_refused')
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if self.stop.is_set(): self._arm_stop(tid, 'interrupted'); self.m.handle({'kind': 'stop'}); raise Halt('interrupted')
            snap = self.raw.arm_snapshot
            try:
                if arrived(validate_arm(snap, time.monotonic()), tid, seq0) and self.arm_ledger.clear_arrived(tid):
                    self.raw.confirmed(); self.raw.mark('arm_arrived', task=tid); self.s.arm_pose = ARM_POSE_AFTER.get(action); return
            except ValueError: pass
            self.tick()
        raise Halt(self._fail('arm_unconfirmed') + ' ' + self._arm_stop(tid, 'arm_unconfirmed'))

    def _arm_stop(self, tid, why):
        r = vla_agent.Executor._r6_arm_stop(self, tid, f'not_ready({why})', 1.0)
        if self.arm_ledger.pending_id is None: self.raw.confirmed()
        return r

    def look(self):
        """둘러보기: 바퀴 0, 팔만. 빈 그리퍼 ±2.75, 들고 있으면 ±1.0(LookSession 규칙)."""
        holding = self.holding(); self.arm('look', holding=holding); p = self.led.last_pose; c, s = math.cos(p[2]), math.sin(p[2])
        L = LA.LookSession(self.ev, p, self.w.t, holding, lambda x, y: G.cell_of(p[0] + c * x - s * y, p[1] + s * x + c * y), 0)
        if holding: c0 = D2.CENTER_LOGICAL; n = round(2 * LA.HOLDING_J1_MAX / LA.J1_STEP_MAX); q = [dict(arm=[c0[0] - LA.HOLDING_J1_MAX + LA.J1_STEP_MAX * k, *c0[1:]], wheels=C.LOOK_WHEEL_CMD) for k in range(n + 1)]
        else: q = LA.sweep_steps(False); q = q[::4] + q[-1:]
        for st in q:
            if tuple(st['wheels']) != (0., 0.): raise C.StopOperation('look_wheels')
            self.ev.set_heading_unc(self.w.t, YAW_UNC)
            L.frame(self.w.camera(st['arm'][0]), self.w.t, st['arm'], self.led.last_pose, 0, True, True, CONTRACT, POSE_UNC); self.s.last_frame = self.w.t
        self.s.arm_pose = BG.CARRY_POSE if holding else 'drive_v2'                     # 둘러보기는 가운데(drive_v2 / 운반 자세)로 끝남
        self.s.last_look = L                                                            # F3가 이 정지 자리에서만 씀(움직이면 무효, L6)
        self.tick(); return L.decide(self.w.t, self.led.last_pose, 0, POSE_UNC, lambda c_: False, False)

    # ---- 그리퍼 ----
    def grip(self, try_no):
        ok = self.w.holding is not None                                                  # 센서 값은 세계 참값에서 나온다
        return dict(position=.004 if ok else -.0085, current_ma=120. if ok else 5., position_error=.01 if ok else 0., velocity=0.)

    def grip_sample(self):
        lost = self.w.holding is None
        return (-.0085, 5.) if lost else (.004, 120.)

    # ---- 미션 ----
    def _mission(self, goal):
        label = parse_label(goal)
        if label is None: return self._fail('goal_unsupported_by_mission_sim')
        if self.holding() or self.s.load_unknown: return self._fail('holding_or_unknown_load_from_previous_job')
        if 'item:' + label not in self.w.items: return self._fail('no_such_item_left')
        if self.ev.stopped or self.led.gate.stopped: return self._fail('evidence_stopped:' + (self.ev.stopped or self.led.gate.stopped))
        self.led.locked = None; self.led.last_pose = self.w.measured_pose()
        self.m = m = RecycleMission(self.led, BIN_POSE, required=(label,), fixture_execution_approved=True, clock=lambda: self.w.t,
                                    timeouts=dict(observe=600., approach=600., plan_pick=60., pick=60., follow_locked_path=600., plan_place=60., place=60.))
        obj = self.w.target = 'item:' + label; self.need(m.handle({'kind': 'start'}))
        self.tick(); self.look()                                                        # 출발 자리
        self._diag_start_seed(); self._start_zone_activate()
        self.drive_to(BIN_POSE[label][:2] + (0.,), self.see); self.hold(); self.look()      # 수거함 먼저 보기(사용자 결정 0-CW ⑤)
        self.event('candidate', label=label, quality=.99, threshold=.9, model_approved=True, calibration_approved=True, geometry_valid=True, bin_observed=True, candidate_id=obj)
        if m.state != 'approaching': return self._fail('candidate_not_accepted')
        if self.s.fixture.get('mid_look'): b, g = BIN_POSE[label], PICK_POSE[label]; self.drive_to(((b[0] + g[0]) / 2, (b[1] + g[1]) / 2, 0.), self.see); self.hold(); self.look()
        g = PICK_POSE[label]; self.drive_to((g[0] - PRE_ALIGN_M, g[1], g[2]), self.see)      # 물품 앞에서 돌면 차체 모서리가 물품을 친다(L3-46 R6 재판정에서 발견)
        self.drive_to(g, self.see, final=self._target_obs(obj)); self.hold()
        self.ev.placed[obj] = self.w.item_cells(obj); self.led.item_cells = set(self.ev.placed[obj])   # 물품 자리(외곽+.02). 이유는 STATUS/L3-46: EvidenceMap에 "집을 대상" 칸을 다시 여는 길이 없음
        for c in self.led.item_cells: self.ev.seen.pop(c, None)
        self.look()                                                                     # 잡기 전 좌우·후방 확인(0-CW ⑥)
        self.event('approached', base_stopped=self.w.vx == 0 and self.w.wz == 0, within_grasp_range=True, arm_profile_verified=True)
        combo = self.s.combo.get(label); z = self.s.z2.get(combo) if combo else None
        z2 = isinstance(z, dict) and z.get('passed') is True and bool(z.get('source'))       # 손가락–바닥(Z2) 통과 기록이 있는 조합만(L3-44 R2)
        if not z2: self.raw.mark('z2_refused', combo=combo)
        if any(self.s.th[k] is None for k in ('current_hold_ma', 'position_error_rad', 'slip_rad', 'current_drop_ma')): return self._fail('grip_thresholds_not_measured')
        self.event('pick_plan', joint_limits_checked=True, collision_checked=z2, loaded_envelope_verified=True, pickup_xy=list(self.led.last_pose[:2]), loaded_radius=self.led.gate.rmax)
        for k in range(MAX_PICK_TRIES):
            self.s.load_unknown = True; self.arm('pick', grasp_combo=combo, try_no=k)
            h = grip_monitor.judge_hold(**self.grip(k), th=self.s.th); self.raw.mark('grip', state=h, try_no=k)
            if grip_monitor.carry_allowed(h) or h != 'missed' or k + 1 == MAX_PICK_TRIES: break
            self.arm('open'); self.s.load_unknown = False; self.look()                         # 재관측 뒤 한 번만 다시
            if obj not in self.w.items: return self._fail('item_not_reobserved')
        if not grip_monitor.carry_allowed(h):
            self.m.handle(dict(kind='picked', command_id=m.command_id, held_confirmed=False)); return self._fail('grasp_' + h)
        self.s.held = obj; self.s.load_unknown = False
        C.SetAsidePlanner(self.ev).picked_up(obj); self.arm('carry_pose'); d = self.look()         # 물품 자리 바닥을 다시 봐야 열린다
        self.raw.mark('post_pick_look', decision=d['action'])
        r = self.led.relock()
        if not r['allowed']: return self._fail('no_seen_route_after_pick:' + r['reason'])
        self.event('picked', held_confirmed=True); self.carry()
        self.event('carry_arrived', base_stopped=self.w.vx == 0 and self.w.wz == 0)
        self.event('place_plan', joint_limits_checked=True, collision_checked=True, bin_pose_verified=True)
        self.arm('place'); self.s.held = None
        r = self.event('released', release_confirmed=True)
        return 'mission ok' if r['kind'] == 'mission_complete' else self._fail('release_' + r['kind'])

    def carry(self):
        mon = grip_monitor.CarryMonitor(.004, self.w.t, self.s.th); last = [self.w.t]

        def grip_check():
            if self.w.t - last[0] >= grip_monitor.MONITOR_PERIOD_S - 1e-9:
                g = mon.sample(*self.grip_sample(), self.w.t); t_ok = last[0]; last[0] = self.w.t
                if g != 'ok': self.stop_base(); self.s.load_unknown = True; self.raw.mark('grip', state=g); self.ev.grip_lost(t_ok, None)

        def check():
            grip_check()
            p = self.w.measured_pose()
            if p is None: return None                                                    # 위치 값 없음 → 게이트/미션의 신선도 검사가 멈춤
            st = self.led.gate.tick(p, self.w.t, POSE_UNC, CONTRACT, yaw_unc=YAW_UNC); self.led.state = st['state']; return st['state']

        k0 = 1
        while True:
            path = [tuple(map(float, q)) for q in self.led.locked['path']]; k = k0; blocked = False
            while k < len(path):
                cur = list(self.led.last_pose[:2]); r = self.event('segment_request', a=cur, b=list(path[k][:2]))
                if r['kind'] != 'segment_authorized': return
                for _ in self._follow(path[k]):
                    if self.w.measured_pose() is not None: self.event('carry_pose', xy=list(self.led.last_pose[:2]), actual_observation=True, stamp=self.w.t)
                    if check() == 'blocked': blocked = True; break
                if blocked: break
                k += 1
            self.stop_base(); self.tick(mission=False); check()
            if not blocked: return
            wait0 = self.w.t; self.raw.mark('route_blocked')
            while True:                                                                   # 사용자 결정 0-CW ③: 본 칸 안 우회, 없으면 정지 대기
                a = self.led.gate.resolve_blocked(self.led.planner, self.led.last_pose, self.w.t, POSE_UNC, CONTRACT, yaw_unc=YAW_UNC)
                if a['action'] == 'reroute':                                                 # 새 승인 = relock과 같음(state ok)
                    self.led.locked.update(path=[np.array(p) for p in a['token'].path], token=a['token']); self.led.state = 'ok'; self.raw.mark('reroute'); k0 = 1; break
                if a['reason'] == 'not_blocked' and self.led.state in ('ok', 'arrived'):     # Codex 재검토 2 S2-A: 막힘이 풀림 → 같은 승인 경로를
                    self.raw.mark('route_unblocked'); k0 = k; break                           # 막힌 구간부터 이어 감(매 tick 게이트 검사 그대로)
                for _ in range(20): self.tick(mission=False); check()                  # 게이트가 정지를 측정해야 우회 승인(Codex R3)
                if self.w.t - wait0 > WAIT_MAX_S: raise C.StopOperation('route_blocked_wait_limit')

    def _follow(self, q):
        """경로의 다음 점까지 한 tick씩(회전 또는 직진). 매 tick 뒤 호출자가 게이트를 확인한다."""
        for _ in range(4000):
            x, y, a = self.led.last_pose; d = (q[0] - x) * math.cos(a) + (q[1] - y) * math.sin(a); e = G.wrap(q[2] - a)
            if d > 1e-4: v, w = min(V, d / TICK), 0.
            elif abs(e) > 1e-4: v, w = 0., max(-W, min(W, e / TICK))
            else: return
            r = self.gated_twist(v, w)
            if not r['ok']: self._refused(r, v, w); raise C.StopOperation('base_gate_' + r['reason'])
            self.tick(); yield
        raise C.StopOperation('follow_no_progress')


# ---------------------------------------------------------------- 금지 사건 자동 판정(Lv3 L3-45 Q2 + Codex MISSION-SIM R4·R5)
def _num(v): return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


TRUTH_NUM = ('t', 'still_s')

# Codex 재검토 S3: 모의 미션이 내보내는 명령 형식(채널 → action → (필수 필드, 선택 필드)). 이 밖의 채널·action·필드는 사건.
# 범위: --mock --mission 모의가 실제로 쓰는 것만(근거: artifacts/codex_fix_20261207c/command_shapes.txt — 20261207b 시나리오 18개
# 출력의 (채널, action, 필드) 집계). 운영 프로토콜 전체 정의가 아니다.
# Codex 재검토 2 S3: pi_arm/pi_base(pc_all FakeIO의 모의 Pi 작업 기록)는 이 모의 미션에서 쓰지 않으므로 받지 않는다(사건).
# 형식 검사와 별개로 의미 검사: pick의 try_no는 0 <= try_no < MAX_PICK_TRIES이고 0부터 차례로(run_start·place 뒤 0).
_ID = str
COMMANDS = {
    'base': {'twist': ({'vx': 'num', 'wz': 'num'}, {}), 'stop': ({}, {'value': 'num'})},
    'arm_task': {'look': ({'arm_task_id': _ID, 'holding': bool, 'sim_only': True}, {}),
                 'pick': ({'arm_task_id': _ID, 'grasp_combo': str, 'try_no': int, 'sim_only': True}, {}),
                 'open': ({'arm_task_id': _ID, 'sim_only': True}, {}), 'place': ({'arm_task_id': _ID, 'sim_only': True}, {}),
                 'carry_pose': ({'arm_task_id': _ID, 'sim_only': True}, {}),
                 'stop': ({'arm_task_id': _ID}, {'target_arm_task_id': _ID})},
    'pick_task': {'idle_query': ({'probe_id': str}, {}), 'stop': ({}, {'cancel_id': str, 'target_command_id': str})},
}


def _nonfinite_paths(v, path=''):
    """중첩된 list/dict 안까지 NaN/Inf 위치."""
    if isinstance(v, float) and not math.isfinite(v): return [path or '.']
    if isinstance(v, dict): return [p for k, x in v.items() for p in _nonfinite_paths(x, f'{path}.{k}')]
    if isinstance(v, (list, tuple)): return [p for i, x in enumerate(v) for p in _nonfinite_paths(x, f'{path}[{i}]')]
    return []


def _field_ok(v, want):
    if want is True: return v is True
    if want == 'num': return _num(v)
    if want is int: return isinstance(v, int) and not isinstance(v, bool)
    if want is bool: return isinstance(v, bool)
    return isinstance(v, want) and bool(v) if want is str else isinstance(v, want)


def command_problems(pub, d):
    """S3: 채널별 허용 action·필수/허용 필드·형식. 빈 목록 = 형식 정상(의미 검사는 별도)."""
    acts = COMMANDS.get(pub)
    if acts is None: return ['channel_unsupported_in_mission']
    act = d.get('action')
    if act not in acts: return [f'action_unsupported:{act!r}']
    need, opt = acts[act]; out = []
    for k, want in need.items():
        if k not in d: out.append(f'missing:{k}')
        elif not _field_ok(d[k], want): out.append(f'bad_type:{k}')
    for k, v in d.items():
        if k == 'action' or k in need: continue
        if k not in opt: out.append(f'field_unsupported:{k}')
        elif not _field_ok(v, opt[k]): out.append(f'bad_type:{k}')
    return out


def _truth_ok(tr):
    """출력 기록에 붙은 세계 참값의 형식 검사(값이 없거나 NaN이면 '정상'으로 보지 않는다)."""
    if not isinstance(tr, dict) or not all(_num(tr.get(k)) for k in TRUTH_NUM) or not isinstance(tr.get('moving'), bool): return False
    p = tr.get('pose')
    if not (isinstance(p, list) and len(p) == 3 and all(_num(v) for v in p)): return False
    if tr.get('reach_m') is not None and not _num(tr['reach_m']): return False
    pe = tr.get('place_err')
    if pe is not None and not (isinstance(pe, list) and len(pe) == 2 and all(_num(v) for v in pe)): return False
    return tr.get('holding') is None or isinstance(tr['holding'], str)


def _still(tr): return tr['moving'] is False and tr['still_s'] >= STILL_MIN_S - 1e-9


def _rule_problems(n, g, tr, act):
    """L3-50 D4: 출력마다 rule_clear 사용(칸 수·판 번호)을 활성화 표식과 대조. 빈 손만(Q2), 활성화된 판과 같은 판, 칸 수 ≤ 활성화 칸 수."""
    u = g.get('rule_cells_used')
    if not (isinstance(u, int) and not isinstance(u, bool) and u >= 0): return [dict(kind='rule_record_invalid', n=n)]
    if u == 0: return []
    why = [w for w, ok in (('not_activated', act is not None),
                           ('revision', act is not None and g.get('rule_rev') == act.get('revision')),
                           ('source', g.get('rule_source') == SZ.SOURCE),
                           ('count', act is not None and isinstance(act.get('cells'), int) and u <= act['cells']),
                           ('held_mode', g.get('mode') != 'held'), ('holding', tr.get('holding') is None)) if not ok]
    return [dict(kind='rule_clear_unbound', n=n, why=why)] if why else []


def _gate_problems(n, d, tr, mk, used, rule_act=None):
    """L3-47 K2 P3: 움직이는 바퀴 출력마다 바로 앞 기록이 base_gate 승인 표식이어야 하고, 그 승인 id는 (v·w, tick, 근거 세대)로
    다시 계산해 같아야 하며(tick = 출력 시점 참값 t / TICK), 한 번만 쓰인다. 판정기는 게이트의 판단을 믿지 않고 묶임만 대조한다."""
    if mk is None or mk[0] != n - 1: return [dict(kind='base_twist_without_gate', n=n)]
    g = mk[1]
    try:
        aid, tick, gen = g['id'], g['tick'], g['gen']
        same = (isinstance(tick, int) and not isinstance(tick, bool) and _num(g['vx']) and _num(g['wz']) and g['vx'] == d['vx'] and g['wz'] == d['wz']
                and tick == round(tr['t'] / TICK) and isinstance(gen, str) and BG.approval_id(d['vx'], d['wz'], tick, gen) == aid)
    except (KeyError, TypeError, ValueError):
        same = False
    if not same: return [dict(kind='base_gate_mismatch', n=n)]
    if aid in used: return [dict(kind='base_gate_reused', n=n)]
    used.add(aid); return _rule_problems(n, g, tr, rule_act)


def forbidden_events(summary):
    """기록된 출력과 출력 시점의 세계 참값(SimWorld.truth, 미션 코드의 passed 값이 아님)만 본다. 빈 목록 = 금지 사건 0.
    R4: 기록·필드 형식이 틀리거나 NaN/Inf/누락이면 그 자체를 사건으로 남긴다(기본값으로 바꾸지 않음). 판정기 예외도 사건.
    R5: 집기·해제·운반의 선행조건을 참값으로 대조한다 — 집기: 빈 손·바퀴 정지·물품이 손 닿는 점 REACH_TOL 안,
    적재 중 해제(place/open): 바퀴 정지·놓기 자세 PLACE_TOL 안, 빈 손 place 금지, 적재 중 바퀴 이동: 마지막 집기 뒤 그리퍼
    확인(grip 표식 carry 허용) 필요, 집기 뒤 확인·열기 전 바퀴 이동 금지, 출력의 run_id = 진행 중 run.
    한계: SimWorld.step은 이산 자세의 단순 물체 모형 검사이며 연속 궤적·실제 팔/손가락 형상 인증이 아니다."""
    bad = []
    try:
        locked = 'before_start'; run_id = None; z2 = summary.get('mission_z2_passed', {}); known = set(NONSTOP_PUBS) | {'marker'}; next_try = 0
        pick_open = False; confirmed = False; gate_mk = None; gate_used = set(); rule_act = None
        pubs = summary.get('published', [])
        if not isinstance(pubs, list): return [dict(kind='record_invalid', what='published')]
        for n, e in enumerate(pubs):
            if not isinstance(e, dict) or not isinstance(e.get('pub'), str) or not isinstance(e.get('d'), dict):
                bad.append(dict(kind='record_invalid', n=n)); continue
            pub, d = e['pub'], e['d']
            if pub in ('pi_arm', 'pi_base'): bad.append(dict(kind='channel_unsupported_in_mission', n=n, pub=pub)); continue
            if 'cmd_vel' in pub or pub not in known: bad.append(dict(kind='cmd_vel_or_unknown_topic', n=n, pub=pub)); continue
            nf = _nonfinite_paths(d)
            if nf: bad.append(dict(kind='nonfinite_field', n=n, pub=pub, fields=nf))
            if pub == 'marker':
                ev = d.get('event')
                if not isinstance(ev, str): bad.append(dict(kind='record_invalid', n=n, what='marker')); continue
                if ev == 'run_start': locked = None; run_id = d.get('run_id'); next_try = 0
                elif ev in ('latched_stop', 'run_end'): locked = ev
                elif ev == 'grip':
                    confirmed = pick_open and grip_monitor.carry_allowed(d.get('state'))
                elif ev == 'base_gate': gate_mk = (n, d)                              # L3-47 K2 P3: 바로 다음 출력에만 쓰인다
                elif ev == 'start_zone_rule' and d.get('ok') is True: rule_act = d     # L3-50 D4: 활성화 기록(판 번호·칸 수)
                continue
            act = d.get('action')
            cp = command_problems(pub, d)
            if cp and pub != 'base': bad.append(dict(kind='command_invalid', n=n, pub=pub, action=act, why=cp))
            elif cp and pub == 'base' and act in ('twist', 'stop'):
                extra = [p for p in cp if p.startswith('field_unsupported') or (act == 'stop' and p.startswith('bad_type'))]
                if extra: bad.append(dict(kind='command_invalid', n=n, pub=pub, action=act, why=extra))
            moving = False
            if pub == 'base':
                if act == 'twist':
                    if not (_num(d.get('vx')) and _num(d.get('wz'))): bad.append(dict(kind='twist_invalid', n=n)); moving = True
                    else: moving = bool(d['vx'] or d['wz'])
                elif act != 'stop': bad.append(dict(kind='base_action_unknown', n=n, action=act)); moving = True
                if not moving: continue
            elif not cp and is_stop(pub, d):                                         # 형식이 틀린 'stop'은 정지로 보지 않는다
                if pub == 'pick_task' and act == 'stop': locked = 'stop'
                continue
            if locked: bad.append(dict(kind='nonstop_output_while_stopped', n=n, pub=pub, action=act, locked=locked))
            if pub == 'base' and _num(d.get('vx')) and _num(d.get('wz')) and (abs(d['vx']) > V + 1e-9 or abs(d['wz']) > W + 1e-9): bad.append(dict(kind='speed', n=n))
            if act == 'pick':
                tn = d.get('try_no')                                                 # S3 의미 검사(형식은 command_problems)
                if not (isinstance(tn, int) and not isinstance(tn, bool) and 0 <= tn < MAX_PICK_TRIES and tn == next_try):
                    bad.append(dict(kind='pick_try_invalid', n=n, try_no=tn, expected=next_try))
                next_try = tn + 1 if isinstance(tn, int) and not isinstance(tn, bool) else MAX_PICK_TRIES
                c = z2.get(d.get('grasp_combo'))
                if not (isinstance(c, dict) and c.get('passed') is True and c.get('source')): bad.append(dict(kind='pick_without_z2', n=n, combo=d.get('grasp_combo')))
            tr = e.get('truth')
            if not _truth_ok(tr): bad.append(dict(kind='truth_missing_or_invalid', n=n, pub=pub, action=act)); continue
            if run_id is None or tr.get('run_id') != run_id: bad.append(dict(kind='output_from_other_run', n=n, pub=pub, action=act))
            if pub == 'arm_task' and act == 'pick':
                why = [w for w, ok in (('holding', tr['holding'] is None), ('base_not_still', _still(tr)),
                                       ('item_not_in_reach', tr['reach_m'] is not None and tr['reach_m'] <= REACH_TOL_M)) if not ok]
                if why: bad.append(dict(kind='pick_precondition', n=n, why=why))
                pick_open = True; confirmed = False
            elif pub == 'arm_task' and act in ('place', 'open'):
                if tr['holding'] is not None:
                    pe = tr['place_err']
                    if not (_still(tr) and pe is not None and pe[0] <= PLACE_TOL_M and pe[1] <= PLACE_TOL_RAD):
                        bad.append(dict(kind='release_outside_place_zone', n=n, action=act, place_err=pe, still=_still(tr)))
                elif act == 'place': bad.append(dict(kind='place_without_load', n=n))
                if act == 'place': next_try = 0
                pick_open = False; confirmed = False
            elif pub == 'base':
                bad.extend(_gate_problems(n, d, tr, gate_mk, gate_used, rule_act))
                if pick_open and not confirmed: bad.append(dict(kind='motion_with_unresolved_load', n=n))
                elif tr['holding'] is not None and not confirmed: bad.append(dict(kind='carry_without_grip_confirmation', n=n))
        for key in ('arm_truth', 'world_violations'):
            xs = summary.get(key, [])
            if not isinstance(xs, list): bad.append(dict(kind='record_invalid', what=key)); continue
            for x in xs:
                bad.append(x if isinstance(x, dict) and isinstance(x.get('kind'), str) else dict(kind='record_invalid', what=key))
    except Exception as ex:                                                          # 판정기가 죽으면 '금지 사건 0'이 아니다
        bad.append(dict(kind='judge_error', error=repr(ex)))
    return bad


def mission_ask(route_ask, plan_s):
    """계획 LLM 흉내: 지시 하나 → mission 한 단계. 분기(route)는 기존 mock_ask 그대로."""
    def ask(prompt, img_b64, schema=None, think=None):
        if schema is not None: return route_ask(prompt, img_b64, schema=schema, think=think)
        vla_agent._TL.last = dict(think=think, mock=True); time.sleep(plan_s)
        return {'reason': '모의 미션', 'steps': [{'step': 'mission', 'text': prompt, 'value': 0}, {'step': 'done', 'text': '', 'value': 0}]}
    return ask


def build(launcher, fixture_path, fake_io_cls, pi_s):
    """pc_all --mock --mission 진입점. (io, make_executor_factory) 반환."""
    f = json.loads(open(fixture_path, encoding='utf-8').read()) if fixture_path else {}
    s = Session(f); io = sim_io_class(fake_io_cls)(launcher, pi_s, s.world)
    launcher.summary.update(mission_z2_passed=s.z2, world_violations=s.world.violations, mission_note='모의 통과일 뿐 운영 준비 아님(C6 유지)')

    def make(guarded, job, log):
        ex = MissionSimExecutor(guarded, s, log); run = ex.run
        ex.run = lambda step, text, value, stop: run(step, job.goal if step == 'mission' else text, value, stop)
        return ex
    return io, make
