#!/usr/bin/env python3
"""깊이 + TF + IK 집기/놓기 + 모방학습 데이터 기록 — Raspberry Pi에서 실행.

필요: bringup(align_depth 켜짐), pi_arm_exec.py(팔), pi_exec_cont.py(바퀴, 다가가기용). 같은 폴더에 arm_ik.py.

/pick_task (std_msgs/String JSON):
  {"action": "detect", "color": "red"}          색 물체 3D 위치만 측정해 /pick_status로 보고
  {"action": "pick",   "color": "red"}          측정 → (필요하면 바퀴로 접근) → IK로 집어 들기
  {"action": "move", "value": -0.4}            odom으로 재며 직진(+)/후진(-) m
  {"action": "hover",  "color": "red"}         집기와 똑같이 다가가 물체 윗면 3 cm 위에서 멈춤(위치 보정 확인용)
  {"action": "place", "height": 0.06}          (높이는 선택: 노드를 재시작해 잡은 물체 높이를 모를 때 m로 지정)
  {"action": "place"}                           들고 있는 물체를 팔 앞 임의 위치(또는 "x","y" link1 기준 m)에 놓기
  {"action": "cycle", "color": "red", "n": 30, "back": [0.2, 0.6], "turn": 15}
                                                집기(기록)→놓기→무작위 후진(back m)·회전(±turn°) n번 반복(데이터 수집용)
  {"action": "verify_grasp", "color": "red"}  그리퍼를 카메라 앞에 들어 보여 '잡았음' 확인(VLA가 집은 뒤 사용)
  {"action": "verify_place", "color": "red"}  물러나서 다시 찾아 '놓은 자리에 서 있음' 확인
  (pick·place·cycle은 verify:=true(기본)이면 확인까지 자동. 결과 상태: grasp_verified/unverified, place_ok/bad)
  {"action": "stop"}                            즉시 중단(팔·바퀴 정지)
/pick_status (String JSON): 진행 상태, 측정 좌표, 성공 여부.

왜 바퀴로 다가가나: D435는 로봇 중심 앞 약 0.29 m 안쪽 바닥 물체를 보지 못하고(시야·최소 깊이),
팔은 약 0.26 m까지만 닿음 → 멀리서 odom 좌표로 위치를 기억한 뒤 다가가 TF로 다시 계산해 집음.

기록(--ros-args -p record:=true): ~/pick_demos/ok|fail/<시각>/ 에 learning/policy.py가 읽는 형식
(episode.json, frames.jsonl, 0000000.jpg …; state/action = [전진, 회전, joint1~4, 그리퍼]) 으로 5 Hz 저장.
"""
import json
import uuid
from pick_r6_guard import validate_arm,arrived
from arm_frames import MOTOR_LIMITS
import math
import os
import random
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rclpy.duration import Duration
from std_msgs.msg import String
from sensor_msgs.msg import Image, CameraInfo, JointState
from nav_msgs.msg import Odometry
import tf2_ros

import arm_ik
import camera_scale as CS   # Lv3 CAMERA-640x360-01 C2: 640x480 pixel constants -> live camera_info
RAW_LIM = list(arm_ik.LIM)   # 모터(실제) 관절 한계

# OpenCV 기준 H(0~180) 구간
COLORS = {'red': [(0, 10), (170, 180)], 'blue': [(100, 130)], 'green': [(40, 85)], 'yellow': [(20, 35)]}
COLOR_KO = {'빨강': 'red', '빨간': 'red', '붉은': 'red', '파랑': 'blue', '파란': 'blue',
            '초록': 'green', '녹색': 'green', '노랑': 'yellow', '노란': 'yellow'}
OPEN, CLOSE = 0.010, -0.010
LIN = 0.08  # pi_exec_cont.py 기본 전진 속도(기록용 행동값)

PARAMS = {
    'record': False,
    'record_place': True,         # record일 때 cycle의 내려놓기도 별도 시연으로 기록(지시문: PUT_TEXT, 폴더 이름 끝 -place)
    'demo_dir': os.path.expanduser('~/pick_demos'),
    'record_hz': 5.0,
    's_min': 110, 'v_min': 60, 'min_pixels': 60,
    'max_size': 0.12,             # m, 이보다 넓은 색 덩어리는 물체가 아님(배경·큰 가구 제외)
    'max_height': 0.30,           # m, 바닥에서 이보다 높은 윗면은 제외
    'search_back': 0.20,          # m, 근처에서 못 찾으면 이만큼 후진해 한 번 더 찾음(카메라 사각지대)
    'max_depth': 1.2,             # m, 이보다 먼 픽셀 무시
    'approach_link1_x': 0.32,     # 다가가 멈출 목표: 물체가 link1 앞 0.30 m(로봇 중심 앞 약 0.21 m)
    'stage_link1_x': 0.50,        # 재측정 지점: 물체가 link1 앞 0.50 m(로봇 중심 앞 약 0.41 m, 아직 카메라에 보임)
    'max_drive': 1.0,             # m, 한 번에 다가가는 최대 거리
    'face_tol_deg': 6.0,          # 물체 방향 오차가 이보다 크면 제자리 회전
    'servo_first_deg': 25.0,      # 처음 본 물체가 이 각도 안이면 제자리 회전 없이 바로 전진하며 조향(추종)
    'search_wz': 0.20,            # 못 찾을 때 연속 회전 속도(rad/s). 보이는 순간 멈추고 다가감
    'face_prop': True,            # 회전 속도를 남은 각도에 비례(감속)시킴 → 시연에서 '조금 벗어나면 조금 돈다'를 배울 수 있음
    'face_k': 1.2,                # 비례 이득(rad/s per rad), 속도는 0.08~0.4 rad/s로 제한
    'ang_speed': 0.20,            # rad/s, pi_exec_cont.py의 ang_speed와 같게
    'pregrasp_up': 0.06, 'lift_up': 0.08, 'grasp_below_top': 0.012,
    'floor_clear': 0.012,         # 패드 중심을 바닥에서 최소 이만큼 띄움
    'held_gripper': -0.0075,      # 닫은 뒤 그리퍼가 이 값보다 크면(덜 닫힘) 물체를 잡은 것
    'busy_timeout': 8.0,
    'correct_iters': 2,           # 실측 관절로 FK 오차를 재서 다시 보내는 횟수(처짐 보정)
    'correct_tol': 0.006,         # m, 이 이하 오차면 보정 안 함
    'open_width': 0.019,          # 집기 전 그리퍼 열림(최대 0.019, 넓은 물체용)
    'search_turn': 40.0,          # 못 찾으면 이 각도(°)씩 왼쪽으로 돌며 다시 찾기(최대 한 바퀴), 0이면 끔
    'verify': True,               # 잡기·놓기를 카메라로 확인
    'show_back': 0.10,            # m, 잡은 뒤 보여 주기 전 후진(앞 공간 확보)
    'verify_back': 0.20,          # m, 놓은 뒤 다시 찾기 전 후진
    'verify_ratio': 0.08,         # 그리퍼 주변 원 안 대상 색 비율(기록용, 판정은 아래 3D 픽셀 수)
    'verify_hand_px': 150,        # 손끝 6 cm 안(3D)의 대상 색 픽셀이 이 이상이면 '손에 있음'
    'verify_floor_px': 150,       # 원래 자리(수평 7 cm, 바닥 위 10 cm 이하)의 대상 색 픽셀이 이 이상이면 '자리에 남음'
    'visual_servo': True,         # 다가갈 때 물체를 카메라 가운데에 맞추며 전진
    'servo_speed': 0.08,          # m/s (멀 때 최대, 목표 근처에서 0.04까지 감속)
    'servo_k': 1.5,               # 각도 오차 → 회전속도 이득
    'servo_depth': 0.27,          # m, 카메라~물체 거리가 이만큼 되면 멈춤(아직 화면에 보이는 거리)
    'servo_timeout': 30.0,
    'yaw_offset_deg': 0.0,        # hover 결과로 맞추는 보정: 팔 좌우 각도(+왼쪽)
    'grasp_dx': 0.0,              # m, +앞 (link1 기준)
    'grasp_dy': 0.0,              # m, +왼쪽
    'hover_up': 0.03,             # m, hover 때 물체 윗면 위 높이
    'debug_image': os.path.expanduser('~/pick_debug.jpg'),   # 매 인식마다 저장: 노랑=색 픽셀, 초록=선택 덩어리, 파랑=깊이 없음
}


def rgb_to_hsv(rgb):
    x = rgb.astype(np.float32) / 255.0
    r, g, b = x[..., 0], x[..., 1], x[..., 2]
    mx, mn = x.max(-1), x.min(-1)
    d = mx - mn + 1e-6
    h = np.where(mx == r, (g - b) / d % 6, np.where(mx == g, (b - r) / d + 2, (r - g) / d + 4)) * 30.0
    s = np.where(mx > 0, (mx - mn) / (mx + 1e-6), 0) * 255.0
    return h, s, mx * 255.0


def color_blobs(mask, cell=4):
    """mask(HxW bool) → 연결 덩어리 mask 목록(큰 순). cv2 없이 4배 축소 격자에서 BFS."""
    H, W = mask.shape
    hh, ww = H // cell, W // cell
    g = mask[:hh * cell, :ww * cell].reshape(hh, cell, ww, cell).sum((1, 3)) >= cell * cell // 3
    lab = np.zeros((hh, ww), np.int32)
    sizes, cur = [], 0
    for i0, j0 in zip(*np.nonzero(g)):
        if lab[i0, j0]:
            continue
        cur += 1
        stack, n = [(i0, j0)], 0
        lab[i0, j0] = cur
        while stack:
            i, j = stack.pop()
            n += 1
            for a, b in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
                if 0 <= a < hh and 0 <= b < ww and g[a, b] and not lab[a, b]:
                    lab[a, b] = cur
                    stack.append((a, b))
        sizes.append((n, cur))
    out = []
    for n, k in sorted(sizes, reverse=True):
        if n < 2:
            break
        m = np.zeros_like(mask)
        m[:hh * cell, :ww * cell] = np.repeat(np.repeat(lab == k, cell, 0), cell, 1)
        out.append(m & mask)
    return out


def quat_mat(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


PICK_TEXT = ['Pick up the {c} block.', 'Grab the {c} object in front of you.', 'Go to the {c} block and pick it up.',
             'Find the {c} cube and lift it.', '{k} 물체를 집어', '앞에 있는 {k} 블록 집어']
PLACE_TEXT = ['Pick up the {c} block and put it down nearby.', 'Move the {c} block a little.',
              'Grab the {c} object and place it in front of you.', '{k} 블록을 집어서 내려놔']
PUT_TEXT = ['Put the {c} block down.', 'Place the {c} block in front of you.', 'Set the {c} object down.',
            'Put down the {c} cube you are holding.', '{k} 블록 내려놔', '들고 있는 {k} 물체를 앞에 놔']
KO_NAME = {'red': '빨간', 'blue': '파란', 'green': '초록', 'yellow': '노란'}


def instruction(color, place, given=None, put=False):
    """모방학습용 지시문: 언어 조건을 배우도록 문장을 다양하게(지정되면 그대로). put=True면 '내려놓기' 단독 문장."""
    if given:
        return str(given)
    c = COLOR_KO.get(color, color)
    texts = PUT_TEXT if put else (PLACE_TEXT if place else PICK_TEXT)
    return random.choice(texts).format(c=c, k=KO_NAME.get(c, c))


class Abort(Exception):
    pass


class WorkerPublisher:
    """Serialize worker output and abort; a cancelled worker can only publish stop."""
    def __init__(self, owner, publisher, arm=False):
        self.owner, self.publisher, self.arm = owner, publisher, arm

    def publish(self, msg):
        with self.owner.output_lock:
            d = json.loads(msg.data)
            stopped = d.get('action') == 'stop' or (d.get('action') == 'twist' and not d.get('vx') and not d.get('wz'))
            if threading.current_thread() is self.owner.worker and self.owner.abort.is_set() and not stopped:
                raise Abort()
            if not stopped:
                try:self.owner.require_r6()
                except (ValueError,TypeError) as e:
                    self.owner.abort.set()
                    self.owner.drive_pub.publish(String(data=json.dumps({'action':'stop'})))
                    raise RuntimeError('R6 output blocked: '+str(e))
                if self.arm:
                    identity=uuid.uuid4().hex;d['arm_task_id']=identity
                    self.owner.expected_arm_task=(identity,self.owner.arm.get('status_seq',-1))
                    msg=String(data=json.dumps(d))
            return self.publisher.publish(msg)


class PickIK(Node):
    def __init__(self):
        super().__init__('pi_pick_ik')
        for k, v in PARAMS.items():
            self.declare_parameter(k, v)
        self.p = self.motion_parameter
        self.tf = tf2_ros.Buffer(cache_time=Duration(seconds=10))
        self.tfl = tf2_ros.TransformListener(self.tf, self)
        self.output_lock = threading.RLock()
        self.arm_pub = WorkerPublisher(self, self.create_publisher(String, '/arm_task', 10), arm=True)
        self.drive_pub = WorkerPublisher(self, self.create_publisher(String, '/robot_task', 10))
        self.status_pub = self.create_publisher(String, '/pick_status', 10)
        self.create_subscription(String, '/pick_task', self.on_task, 10)
        self.create_subscription(Image, '/camera/color/image_raw', self.on_color, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/aligned_depth_to_color/image_raw', self.on_depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/aligned_depth_to_color/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(String, '/arm_status', self.on_arm, 10)
        self.color = self.depth = self.info = None
        self.joints = {}
        self.odom_twist = (0.0, 0.0)
        self.arm = {};self.arm_snapshot=None;self.expected_arm_task=None
        self.lock = threading.Lock()
        self.rec_lock = threading.Lock()
        self.task_lock = threading.Lock()
        self.worker_active = False
        self.cancel_waiters = []
        self.command_id = None
        self.worker = None
        self.track_u = None
        self.abort = threading.Event()
        # 기록용 현재 명령 [전진, 회전, j1..j4(실제 관절값), 그리퍼]
        self.cmd = None
        self.ep = None
        self.create_timer(1.0 / self.p('record_hz'), self.record_tick)
        try:
            import PIL  # noqa: F401
            self.pil = True
        except ImportError:
            self.pil = False
            if self.p('record'):
                self.get_logger().error('PIL 없음 → 기록 불가 (sudo apt install python3-pil)')
        self.get_logger().info(f'pi_pick_ik ready (record={self.p("record")}, demo_dir={self.p("demo_dir")})')

    # ---------- 입력 ----------
    def motion_parameter(self, key):
        value = self.get_parameter(key).value
        limits = {'ang_speed': 0.2, 'search_wz': 0.2, 'servo_speed': 0.08}
        if key in limits:
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{key} must be finite and positive")
            return min(float(value), limits[key])
        return value

    def on_color(self, m):
        self.color = m

    def on_depth(self, m):
        self.depth = m

    def on_info(self, m):
        self.info = m

    def on_js(self, m):
        self.joints.update(zip(m.name, m.position))

    def on_odom(self, m):
        self.odom_twist = (m.twist.twist.linear.x, m.twist.twist.angular.z)

    def on_arm(self, m):
        try:
            d=json.loads(m.data)
            if not isinstance(d,dict):raise ValueError('arm status object required')
            self.arm_snapshot=(d,time.monotonic());self.arm=d
        except ValueError:
            pass

    def require_r6(self):
        return validate_arm(self.arm_snapshot,time.monotonic())

    def wait_command(self,grip=False):
        expected=self.expected_arm_task
        if expected is None:raise RuntimeError('missing arm command identity')
        identity,seq=expected;start=time.monotonic();stable=None;last_seq=seq;previous=None
        while time.monotonic()-start<self.p('busy_timeout'):
            self.check();d=self.require_r6()
            if arrived(d,identity,seq,grip=grip):
                current=[d['gripper']] if grip else list(d['joints'])
                if previous is not None and max(abs(a-b) for a,b in zip(current,previous))>(.0003 if grip else .002):stable=None
                if stable is None:stable=time.monotonic()
                if time.monotonic()-stable>=.3 and d['status_seq']>last_seq:return
                last_seq=d['status_seq']
                previous=current
            else:stable=None;previous=None
            self.wait(.05)
        raise RuntimeError('matching measured arm/gripper target did not settle before deadline')

    def status(self, state, **kw):
        kw['state'] = state
        kw.setdefault('command_id', getattr(self, 'command_id', None))
        kw = {k: (v.item() if isinstance(v, np.generic) else v) for k, v in kw.items()}   # numpy 값 → JSON 가능
        if getattr(self, 'req_id', None):
            kw.setdefault('request_id', self.req_id)     # PC 요청 기록(request_id)과 짝짓기
        self.status_pub.publish(String(data=json.dumps(kw, ensure_ascii=False, default=lambda o: o.item() if isinstance(o, np.generic) else (o.tolist() if isinstance(o, np.ndarray) else str(o)))))
        self.get_logger().info(f'[{state}] ' + ', '.join(f'{k}={v}' for k, v in kw.items() if k != 'state'))

    # ---------- 인식: 색 + 깊이 + TF ----------
    def transform(self, target, source, pts):
        t = self.tf.lookup_transform(target, source, Time(), timeout=Duration(seconds=1.0))
        R = quat_mat(t.transform.rotation)
        v = t.transform.translation
        return pts @ R.T + np.array([v.x, v.y, v.z])

    def snap(self, label, note=''):
        """분류기 개발용 장면 저장: ~/obj_snaps/<label>/<시각>_{rgb.jpg,depth.png(mm, uint16),meta.json}.
        meta = 카메라 내부값, 카메라→link1·바닥 변환, 관절, 메모. (캔·페트병·종이팩의 높이·투명도·반사 특징 분석용)"""
        from PIL import Image as PILImage
        c, d, info = self.color, self.depth, self.info
        if c is None or d is None or info is None:
            raise RuntimeError('카메라 컬러/정렬 깊이/camera_info 수신 없음')
        rgb = np.frombuffer(c.data, np.uint8).reshape(c.height, c.step)[:, :c.width * 3].reshape(c.height, c.width, 3)
        if c.encoding == 'bgr8':
            rgb = rgb[..., ::-1]
        dep = np.frombuffer(d.data, np.uint16).reshape(d.height, d.width)
        frame = d.header.frame_id or 'camera_color_optical_frame'
        t = self.tf.lookup_transform('link1', frame, Time(), timeout=Duration(seconds=1.0))
        floor = float(self.transform('link1', 'base_footprint', np.zeros((1, 3)))[0][2])
        out = Path.home() / 'obj_snaps' / label
        out.mkdir(parents=True, exist_ok=True)
        stem = time.strftime('%Y%m%d-%H%M%S')
        PILImage.fromarray(np.ascontiguousarray(rgb)).save(out / f'{stem}_rgb.jpg', quality=95)
        PILImage.fromarray(dep).save(out / f'{stem}_depth.png')
        meta = dict(label=label, note=note, frame=frame, K=list(info.k), width=int(d.width), height=int(d.height),
                    cam_to_link1=dict(t=[t.transform.translation.x, t.transform.translation.y, t.transform.translation.z],
                                      q=[t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z,
                                         t.transform.rotation.w]),
                    floor_link1_z=floor, joints=dict(self.joints))
        (out / f'{stem}_meta.json').write_text(json.dumps(meta, ensure_ascii=False, indent=1))
        return {'label': label, 'path': str(out / stem)}

    def open_width(self):
        """집기 전 그리퍼 벌림. pick 명령에 open_width(VLA 예측 등)가 오면 0.012~0.019 m로 잘라 사용."""
        w = getattr(self, 'open_override', None)
        return float(np.clip(w, 0.012, 0.019)) if w is not None else self.p('open_width')

    def detect(self, color, edge_ok=True):
        color = COLOR_KO.get(color, color)
        if color not in COLORS:
            raise ValueError(f'지원 색: {list(COLORS)}')
        c, d, info = self.color, self.depth, self.info
        if c is None or d is None or info is None:
            raise RuntimeError('카메라 컬러/정렬 깊이/camera_info 수신 없음 (align_depth, 깊이 스트림 확인)')
        rgb = np.frombuffer(c.data, np.uint8).reshape(c.height, c.step)[:, :c.width * 3].reshape(c.height, c.width, 3)
        if c.encoding == 'bgr8':
            rgb = rgb[..., ::-1]
        dep = np.frombuffer(d.data, np.uint16).reshape(d.height, d.width).astype(np.float32) / 1000.0
        h, s, v = rgb_to_hsv(rgb)
        mask = np.zeros(h.shape, bool)
        for lo, hi in COLORS[color]:
            mask |= (h >= lo) & (h < hi)
        mask &= (s >= self.p('s_min')) & (v >= self.p('v_min'))
        if dep.shape != mask.shape:
            raise RuntimeError(f'컬러 {mask.shape}와 정렬 깊이 {dep.shape} 크기가 다름')
        if (info.width, info.height) != (mask.shape[1], mask.shape[0]):
            raise RuntimeError(f'camera_info {info.width}x{info.height}와 영상 {mask.shape[1]}x{mask.shape[0]} 다름')
        min_pixels = CS.count(self.p('min_pixels'), info.k, info.width, info.height)   # C2(거부 시 CameraScaleError)
        fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
        frame = d.header.frame_id or 'camera_color_optical_frame'
        cam_link1 = self.transform('link1', frame, np.zeros((1, 3)))[0]
        floor = float(self.transform('link1', 'base_footprint', np.zeros((1, 3)))[0][2])
        valid = (dep > 0.05) & (dep < self.p('max_depth'))
        # 색 덩어리 후보 전부 평가 → 크기가 집을 만한(≤ max_size) 것 중 가장 가까운 것 선택
        cands, notes = [], []
        for blob in color_blobs(mask)[:8]:
            vs, us = np.nonzero(blob & valid)
            if not edge_ok and len(us) and (us.min() <= 3 or us.max() >= mask.shape[1] - 4
                                            or vs.max() >= mask.shape[0] - 4):
                notes.append(f'{len(us)}px 화면 가장자리(좌우·아래)에 걸림(잘린 물체) 제외')
                continue
            if len(us) < min_pixels:
                bd = dep[blob]
                notes.append(f'{int(blob.sum())}px(유효깊이 {len(us)}, 깊이0 {int((bd <= 0.05).sum())}, '
                             f'먼것 {int((bd >= self.p("max_depth")).sum())})')
                continue
            if len(us) > 3000:
                idx = np.random.default_rng(0).choice(len(us), 3000, replace=False)
                us, vs = us[idx], vs[idx]
            z = dep[vs, us]
            cam = np.stack([(us - cx) * z / fx, (vs - cy) * z / fy, z], 1)
            P = self.transform('link1', frame, cam)
            ray = np.median(P[:, :2], 0) - cam_link1[:2]
            ray /= np.linalg.norm(ray) + 1e-6
            side = P[:, :2] @ np.array([-ray[1], ray[0]])                   # 시선에 수직인 가로 좌표
            size = float(np.percentile(side, 95) - np.percentile(side, 5))
            top = float(np.percentile(P[:, 2], 90))
            if size > self.p('max_size') or top - floor > self.p('max_height'):
                notes.append(f'{len(us)}px 크기 {size:.2f}m/높이 {top - floor:.2f}m 제외')
                continue
            upper = P[P[:, 2] > top - 0.02]
            xy = np.median(upper[:, :2], 0)
            xy = xy + ray * min(max(size, 0.015) / 2, 0.025)                # 보이는 앞면 → 중심 쪽으로(최대 2.5 cm)
            cands.append(dict(xy=xy, top=top, size=size, n=len(us), depth=float(np.median(z)),
                              u=int(np.median(us)), v=int(np.median(vs)), blob=blob))
        if not cands:
            self.save_debug(rgb, mask, None, dep)
            why = f'색 픽셀 {int(mask.sum())}; 후보: ' + ('; '.join(notes) if notes else '없음')
            self.status('not_found', color=color, why=why, debug=self.p('debug_image'))
            return None
        best = min(cands, key=lambda c_: c_['depth'])
        self.save_debug(rgb, mask, best['blob'], dep)
        p1 = np.array([best['xy'][0], best['xy'][1], best['top']])
        p_odom = self.transform('odom', 'link1', p1[None])[0]
        return dict(color=color, link1=[round(float(x), 4) for x in p1], odom=p_odom.tolist(),
                    size=round(best['size'], 3), height=round(best['top'] - floor, 3), floor=round(floor, 4),
                    pixels=best['n'], depth=round(best['depth'], 3), u=best['u'], v=best['v'], candidates=len(cands))

    # ---------- 시각 추종(빠른 추적: 1/4 해상도) ----------
    def track(self, color):
        """물체 화면 위치 → (수평 각도 오차 rad, 카메라 거리 m) 또는 None. 오른쪽에 있으면 양수."""
        c, d, info = self.color, self.depth, self.info
        if c is None or d is None or info is None:
            return None
        rgb = np.frombuffer(c.data, np.uint8).reshape(c.height, c.step)[:, :c.width * 3].reshape(c.height, c.width, 3)
        if c.encoding == 'bgr8':
            rgb = rgb[..., ::-1]
        dep = np.frombuffer(d.data, np.uint16).reshape(d.height, d.width)
        if (info.width, info.height) != (c.width, c.height):
            return None
        try:   # C2: 640x480 기준 화면 폭 640 정규화와 1/4 해상도 최소 6화소를 camera_info로
            norm_w, min_q = CS.length(640, info.k, info.width, info.height), CS.count(6, info.k, info.width, info.height)
        except CS.CameraScaleError:
            return None
        rgb, dep = rgb[::4, ::4], dep[::4, ::4].astype(np.float32) / 1000.0
        h, s, v = rgb_to_hsv(rgb)
        mask = np.zeros(h.shape, bool)
        for lo, hi in COLORS[COLOR_KO.get(color, color)]:
            mask |= (h >= lo) & (h < hi)
        mask &= (s >= self.p('s_min')) & (v >= self.p('v_min'))
        best = None
        for blob in color_blobs(mask, cell=2)[:6]:
            vs, us = np.nonzero(blob & (dep > 0.05) & (dep < self.p('max_depth')))
            if len(us) < min_q:
                continue
            u = float(np.median(us)) * 4 + 2
            z = float(np.median(dep[vs, us]))
            # 이전 위치와 가까운 덩어리 우선, 없으면 가장 가까운(얕은) 것
            score = abs(u - self.track_u) / norm_w + z if self.track_u is not None else z
            if best is None or score < best[0]:
                best = (score, u, z)
        if best is None:
            return None
        _, u, z = best
        self.track_u = u
        return math.atan((u - info.k[2]) / info.k[0]), z

    def servo(self, color):
        """화면 가운데로 조향하며 카메라 거리 servo_depth까지 전진. 이동 거리(m) 반환."""
        start = self.transform('odom', 'base_footprint', np.zeros((1, 3)))[0]
        self.track_u, miss, t0 = None, 0, time.monotonic()
        self.status('servo', target_depth=self.p('servo_depth'))
        try:
            while time.monotonic() - t0 < self.p('servo_timeout'):
                self.check()
                t = self.track(color)
                if t is None:
                    miss += 1
                    self.drive_pub.publish(String(data=json.dumps({'action': 'twist', 'vx': 0.0, 'wz': 0.0})))
                    if miss > 8:
                        self.status('servo_lost', note='물체를 놓침 → 마지막 측정값으로 계속')
                        break
                    self.wait(0.1)
                    continue
                miss = 0
                ang, z = t
                if z <= self.p('servo_depth'):
                    break
                wz = float(np.clip(-self.p('servo_k') * ang, -min(.20, self.p('ang_speed')), min(.20, self.p('ang_speed'))))
                far = (z - self.p('servo_depth')) / 0.15
                vx = float(np.clip(min(.08, self.p('servo_speed')) * far, 0.04, min(.08, self.p('servo_speed'))))
                vx = vx if abs(ang) < math.radians(12) else 0.0
                self.cmd_set(lin=vx, yaw=wz)
                self.drive_pub.publish(String(data=json.dumps({'action': 'twist', 'vx': vx, 'wz': wz})))
                self.wait(0.1)
        finally:
            self.drive_pub.publish(String(data=json.dumps({'action': 'stop', 'value': 0})))
            self.cmd_set(lin=0.0, yaw=0.0)
        self.wait(0.5)
        now = self.transform('odom', 'base_footprint', np.zeros((1, 3)))[0]
        moved = float(np.linalg.norm(now[:2] - start[:2]))
        self.status('servo_done', moved=round(moved, 3))
        return moved

    def save_debug(self, rgb, mask, blob, dep):
        if not self.pil or not self.p('debug_image'):
            return
        try:
            from PIL import Image as PILImage
            img = rgb.copy()
            img[dep <= 0.05] = (img[dep <= 0.05] * 0.5 + np.array([0, 0, 255]) * 0.5).astype(np.uint8)
            img[mask] = (255, 255, 0)
            if blob is not None:
                img[blob] = (0, 255, 0)
            PILImage.fromarray(img).save(self.p('debug_image'), quality=85)
        except Exception as e:
            self.get_logger().warning(f'debug image 저장 실패: {e}')

    # ---------- 동작 도우미 ----------
    def check(self):
        if self.abort.is_set():
            raise Abort()

    def wait(self, sec):
        t0 = time.monotonic()
        while time.monotonic() - t0 < sec:
            self.check()
            time.sleep(0.05)

    def arm_task(self, **kw):
        self.arm_pub.publish(String(data=json.dumps(kw)))

    def wait_arm(self):
        self.wait_command(grip=False)

    def actual_tip(self):
        """현재 관절값(실측) → FK 패드 중심(link1 기준)과 관절(정면 기준 j1)."""
        off = self.offsets()
        j = [v-o for v,o in zip(self.require_r6()['joints'],off)]
        return np.array(arm_ik.fk(j)[0]), j

    def sync_limits(self):
        """영점 보정이 있으면 IK가 쓰는 '논리' 관절 한계 = 모터 한계 - 영점."""
        off = self.offsets()
        arm_ik.LIM = [(max(lo,ml-o),min(hi,mh-o)) for (lo,hi),(ml,mh),o in zip(arm_ik.LIM_R6,MOTOR_LIMITS,off)]

    def offsets(self):
        return list(self.require_r6()['offsets'])

    def move_ik(self, xyz, label, floor=None, phi=None):
        """phi(손목 각)를 주면 그 각도를 우선 사용 — 집을 때와 같은 각도로 놓아야 물체가 똑바로 섬."""
        xyz = np.asarray(xyz, float)
        j = arm_ik.ik_phi(*xyz, phi) if phi is not None else None
        if j is None:
            j, phi = arm_ik.ik(*xyz)
        self.last_ik_phi = phi
        if j is None:
            raise RuntimeError(f'IK 실패: {label} {np.round(xyz, 3).tolist()} (도달 범위 밖)')
        off = self.offsets()
        self.status('arm', step=label, target=np.round(xyz, 3).tolist(), phi=round(phi, 2))
        aim = xyz.copy()
        prev_e = float('inf')
        for k in range(1 + self.p('correct_iters')):
            self.cmd_set(joints=[a + o for a, o in zip(j, off)])
            self.arm_task(action='joints', value=[round(x, 4) for x in j], label=label if k == 0 else f'{label}+fix{k}')
            self.wait_arm()
            tip, jact = self.actual_tip()
            err = xyz - tip
            self.status('arm_check', step=label, try_=k, err_mm=np.round(err * 1000, 1).tolist(),
                        cmd=[round(x, 3) for x in j], actual=[round(x, 3) for x in jact])
            e = float(np.linalg.norm(err))
            if e < self.p('correct_tol') or k == self.p('correct_iters'):
                break
            if k > 0 and e > prev_e * 0.8:
                # 명령을 바꿔도 관절이 안 따라옴(처짐·이득 부족) → 보정 중단(더 나빠지는 것 방지)
                self.status('arm_lag', step=label, err_mm=round(e * 1000, 1),
                            note='관절이 보정 명령을 따르지 않음 — Dynamixel P이득/처짐 확인')
                break
            prev_e = e
            # 자세가 덜 간 만큼(처짐·백래시) 목표를 더 멀리 잡아 다시 보냄, 보정은 최대 3 cm, 바닥 아래 금지
            aim = xyz + np.clip(aim + err - xyz, -0.03, 0.03)
            if floor is not None:
                aim[2] = max(aim[2], floor + self.p('floor_clear') * 0.5)
            j2 = arm_ik.ik_phi(*aim, phi) or arm_ik.ik(*aim)[0]
            if j2 is None:
                break
            j = j2

    def grip(self, val, label):
        self.cmd_set(grip=val)
        self.arm_task(action='grip', value=val)
        self.wait_command(grip=True)

    def base_yaw(self):
        t = self.tf.lookup_transform('odom', 'base_footprint', Time(), timeout=Duration(seconds=1.0))
        q = t.transform.rotation
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def face(self, p_odom):
        """odom 좌표의 물체 쪽으로 제자리 회전(회전 후 정지). pi_exec_cont.py 필요."""
        q = self.transform('base_footprint', 'odom', np.asarray(p_odom)[None])[0]
        ang = math.atan2(q[1], q[0])
        if abs(math.degrees(ang)) <= self.p('face_tol_deg'):
            return
        if self.p('face_prop'):
            return self.face_prop(ang)
        act = 'left' if ang > 0 else 'right'
        y0 = self.base_yaw()
        self.cmd_set(yaw=self.p('ang_speed') * (1 if ang > 0 else -1))
        self.drive_pub.publish(String(data=json.dumps({'action': act, 'value': abs(math.degrees(ang)), 'then': 'stop'})))
        self.status('turn', deg=round(math.degrees(ang), 1))
        try:
            t0 = time.monotonic()
            while time.monotonic() - t0 < abs(ang) / self.p('ang_speed') + 2.0:
                self.wait(0.05)
                turned = math.atan2(math.sin(self.base_yaw() - y0), math.cos(self.base_yaw() - y0))
                if abs(turned) >= abs(ang) - math.radians(2):
                    break
        finally:
            self.drive_pub.publish(String(data=json.dumps({'action': 'stop', 'value': 0})))
            self.cmd_set(yaw=0.0)
        self.wait(0.5)

    def search_spin(self, color):
        """왼쪽으로 연속 회전하며 빠른 추적(track)으로 확인 → 보이는 순간 멈추고 정밀 인식. 최대 한 바퀴."""
        wz = min(.20, abs(float(self.p('search_wz'))))
        self.status('search', mode='spin', wz=wz)
        self.track_u = None
        y0, total, prev, found = self.base_yaw(), 0.0, self.base_yaw(), False
        t0 = time.monotonic()
        try:
            while total < 2 * math.pi and time.monotonic() - t0 < 2 * math.pi / wz + 5.0:
                self.check()
                self.cmd_set(lin=0.0, yaw=wz)
                self.drive_pub.publish(String(data=json.dumps({'action': 'twist', 'vx': 0.0, 'wz': wz})))
                self.wait(0.1)
                y = self.base_yaw()
                total += abs(math.atan2(math.sin(y - prev), math.cos(y - prev)))
                prev = y
                if self.track(color) is not None:
                    found = True
                    break
        finally:
            self.drive_pub.publish(String(data=json.dumps({'action': 'stop', 'value': 0})))
            self.cmd_set(yaw=0.0)
        self.wait(0.4)
        det = self.detect(color) if found else None
        self.status('search_done', found=bool(det), turned_deg=round(math.degrees(total)))
        return det

    def face_prop(self, ang):
        """남은 각도에 비례한 속도로 제자리 회전(odom으로 남은 각도 계산, 0.1 s마다 twist 갱신·기록)."""
        y0 = self.base_yaw()
        self.status('turn', deg=round(math.degrees(ang), 1), mode='prop')
        t0 = time.monotonic()
        try:
            while time.monotonic() - t0 < abs(ang) / 0.08 + 2.0:
                turned = math.atan2(math.sin(self.base_yaw() - y0), math.cos(self.base_yaw() - y0))
                rem = ang - turned
                if abs(rem) <= math.radians(2):
                    break
                wz = math.copysign(float(np.clip(self.p('face_k') * abs(rem), 0.08, self.p('ang_speed'))), rem)
                self.cmd_set(lin=0.0, yaw=wz)
                self.drive_pub.publish(String(data=json.dumps({'action': 'twist', 'vx': 0.0, 'wz': wz})))
                self.wait(0.1)
        finally:
            self.drive_pub.publish(String(data=json.dumps({'action': 'stop', 'value': 0})))
            self.cmd_set(yaw=0.0)
        self.wait(0.5)

    def drive_dist(self, dist):
        """odom 기준으로 dist(m)만큼 직진(+)/후진(-). pi_exec_cont.py 필요."""
        if abs(dist) < 0.01:
            return
        start = self.transform('odom', 'base_footprint', np.zeros((1, 3)))[0]
        act = 'forward' if dist > 0 else 'backward'
        self.cmd_set(lin=LIN if dist > 0 else -LIN)
        self.drive_pub.publish(String(data=json.dumps({'action': act, 'value': 0})))
        self.status('drive', dist=round(dist, 3))
        t0 = time.monotonic()
        try:
            while time.monotonic() - t0 < abs(dist) / LIN * 2.5 + 2.0:
                self.wait(0.05)
                now = self.transform('odom', 'base_footprint', np.zeros((1, 3)))[0]
                if np.linalg.norm(now[:2] - start[:2]) >= abs(dist) - 0.012:   # 감속 여유
                    break
                if int((time.monotonic() - t0) * 20) % 40 == 0:            # lease 갱신
                    self.drive_pub.publish(String(data=json.dumps({'action': act, 'value': 0})))
        finally:
            self.drive_pub.publish(String(data=json.dumps({'action': 'stop', 'value': 0})))
            self.cmd_set(lin=0.0)
        self.wait(0.6)
        now = self.transform('odom', 'base_footprint', np.zeros((1, 3)))[0]
        moved = float(np.linalg.norm(now[:2] - start[:2]))
        if moved < abs(dist) * 0.5:
            raise RuntimeError(f'바퀴 이동 {moved:.3f} m / 목표 {abs(dist):.3f} m — pi_exec_cont.py 실행·전방 라이다 차단 확인')

    # ---------- 작업 ----------
    def do_pick(self, color, hover=False, approach_only=False):
        self.status('detect', color=color)
        det = self.detect(color)
        if det is None and self.p('search_back') > 0:
            # 물체가 카메라 사각지대(로봇 바로 앞)에 있을 수 있음 → 팔 접고 조금 후진해 다시 찾기
            self.arm_task(action='home')
            self.wait_arm()
            self.drive_dist(-self.p('search_back'))
            det = self.detect(color)
        if det is None and self.p('search_turn') > 0:
            det = self.search_spin(color)
        if det is None:
            raise RuntimeError(f'{color} 물체를 찾지 못함')
        self.status('detected', **det)
        p_odom = np.array(det['odom'])
        floor = det['floor']
        driven = 0.0
        p = np.array(det['link1'])
        if abs(p[0] - self.p('approach_link1_x')) > 0.02 or abs(math.atan2(p[1], p[0])) > 0.1:
            self.arm_task(action='home')
            self.wait_arm()
        # 1) 물체 쪽으로 몸 돌리기 — 거의 정면(servo_first_deg 이내)이고 아직 멀면 돌지 않고 바로 전진하며 조향
        ang0 = math.degrees(math.atan2(p[1], p[0]))
        if not (self.p('visual_servo') and abs(ang0) <= self.p('servo_first_deg')
                and p[0] > self.p('stage_link1_x') + 0.05):
            self.face(p_odom)
        # 2) 아직 보이는 거리(stage)까지 접근 → 다시 측정해 위치 보정
        p = self.transform('link1', 'odom', p_odom[None])[0]
        if p[0] > self.p('stage_link1_x') + 0.05:
            h0 = det['height']
            if self.p('visual_servo'):
                # 물체를 카메라 가운데에 계속 맞추며 전진(바퀴가 휘어도 화면 기준으로 보정).
                # 추종이 이미 가운데로 맞췄으므로 옛 측정값으로 회전하지 않고 바로 재측정.
                driven += self.servo(color)
                det2 = self.detect(color, edge_ok=False)
                if det2 is None:
                    self.face(p_odom)
                    det2 = self.detect(color, edge_ok=False)
            else:
                d = float(min(p[0] - self.p('stage_link1_x'), self.p('max_drive')))
                self.drive_dist(d)
                driven += d
                self.face(p_odom)
                det2 = self.detect(color, edge_ok=False)
            if det2 and det2['height'] < h0 - 0.02:
                self.status('refine_skip', reason=f'재측정 높이 {det2["height"]:.3f} m가 처음({h0:.3f} m)보다 너무 낮음(잘린 조각) → 무시')
                det2 = None
            if det2 and np.linalg.norm(np.array(det2['odom'][:2]) - p_odom[:2]) < 0.25:
                p_odom = np.array(det2['odom'])
                self.status('refined', **det2)
                self.face(p_odom)
            else:
                if det2:
                    self.status('refine_skip', reason='재측정 위치가 처음과 25 cm 넘게 다름 → 처음 측정값 사용')
                self.face(p_odom)
        # 3) 카메라에 안 보이는 마지막 구간은 odom으로 접근 → TF로 다시 계산
        p = self.transform('link1', 'odom', p_odom[None])[0]
        need = p[0] - self.p('approach_link1_x')
        if abs(need) > 0.02:
            need = float(np.clip(need, -0.25, 0.30))
            self.drive_dist(need)
            driven += need
        p = self.transform('link1', 'odom', p_odom[None])[0]
        self.last_pick_odom = p_odom.copy()           # 잡기 확인 때 '원래 자리에 남았나' 보는 기준
        gz = max(p[2] - self.p('grasp_below_top'), floor + self.p('floor_clear'))
        self.held_drop = max(gz - floor, 0.0)      # 잡은 점이 물체 바닥보다 얼마나 위인지(놓을 때 사용)
        self.held_height = float(p[2] - floor)     # 물체 높이(놓기 확인 때 쓰러짐 판단)
        grasp = np.array([p[0], p[1], gz])
        # 실측 보정값(hover로 확인한 어긋남): 팔 축 기준 회전 + 평행 이동
        a = math.radians(self.p('yaw_offset_deg'))
        sx, sy = arm_ik.SHOULDER[0], arm_ik.SHOULDER[1]
        rx, ry = grasp[0] - sx, grasp[1] - sy
        grasp[0] = sx + rx * math.cos(a) - ry * math.sin(a) + self.p('grasp_dx')
        grasp[1] = sy + rx * math.sin(a) + ry * math.cos(a) + self.p('grasp_dy')
        if approach_only:
            # 다가가기만(규칙: 색 인식 + 화면 가운데 추종 + odom 마지막 접근). 집기는 PC의 VLA가 이어서 함.
            self.status('approached', grasp=np.round(grasp, 4).tolist(), top=np.round(p, 4).tolist(),
                        floor=round(floor, 4), height=round(self.held_height, 4), driven=round(driven, 3))
            return False, grasp, driven
        if hover:
            self.grip(self.open_width(), 'open')
            top = np.array([grasp[0], grasp[1], p[2] + self.p('hover_up')])
            self.move_ik(top, 'hover', floor)
            self.status('hover', target=np.round(top, 3).tolist(),
                        note=f'물체 윗면 {self.p("hover_up") * 100:.0f} cm 위 정지 — 그리퍼 중심과 물체 중심 어긋남(앞뒤·좌우 cm)을 확인')
            return False, grasp, driven
        self.grip(self.open_width(), 'open')
        self.move_ik(grasp + [0, 0, self.p('pregrasp_up')], 'pregrasp', floor)
        self.move_ik(grasp, 'grasp', floor)
        self.grasp_phi = self.last_ik_phi            # 집을 때 명령한 손목 각(놓기·보여 주기에 그대로 사용)
        self.grip(CLOSE, 'close')
        g = self.joints.get('gripper_left_joint', CLOSE)
        held = g > self.p('held_gripper')
        self.move_ik(grasp + [0, 0, self.p('lift_up')], 'lift')
        self.status('picked' if held else 'missed', gripper=round(g, 4), driven=round(driven, 3))
        if not held:
            # 놓쳤으면 팔을 뻗은 채 두지 않음(오래 힘을 쓰면 OpenCR 통신이 끊겨 토크가 풀린 적 있음)
            self.grip(OPEN, 'open')
            self.cmd_set(joints=None)
            self.arm_task(action='home')
            self.wait_arm()
        return held, grasp, driven

    def do_place(self, at=None, floor=None):
        if floor is None:
            floor = float(self.transform('link1', 'base_footprint', np.zeros((1, 3)))[0][2])
        gphi = getattr(self, 'grasp_phi', None)
        # 먼저 '집을 때와 같은 손목 각'으로 닿는 자리만 찾고(똑바로 세우기), 없으면 아무 각도나 허용
        for need_same in ((True, False) if gphi is not None else (False,)):
            for _ in range(30):
                x, y = at if at else (random.uniform(0.25, 0.33), random.uniform(-0.08, 0.08))
                # 물체 바닥이 바닥면 바로 위(5 mm)에 오는 높이에서 놓음 → 눌러서 쓰러뜨리지 않게
                z = floor + max(getattr(self, 'held_drop', 0.02), self.p('floor_clear')) + 0.005
                up = z + self.p('pregrasp_up')
                if need_same:
                    good = arm_ik.ik_phi(x, y, z, gphi) is not None and arm_ik.ik_phi(x, y, up, gphi) is not None
                else:
                    good = arm_ik.ik(x, y, z)[0] is not None and arm_ik.ik(x, y, up)[0] is not None
                if good:
                    break
                at = None
            else:
                continue
            break
        else:
            raise RuntimeError('놓을 위치 IK 실패')
        if not need_same:
            gphi = None
            self.status('place_note', note='집을 때 손목 각으로 닿는 자리가 없어 다른 각도로 놓음(쓰러질 수 있음)')
        spot = np.array([x, y, z])
        self.last_place = self.transform('odom', 'link1', spot[None])[0]   # 놓기 확인용(odom 기준)
        self.move_ik(spot + [0, 0, self.p('pregrasp_up')], 'preplace', phi=gphi)   # 집을 때와 같은 손목 각
        self.move_ik(spot, 'place', phi=gphi)
        self.grip(OPEN, 'release')
        self.move_ik(spot + [0, 0, self.p('lift_up')], 'retreat')
        self.cmd_set(joints=None)
        self.arm_task(action='home')
        self.wait_arm()
        self.status('placed', spot=np.round(spot, 3).tolist())

    # ---------- 카메라로 결과 확인 ----------
    def color_mask_now(self, color):
        c = self.color
        rgb = np.frombuffer(c.data, np.uint8).reshape(c.height, c.step)[:, :c.width * 3].reshape(c.height, c.width, 3)
        if c.encoding == 'bgr8':
            rgb = rgb[..., ::-1]
        h, s, v = rgb_to_hsv(rgb)
        mask = np.zeros(h.shape, bool)
        for lo, hi in COLORS[COLOR_KO.get(color, color)]:
            mask |= (h >= lo) & (h < hi)
        return rgb, mask & (s >= self.p('s_min')) & (v >= self.p('v_min'))

    def verify_grasp(self, color):
        """잡은 뒤: 조금 물러나 그리퍼를 카메라 앞에 들어 보이고, 그리퍼 위치에 대상 색이 있는지로 '잡았음' 확인."""
        self.rec_pause = True
        if self.p('show_back') > 0:
            self.drive_dist(-self.p('show_back'))           # 앞 공간 확보
        j = None
        gphi = getattr(self, 'grasp_phi', None)
        if gphi is not None:
            # 집을 때 손목 각 그대로 카메라 위쪽으로 들어 올림(블록이 세워진 채 유지 → 놓을 때 안 쓰러짐,
            # 그리퍼가 카메라 시야 위로 빠져 원래 자리가 잘 보임). 그리퍼를 눕히면 블록이 손 안에서 눕고 몸통에 가려짐.
            for x, z in ((0.24, 0.10), (0.22, 0.10), (0.24, 0.08), (0.22, 0.08), (0.20, 0.10), (0.26, 0.06)):
                j = arm_ik.ik_phi(x, 0.0, z, float(gphi))
                if j is not None:
                    break
        for x, z in (() if j is not None else ((0.37, 0.02), (0.36, 0.0), (0.35, 0.04), (0.34, -0.02))):
            for phi in np.arange(0.2, 1.5, 0.1):              # 그리퍼가 수평에 가까울수록 물체가 잘 보임
                j = arm_ik.ik_phi(x, 0.0, z, float(phi))
                if j is not None:
                    break
            if j is not None:
                break
        if j is None:
            self.status('grasp_unverified', reason='보여 주기 자세 IK 실패')
            return False
        off = self.offsets()
        self.cmd_set(joints=[a + o for a, o in zip(j, off)])
        self.arm_task(action='joints', value=[round(v, 4) for v in j], label='show')
        self.wait_arm()
        self.wait(0.8)                                        # 영상 안정화
        tip, _ = self.actual_tip()
        frame = (self.depth.header.frame_id if self.depth else '') or 'camera_color_optical_frame'
        pc = self.transform(frame, 'link1', (tip - [0, 0, 0.015])[None])[0]
        info = self.info
        u = info.k[0] * pc[0] / pc[2] + info.k[2]
        v = info.k[4] * pc[1] / pc[2] + info.k[5]
        r = max(info.k[0] * 0.045 / max(pc[2], 0.05), float(CS.length(25, info.k, info.width, info.height)))   # 그리퍼 주변 약 4.5 cm(그림·기록용), 하한 25 px(640×480 기준, C2)
        rgb, mask = self.color_mask_now(color)
        H, W = mask.shape
        yy, xx = np.ogrid[:H, :W]
        disk = (xx - u) ** 2 + (yy - v) ** 2 <= r * r
        ratio = float((mask & disk).sum() / max(disk.sum(), 1))
        # 대상 색 픽셀을 깊이로 3D(link1)로 올려 '손끝 근처'와 '원래 자리(바닥)'를 따로 셈 → 뒤에 비친 바닥 물체를 손으로 착각하지 않음
        dep = np.frombuffer(self.depth.data, np.uint16).reshape(self.depth.height, self.depth.width).astype(np.float32) / 1000.0
        vs, us = np.nonzero(mask & (dep > 0.05) & (dep < self.p('max_depth')))
        z = dep[vs, us]
        cam = np.stack([(us - info.k[2]) * z / info.k[0], (vs - info.k[5]) * z / info.k[4], z], 1)
        pts = self.transform('link1', frame, cam) if len(cam) else np.zeros((0, 3))
        floor = float(self.transform('link1', 'base_footprint', np.zeros((1, 3)))[0][2])
        hand_px = int((np.linalg.norm(pts - tip, axis=1) < 0.06).sum()) if len(pts) else 0
        floor_px, spot_seen = 0, False
        spot_odom = getattr(self, 'last_pick_odom', None)
        if spot_odom is not None:
            spot = self.transform('link1', 'odom', np.asarray(spot_odom)[None])[0]
            if len(pts):
                near = (np.hypot(pts[:, 0] - spot[0], pts[:, 1] - spot[1]) < 0.07) & (pts[:, 2] < floor + 0.10) \
                    & (np.linalg.norm(pts - tip, axis=1) >= 0.06)
                floor_px = int(near.sum())
            # 원래 자리가 화면 안이고 그리퍼에 가려지지 않았는지(가려지면 '모름')
            sc = self.transform(frame, 'link1', np.array([[spot[0], spot[1], floor + 0.02]]))[0]
            if sc[2] > 0.05:
                su, sv = info.k[0] * sc[0] / sc[2] + info.k[2], info.k[4] * sc[1] / sc[2] + info.k[5]
                if 5 <= su < W - 5 and 5 <= sv < H - 5:
                    dd = dep[int(sv) - 4:int(sv) + 5, int(su) - 4:int(su) + 5]
                    dd = dd[dd > 0.05]
                    spot_seen = bool(len(dd)) and bool(float(np.median(dd)) > float(sc[2]) - 0.08)   # 앞을 가리는 것(그리퍼) 없음
        g = self.joints.get('gripper_left_joint', CLOSE)
        # 카메라가 그리퍼 뒤·아래에 있어 보여 주기 자세에서도 그리퍼 몸통이 블록을 가리는 일이 많음(실물 확인)
        # → 주 판정은 '그리퍼가 덜 닫힘(무언가 물고 있음)' + '원래 자리에서 사라짐', 손 사진은 보조 근거
        grip_ok = g > self.p('held_gripper')
        in_hand = hand_px >= CS.count(self.p('verify_hand_px'), info.k, info.width, info.height)   # 640×480 기준 화소 수(C2)
        on_floor = floor_px >= CS.count(self.p('verify_floor_px'), info.k, info.width, info.height)
        if on_floor:
            case = 'ambiguous' if (in_hand and grip_ok) else 'missed_in_place'   # 자리에 그대로 → 못 잡음(바로 다시)
        elif not grip_ok:
            case = 'missed_moved' if spot_seen else 'missed'                      # 그리퍼가 끝까지 닫힘 = 빈손
        elif spot_seen or in_hand:
            case = 'held'                     # 물고 있고 원래 자리에서 사라짐(또는 손에 보임) → 잡았음
        else:
            case = 'unverified'               # 물고는 있는데 자리도 손도 확인 못 함 → 실패로 기록
        ok = case == 'held'
        self.verify_case = case
        if self.pil:
            from PIL import Image as PILImage, ImageDraw
            im = PILImage.fromarray(rgb.copy())
            dr = ImageDraw.Draw(im)
            dr.ellipse([u - r, v - r, u + r, v + r], outline=(0, 255, 0) if in_hand else (255, 0, 0), width=3)
            if spot_odom is not None and sc[2] > 0.05:
                dr.rectangle([su - 12, sv - 12, su + 12, sv + 12], outline=(255, 255, 0) if on_floor else (0, 128, 255), width=3)
            dr.text((8, 8), f'{case} hand_px={hand_px} floor_px={floor_px} seen={spot_seen}', fill=(255, 255, 255))
            im.save(Path(self.p('debug_image')).with_name('grasp_check.jpg'), quality=85)
        self.status('grasp_verified' if ok else 'grasp_unverified', case=case, hand_px=hand_px, floor_px=floor_px,
                    spot_seen=spot_seen, color_ratio=round(ratio, 3), pixel=[int(u), int(v)], gripper=round(g, 4))
        if gphi is None:
            self.arm_task(action='ready')                     # 들고 다니는 자세(손목 각을 모를 때만)
            self.wait_arm()
        self.rec_pause = False
        return ok

    def verify_place(self, color):
        """놓은 뒤: 물러나서 다시 찾아 '놓은 자리에 서 있는지' 확인(위치 7 cm, 높이 1.5 cm 허용)."""
        back = self.p('verify_back')
        if back > 0:
            self.drive_dist(-back)
        self.wait(0.5)
        det = self.detect(color)
        exp_h = getattr(self, 'held_height', None)
        if det is None:
            self.status('place_bad', reason='물러난 뒤 물체를 찾지 못함')
            return False, back
        spot = getattr(self, 'last_place', None)
        dist = float(np.linalg.norm(np.array(det['odom'][:2]) - spot[:2])) if spot is not None else None
        upright = exp_h is None or det['height'] >= exp_h - 0.015
        ok = (dist is None or dist < 0.07) and upright
        self.status('place_ok' if ok else 'place_bad', dist=None if dist is None else round(dist, 3),
                    height=det['height'], expected_height=None if exp_h is None else round(exp_h, 3),
                    reason='' if ok else ('쓰러짐(높이 낮음)' if not upright else '놓은 자리에서 벗어남'))
        return ok, back

    def run(self, d):
        act, color = d.get('action'), str(d.get('color', 'red'))
        self.sync_limits()
        try:
            if act == 'snap':
                self.status('snapped', **self.snap(str(d.get('label', 'unknown')), d.get('note', '')))
            elif act == 'approach':
                self.do_pick(color, approach_only=True)
            elif act == 'detect':
                det = self.detect(color)
                self.status('detected' if det else 'not_found', **(det or {'color': color}))
            elif act == 'move':
                self.arm_task(action='home')                   # 팔 접고 이동
                self.wait_arm()
                self.drive_dist(float(d.get('value', 0)))     # odom으로 잰 직진(+)/후진(-) m
                self.status('moved', value=float(d.get('value', 0)))
            elif act == 'hover':
                self.do_pick(color, hover=True)
            elif act == 'pick':
                ow = d.get('open_width')
                self.open_override = float(ow) if isinstance(ow, (int, float)) and math.isfinite(ow) else None
                if self.open_override is not None:
                    self.status('open_width', value=round(self.open_width(), 4), requested=round(self.open_override, 4))
                self.episode_start(instruction(color, place=False, given=d.get('instruction')))
                held, _, _ = self.do_pick(color)
                if held and d.get('verify', self.p('verify')):
                    held = self.verify_grasp(color)          # 기록은 멈춘 채 확인 → 확인돼야 성공 시연
                self.episode_end(held)
            elif act == 'verify_grasp':
                self.verify_grasp(color)
            elif act == 'verify_place':
                self.verify_place(color)
            elif act == 'place':
                at = (float(d['x']), float(d['y'])) if 'x' in d and 'y' in d else None
                if 'height' in d:   # 노드를 다시 켜서 잡은 물체 높이를 모를 때: 물체 높이(m)를 직접 지정
                    self.held_drop = max(float(d['height']) - self.p('grasp_below_top'), self.p('floor_clear'))
                    self.held_height = float(d['height'])
                self.do_place(at)
                if d.get('verify', self.p('verify')):
                    self.verify_place(color)
            elif act == 'cycle':
                # 데이터 수집 반복: [집기(기록) → 놓기 → 무작위 후진·회전] × n
                # 사람이 하던 '집기·놓기·후진'과 같은 흐름. 연속 2번 못 찾으면 멈추고 사람을 기다림.
                n, ok, lost = int(d.get('n', 30)), 0, 0
                b_lo, b_hi = d.get('back', [0.2, 0.6])
                tmax = float(d.get('turn', 15.0))
                for i in range(n):
                    self.status('cycle', i=i + 1, n=n, ok=ok)
                    self.episode_start(instruction(color, place=False, given=d.get('instruction')))
                    try:
                        held, _, _ = self.do_pick(color)
                    except RuntimeError as e:
                        self.episode_end(False)
                        lost += 1
                        self.status('cycle_skip', i=i + 1, message=str(e), lost=lost)
                        if lost >= 2:
                            self.status('cycle_paused', ok=ok, n=n,
                                        note='물체를 연속 2번 못 찾음 — 물체를 로봇 앞에 다시 두고 cycle을 다시 보내세요')
                            break
                        continue
                    lost = 0
                    if held and self.p('verify'):
                        held = self.verify_grasp(color)   # 기록 멈춘 채 카메라로 '잡았음' 확인
                    self.episode_end(held)
                    ok += held
                    backed = 0.0
                    if held:
                        rec_put = self.p('record_place')
                        if rec_put:               # 내려놓기 시연: 들고 있기 자세 → 내리기 → 놓기 → 팔 접기
                            self.episode_start(instruction(color, place=False, put=True), tag='place')
                        try:
                            self.do_place()
                        except Exception:
                            if rec_put:
                                self.episode_end(False)
                            raise
                        placed_ok = True
                        if self.p('verify'):
                            self.rec_pause = True  # 확인(후진·재탐지)은 기록하지 않음
                            placed_ok, backed = self.verify_place(color)
                        if rec_put:
                            self.episode_end(placed_ok)   # 놓은 자리에 똑바로 서 있어야 성공 시연
                    elif self.joints.get('gripper_left_joint', OPEN) < 0.0:
                        self.grip(OPEN, 'open')    # 확인 실패로 들고 있으면 내려놓기 대신 열기
                        self.arm_task(action='home')
                        self.wait_arm()
                    if not held and getattr(self, 'verify_case', '') == 'missed_in_place':
                        # 못 잡았고 물체는 원래 자리에 그대로 → 후진·회전 없이 바로 다시 잡기(다음 회)
                        self.status('cycle_step', i=i + 1, ok=ok, retry='missed_in_place')
                        self.verify_case = ''
                        continue
                    back = random.uniform(float(b_lo), float(b_hi))
                    self.drive_dist(-max(back - backed, 0.0))   # 물체가 다시 40~90 cm 앞에 오도록 후진
                    if tmax > 0:
                        ang = random.uniform(-tmax, tmax)
                        if abs(ang) > 3:           # 보는 각도도 다양하게
                            self.drive_pub.publish(String(data=json.dumps(
                                {'action': 'left' if ang > 0 else 'right', 'value': abs(ang), 'then': 'stop'})))
                            self.wait(abs(math.radians(ang)) / self.p('ang_speed') + 1.0)
                    self.status('cycle_step', i=i + 1, ok=ok, back=round(back, 2))
                self.status('cycle_done', ok=ok, n=n)
        except Abort:
            self.status('aborted')
            self.episode_end(False)
        except Exception as e:
            msg = str(e)
            if 'odom' in msg and 'does not exist' in msg:
                msg += (' → odom TF 없음: bringup 창에 "subscriber is inactive"가 반복되면 OpenCR 통신이 끊겨 '
                        '컨트롤러가 꺼진 것 — bringup 재시작 필요')
            self.status('error', message=msg)
            self.episode_end(False)
            self.drive_pub.publish(String(data=json.dumps({'action': 'stop', 'value': 0})))

    def _run_task(self, d):
        """No worker output occurs after publishing idle and releasing task_lock."""
        try:
            self.check()
            self.run(d)
        except Abort:
            self.status('aborted', command_id=d.get('command_id'))
        finally:
            # File cleanup does not hold task_lock: emergency stop remains responsive.
            # Cleanup exceptions intentionally prevent an idle ACK (fail closed).
            self.episode_end(False)
            with self.task_lock:
                self.drive_pub.publish(String(data=json.dumps({'action': 'stop', 'value': 0})))
                self.worker_active = False
                self.status('idle', idle_protocol=1, command_id=d.get('command_id'))
                waiters, self.cancel_waiters = self.cancel_waiters, []
                for cancel_id, target in waiters:
                    self.status('idle', idle_protocol=1, command_id=target, cancel_id=cancel_id)
                # on_task uses this same lock and worker_active, not thread.is_alive().

    def on_task(self, m):
        try:
            d = json.loads(m.data)
            if not isinstance(d, dict):
                raise ValueError('task must be an object')
        except ValueError:
            self.get_logger().error(f'bad pick task {m.data!r}')
            return
        with self.task_lock:
            action = d.get('action')
            if action == 'idle_query':
                self.status('busy' if self.worker_active else 'idle', idle_protocol=1,
                            probe_id=d.get('probe_id'), command_id=self.command_id)
                return
            if action == 'stop':
                with self.output_lock:
                    self.abort.set()
                    self.arm_task(action='stop')
                    self.drive_pub.publish(String(data=json.dumps({'action': 'stop', 'value': 0})))
                cancel_id, target = d.get('cancel_id'), d.get('target_command_id')
                if cancel_id:
                    if self.worker_active:
                        if target is None or target == self.command_id:
                            self.cancel_waiters.append((cancel_id, self.command_id))
                        else:
                            self.status('cancel_mismatch', cancel_id=cancel_id,
                                        command_id=target, active_command_id=self.command_id)
                    else:
                        # Already completed target: cancellation's own final stop is now done.
                        self.status('idle', idle_protocol=1, cancel_id=cancel_id, command_id=target)
                return
            if self.worker_active:
                self.status('busy', message='진행 중 — 먼저 stop', request_id=d.get('request_id'),
                            command_id=d.get('command_id'), active_command_id=self.command_id)
                return
            self.req_id, self.command_id = d.get('request_id'), d.get('command_id')
            if action != 'pick':
                self.open_override = None
            self.abort.clear()
            self.worker_active = True
            self.worker = threading.Thread(target=self._run_task, args=(d,), daemon=True)
            self.worker.start()

    # ---------- 모방학습 기록 ----------
    def cmd_set(self, joints=False, grip=None, lin=None, yaw=None):
        with self.lock:
            if self.cmd is None:
                self.cmd = [0.0, 0.0] + [self.require_r6()['joints'][i-1] for i in range(1, 5)] \
                    + [self.require_r6()['gripper']]
            if joints is None:   # 이후 명령은 pi_arm_exec가 결정(home 등) → 현재값 추종
                self.cmd[2:6] = [self.require_r6()['joints'][i-1] for i in range(1, 5)]
            elif joints is not False:
                self.cmd[2:6] = list(joints)
            if grip is not None:
                self.cmd[6] = grip
            if lin is not None:
                self.cmd[0] = lin
            if yaw is not None:
                self.cmd[1] = yaw

    def episode_start(self, instruction, tag=''):
        self.rec_pause = False
        self.cmd = None
        self.cmd_set()
        if not (self.p('record') and self.pil):
            self.ep = None
            return
        stamp = time.strftime('%Y%m%d-%H%M%S') + (f'-{tag}' if tag else '')
        path = Path(self.p('demo_dir')) / 'pending' / stamp
        path.mkdir(parents=True, exist_ok=False)
        names = ['linear_m_s', 'yaw_rad_s', 'joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint']
        (path / 'episode.json').write_text(json.dumps(dict(
            schema='waffle-twist-joint-position-v1', instruction=instruction, state=names, action=names,
            source='pi_pick_ik IK teacher', j1_front=self.arm.get('j1_front'), offsets=self.arm.get('offsets')), ensure_ascii=False, indent=2))
        self.ep = dict(path=path, out=(path / 'frames.jsonl').open('x', buffering=1), n=0)
        self.status('record_start', path=str(path))

    def record_tick(self):
        # 기록 종료(episode_end, 작업 스레드)와 겹치지 않게 같은 잠금 안에서 저장
        with self.rec_lock:
            try:
                self._record_frame()
            except Exception as e:      # 기록 실패가 노드 전체를 죽이지 않게
                self.get_logger().warning(f'record frame 실패: {e}', throttle_duration_sec=5.0)

    def _record_frame(self):
        ep, c = self.ep, self.color
        if not ep or c is None or self.cmd is None or ep['out'].closed or getattr(self, 'rec_pause', False):
            return
        if not all(f'joint{i}' in self.joints for i in range(1, 5)):
            return
        from PIL import Image as PILImage
        rgb = np.frombuffer(c.data, np.uint8).reshape(c.height, c.step)[:, :c.width * 3].reshape(c.height, c.width, 3)
        if c.encoding == 'bgr8':
            rgb = rgb[..., ::-1]
        name = f'{ep["n"]:07d}.jpg'
        PILImage.fromarray(rgb).save(ep['path'] / name, quality=90)
        state = [*self.odom_twist] + [self.joints[f'joint{i}'] for i in range(1, 5)] \
            + [self.require_r6()['gripper']]
        with self.lock:
            action = list(self.cmd)
        t = c.header.stamp.sec + c.header.stamp.nanosec * 1e-9
        ep['out'].write(json.dumps(dict(time=t, image=name, state=state, action=action)) + '\n')
        ep['n'] += 1

    def episode_end(self, success):
        with self.rec_lock:
            ep, self.ep = self.ep, None
            if not ep:
                return
            ep['out'].close()
        dest = Path(self.p('demo_dir')) / ('ok' if success else 'fail') / ep['path'].name
        dest.parent.mkdir(parents=True, exist_ok=True)
        ep['path'].rename(dest)
        self.status('record_end', success=bool(success), frames=ep['n'], path=str(dest))


def main():
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = PickIK()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(n)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        with n.output_lock:
            n.abort.set()
            n.arm_task(action='stop')
            n.drive_pub.publish(String(data=json.dumps({'action': 'stop', 'value': 0})))
        n.episode_end(False)
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
