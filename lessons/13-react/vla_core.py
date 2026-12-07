"""VLA 실행 공용 부품 — vla_run.py(단독 실행)와 vla_agent.py(gemma 계획 + VLA 실행)가 함께 씀. PC(GPU)."""
import json
from collections import deque
import sys
import threading
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'learning'))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from actions import LOW, HIGH  # noqa: E402

ARM = ['joint1', 'joint2', 'joint3', 'joint4']
GRIP = 'gripper_left_joint'
# pi_pick_ik.py가 시연 기록 때 쓴 지시문(= VLA가 학습한 문장). 계획기는 이 형태로 맞춰 넘김.
TRAINED = ['Pick up the {c} block.', 'Grab the {c} object in front of you.', 'Go to the {c} block and pick it up.',
           'Find the {c} cube and lift it.']


def load_policy(path, device='cuda'):
    import torch
    try:                                  # 매 프레임 나오는 transformers 경고 끄기
        import transformers
        transformers.logging.set_verbosity_error()
    except Exception:
        pass
    meta = torch.load(path, map_location='cpu', weights_only=False)
    if meta.get('target') == 'delta':
        from vla_delta import DeltaPolicy
        return DeltaPolicy(path, device), 'delta'
    from policy import Policy
    return Policy(path, device), 'absolute'


class RobotIO:
    """ROS 입출력. 백그라운드 스레드에서 spin. 카메라·관절·odom 최신값 보관, 바퀴·팔·그리퍼·기술 명령 발행."""

    def __init__(self, node_name='vla'):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String
        from sensor_msgs.msg import Image, JointState, CompressedImage
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from nav_msgs.msg import Odometry
        from trajectory_msgs.msg import JointTrajectory
        self.String, self.JT = String, JointTrajectory
        self.node = rclpy.create_node(node_name)
        self.latest = {'img': None, 'img_t': 0.0, 'q': {}, 'tw': (0.0, 0.0), 'pick': None, 'pick_seq': 0}
        self.count = {'raw': 0, 'jpeg': 0, 'joint_states': 0, 'odom': 0}
        self.lock = threading.Lock()
        n = self.node
        # 원본(640×480, 30 Hz ≈ 27 MB/s)을 PC에서 구독하면 Pi가 그걸 Wi-Fi로 쏘기 시작해 다른 토픽까지 막힘
        # → 기본은 Pi pi_cam_relay.py의 JPEG(5 Hz)만 구독. 같은 기기/유선일 때만 WAFFLE_RAW_IMAGE=1
        import os
        if os.environ.get('WAFFLE_RAW_IMAGE') == '1':
            n.create_subscription(Image, '/camera/color/image_raw', self._img, qos_profile_sensor_data)
        n.create_subscription(CompressedImage, '/camera/color/jpeg', self._jpg,
                              QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        n.create_subscription(JointState, '/joint_states', self._js, 10)
        n.create_subscription(Odometry, '/odom', self._odom, 10)
        n.create_subscription(String, '/pick_status', self._pick, 10)
        n.create_subscription(String, '/arm_status', self._arm, 10)
        self.offsets = None
        # R6 readiness evidence (r6_ready.check_ready): last /arm_status with receive time, /joint_states history.
        # load_state / pi_idle_confirmed have no producer here -> R6 readiness fails closed unless a caller sets them.
        self.arm_snapshot = None
        self.joint_hist = deque(maxlen=8)
        self.load_state = None
        self.pi_idle_confirmed = False
        self.pick_events = deque(maxlen=2048)
        self.pick_log = []                      # /pick_status 전체(평가 로그용)
        # 응답속도 측정: 바퀴 명령 → odom에 움직임이 보일 때까지(초)
        self.motion_mark, self.motion_latency = None, []
        self.last_ack_s = None                  # 마지막 /pick_task → 첫 /pick_status 응답까지(초)
        self.base = n.create_publisher(String, '/robot_task', 10)
        self.arm = n.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.grip = n.create_publisher(JointTrajectory, '/gripper_controller/joint_trajectory', 10)
        self.arm_task = n.create_publisher(String, '/arm_task', 10)
        self.pick_task = n.create_publisher(String, '/pick_task', 10)
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(n)
        self.spin_error = None

        def spin():
            try:
                self.ex.spin()
            except Exception as e:          # 콜백 예외로 spin이 죽으면 이유를 남김
                self.spin_error = repr(e)
        self.spin_thread = threading.Thread(target=spin, daemon=True)
        self.spin_thread.start()

    def why(self):
        """관측이 안 될 때 이유 한 줄."""
        with self.lock:
            q, t, c = dict(self.latest['q']), self.latest['img_t'], dict(self.count)
        miss = [k for k in ARM + [GRIP] if k not in q]
        age = time.monotonic() - t if t else None
        return (f'수신 개수 {c}, 영상 나이 {"없음" if age is None else f"{age:.1f}s"}, '
                f'없는 관절 {miss or "없음"}, spin {"살아있음" if self.spin_thread.is_alive() else "죽음 " + str(self.spin_error)}')

    def close(self):
        """spin 스레드를 먼저 멈춘 뒤 노드 정리(종료 때 예외 방지)."""
        try:
            self.stop_base()
            time.sleep(0.1)
        finally:
            self.ex.shutdown(timeout_sec=1.0)
            self.spin_thread.join(timeout=2.0)    # spin 스레드가 끝난 뒤 정리(끝날 때 core dump 방지)
            self.node.destroy_node()

    def _img(self, m):
        with self.lock:
            self.latest['img'], self.latest['img_t'] = m, time.monotonic()
            self.count['raw'] += 1

    def _jpg(self, m):
        with self.lock:
            self.latest['img'], self.latest['img_t'] = m, time.monotonic()
            self.count['jpeg'] += 1

    def _js(self, m):
        with self.lock:
            self.latest['q'].update(zip(m.name, m.position))
            self.count['joint_states'] += 1
            q = self.latest['q']
            if all(k in m.name for k in ARM):
                self.joint_hist.append((time.monotonic(), [float(q[k]) for k in ARM]))

    def _odom(self, m):
        with self.lock:
            vx, wz = m.twist.twist.linear.x, m.twist.twist.angular.z
            self.latest['tw'] = (vx, wz)
            self.count['odom'] += 1
            if self.motion_mark is not None and (abs(vx) > 0.02 or abs(wz) > 0.05):
                self.motion_latency.append(time.monotonic() - self.motion_mark)
                self.motion_mark = None

    def mark_motion(self, vx, wz):
        """멈춰 있던 로봇에 움직임 명령을 보낸 순간을 표시(→ _odom이 지연을 잰다)."""
        if abs(vx) < 0.03 and abs(wz) < 0.1:
            return
        with self.lock:
            tvx, twz = self.latest['tw']
            if self.motion_mark is None and abs(tvx) < 0.01 and abs(twz) < 0.02:
                self.motion_mark = time.monotonic()

    def _arm(self, m):
        try:
            d = json.loads(m.data)
            o = d.get('offsets')
        except (ValueError, AttributeError):
            return
        if isinstance(d, dict):
            with self.lock:
                self.arm_snapshot = (d, time.monotonic())
        if o and len(o) == 4:
            self.offsets = [float(x) for x in o]

    def _pick(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        with self.lock:
            self.latest['pick'], self.latest['pick_seq'] = d, self.latest['pick_seq'] + 1
            self.pick_events.append((self.latest['pick_seq'], dict(d)))
            self.pick_log.append({'t_wall': time.time(), **d})          # 단계 평가용 전체 기록
            if len(self.pick_log) > 2000:
                del self.pick_log[:500]

    def observe(self, max_age=0.7):
        """(PIL 이미지, 상태 7개) 또는 None."""
        import io as _io
        from PIL import Image as PILImage
        with self.lock:
            m, q, tw, t = self.latest['img'], dict(self.latest['q']), self.latest['tw'], self.latest['img_t']
        if m is None or not all(k in q for k in ARM + [GRIP]) or time.monotonic() - t > max_age:
            return None
        if hasattr(m, 'format'):            # CompressedImage(JPEG)
            image = PILImage.open(_io.BytesIO(bytes(m.data))).convert('RGB')
        else:
            rgb = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
            image = PILImage.fromarray(rgb if m.encoding == 'rgb8' else rgb[..., ::-1])
        return image, np.array([*tw, *[q[k] for k in ARM], q[GRIP]], np.float32)

    def jpeg_b64(self, width=320):
        import base64
        import io
        o = self.observe(max_age=2.0)
        if o is None:
            return None
        im = o[0].resize((width, int(width * o[0].height / o[0].width)))
        buf = io.BytesIO()
        im.save(buf, format='JPEG', quality=70)
        return base64.b64encode(buf.getvalue()).decode('ascii')

    def send_json(self, pub, d):
        pub.publish(self.String(data=json.dumps(d)))

    def twist(self, vx, wz):
        self.send_json(self.base, {'action': 'twist', 'vx': float(vx), 'wz': float(wz)})

    def stop_base(self):
        self.twist(0, 0)
        self.send_json(self.base, {'action': 'stop', 'value': 0})

    def joints(self, pub, names, values, dt):
        from trajectory_msgs.msg import JointTrajectoryPoint
        from builtin_interfaces.msg import Duration
        s = int(dt)
        pub.publish(self.JT(joint_names=names, points=[JointTrajectoryPoint(
            positions=[float(v) for v in values], time_from_start=Duration(sec=s, nanosec=int((dt - s) * 1e9)))]))

    def pick_result(self, seq0, states, timeout, **match):
        """Preserved sequence history; exact optional command/cancel/probe IDs, never a latest-only ACK."""
        t0 = time.monotonic()
        self.last_ack_s = None
        while time.monotonic() - t0 < timeout:
            with self.lock:
                events = list(self.pick_events)
            for seq, d in events:
                if seq <= seq0:
                    continue
                if self.last_ack_s is None:
                    self.last_ack_s = round(time.monotonic() - t0, 3)
                if d.get('state') in states and all(d.get(k) == v for k, v in match.items()):
                    return dict(d)
            time.sleep(0.01)
        return None


FLOOR_LINK1_Z = -0.101       # link1 기준 바닥 높이(m)


def grasp_pose_problem(io, joints):
    """그리퍼를 닫은 자세가 교사 시연 19개의 집기 자세 범위 안인지. 문제 없으면 '' 반환.
    시연 범위: 앞으로 0.29~0.31 m, 손목각 1.0~1.3 rad, 손끝 높이 바닥 위 1~11 cm."""
    import math
    import arm_ik
    off = io.offsets or [0.0, 0.0, 0.0, 0.0]
    (x, y, z), phi = arm_ik.fk([float(t) - o for t, o in zip(joints, off)])
    reach, h = math.hypot(x, y), z - FLOOR_LINK1_Z
    bad = []
    if not 0.25 <= reach <= 0.35:
        bad.append(f'앞으로 {reach:.2f} m')
    if not 0.8 <= phi <= 1.6:
        bad.append(f'손목각 {phi:.2f} rad')
    if h > 0.13:
        bad.append(f'바닥 위 {h * 100:.0f} cm')
    return ', '.join(bad)


def safe_arm_target(io, tgt, margin=0.01):
    """VLA 팔 목표의 손끝(FK)이 바닥 margin 아래로 가면 위로 올린 목표로 바꿈. (목표, 수정여부)"""
    import arm_ik
    off = io.offsets or [0.0, 0.0, 0.0, 0.0]
    logical = [float(t) - o for t, o in zip(tgt, off)]
    (x, y, z), phi = arm_ik.fk(logical)
    if z >= FLOOR_LINK1_Z + margin:
        return tgt, False
    j = arm_ik.ik_phi(x, y, FLOOR_LINK1_Z + margin, phi) or arm_ik.ik(x, y, FLOOR_LINK1_Z + margin)[0]
    if j is None:
        return None, True                    # 고칠 수 없으면 이번 주기 팔 명령 생략
    return [a + o for a, o in zip(j, off)], True


PREPARE_TIMEOUT_S = 8.0     # 준비 증거 대기(명령 없음, R6) / home 확인(classic)
HOME_LOGICAL = [0.0, -1.0, 0.7, 0.3]   # pi_arm_exec 'home'(논리값) — 교사 시연은 모두 이 자세 + 그리퍼 열림에서 시작


def prepare(io, log=print, timeout=8.0):
    """시작 준비. 반환 (ok, 사유). ok=False면 호출자는 바퀴·팔을 하나도 움직이지 않고 끝내야 함(L3-24 C1).
    R6 모드(ARM_IK_LIM 미설정·이상값 포함): 명령을 하나도 보내지 않고 r6_ready.check_ready로 증거만 확인.
    classic 모드: 기존처럼 home·열기 명령 후 확인, 확인 못 하면 실패(더 이상 '그대로 진행' 안 함)."""
    import r6_ready
    if r6_ready.arm_mode() == 'r6':
        t0, res = time.monotonic(), None
        while True:
            with io.lock:
                snap = getattr(io, 'arm_snapshot', None)
                hist = list(getattr(io, 'joint_hist', []))
                img_t = io.latest.get('img_t') or 0.0
            now_t = time.monotonic()
            res = r6_ready.check_ready(snap, now_t, hist, (now_t - img_t) if img_t else None,
                                       getattr(io, 'pi_idle_confirmed', False), getattr(io, 'load_state', None))
            if res['ok'] or now_t - t0 >= timeout:
                break
            time.sleep(0.2)
        if res['ok']:
            log(f"시작 준비 확인(R6 주행 자세 {res['contract_id']}, 명령 없음)")
            return True, 'ready'
        log(f"  (R6 시작 준비 실패: {res['reason']}) — 바퀴·팔 명령 없이 끝냄")
        return False, res['reason']
    ok = prepare_start_classic(io, log, timeout)
    return (True, 'ready') if ok else (False, 'classic_home_unconfirmed')


def prepare_start(io, log=print, timeout=8.0):
    """호환용: prepare()의 ok만 반환."""
    return prepare(io, log, timeout)[0]


def prepare_start_classic(io, log=print, timeout=8.0):
    """classic 전용: 시연과 같은 시작 상태(팔 home, 그리퍼 열림)로 맞춤."""
    io.send_json(io.arm_task, {'action': 'home'})
    time.sleep(0.3)
    io.send_json(io.arm_task, {'action': 'open'})
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        with io.lock:
            q = dict(io.latest['q'])
        if io.offsets and all(k in q for k in ARM + [GRIP]):
            home = [h + o for h, o in zip(HOME_LOGICAL, io.offsets)]
            err = max(abs(q[k] - h) for k, h in zip(ARM, home))
            if err < 0.08 and q[GRIP] > 0.005:
                log(f'시작 자세 준비됨(home, 그리퍼 열림, {time.monotonic() - t0:.1f}s)')
                return True
        time.sleep(0.2)
    log('  (시작 자세 확인 못 함: /arm_status·/joint_states 수신 또는 pi_arm_exec 확인) — 진행하지 않음')
    return False


def run_vla(policy, io, instruction, execute=True, seconds=45.0, hz=4.0, max_joint_speed=0.6,
            stop_event=None, log=print, hold_s=2.5, search_s=6.0, metrics=None, wheels=True, r6_vla_approved=False):
    """학습한 VLA를 instruction으로 실행. 그리퍼 '닫기' 명령이 hold_s 동안 유지되면 끝.
    반환: 'picked' | 'missed' | 'lost' | 'timeout' | 'interrupted' | 'no_sensor' | 'not_ready:<사유>'
    R6 모드에서 실행은 r6_vla_approved(기본 False)일 때만. 아니면 운동 없이 not_ready(L3-24 Q1: VLA 기본 hold·shadow).
    준비(prepare) 실패면 어떤 바퀴·팔 명령도 내기 전에 not_ready를 반환(모드 무관, C1).
    안전장치(교사 시연 흐름 기준):
      · 바퀴가 움직이는 동안엔 팔·그리퍼 명령을 보내지 않음(교사는 멈춘 뒤에만 팔을 씀)
      · 제자리 회전만 search_s초 넘게 계속되면 'lost'(대상이 화면에 없음 → 학습 밖 상황)
      · 그리퍼를 닫은 자세가 교사 집기 자세 범위 밖이면 'missed'(공중·엉뚱한 자세에서 닫음)
    metrics(dict)를 주면 응답속도를 채움: 추론 지연, 주기, 영상 나이, 바퀴 명령→움직임 지연, 시작 준비 시간."""
    from request_log import summarize_ms
    m_inf, m_loop, m_age = [], [], []
    t_start = time.monotonic()
    io.motion_latency = []
    period = 1.0 / hz
    t_end, closed_since, waited = time.monotonic() + seconds, None, 0
    spin_since, was_open = None, False
    result = 'timeout'
    if execute:
        import r6_ready
        if r6_ready.arm_mode() == 'r6' and r6_vla_approved is not True:
            log('  (R6: VLA 실행 미승인 — 운동 없이 끝냄)')
            return 'not_ready:vla_not_approved_r6'
        t_prep = time.monotonic()
        ok, why = prepare(io, log, PREPARE_TIMEOUT_S)
        if metrics is not None:
            metrics['prepare_s'] = round(time.monotonic() - t_prep, 2)
        if not ok:
            return 'not_ready:' + why
    try:
        while time.monotonic() < t_end:
            t0 = time.monotonic()
            if stop_event is not None and stop_event.is_set():
                result = 'interrupted'
                break
            o = io.observe()
            if o is None:
                waited += 1
                if waited in (5, 25):
                    log('  (카메라·관절 대기 중) ' + io.why())
                if execute:
                    io.twist(0, 0)
                if waited > 25:
                    result = 'no_sensor'
                    break
                time.sleep(0.2)
                continue
            image, state = o
            with io.lock:
                m_age.append(time.monotonic() - io.latest['img_t'])
            ts = time.monotonic()
            act = np.clip(policy.predict(image, instruction, state), LOW, HIGH)
            if not wheels:
                act[0] = act[1] = 0.0      # 집기 전용: 다가가기는 규칙(교사 approach)이 끝냄 → 바퀴 출력 무시
            lat = time.monotonic() - ts
            m_inf.append(lat)
            if metrics is not None and 'first_action_s' not in metrics:
                metrics['first_action_s'] = round(time.monotonic() - t_start, 2)
            step = max_joint_speed * period
            tgt = state[2:6] + np.clip(act[2:6] - state[2:6], -step, step)
            g = float(np.clip(act[6], -0.010, 0.019))
            driving = abs(act[0]) > 0.03 or abs(act[1]) > 0.15
            log(f'[{lat * 1000:4.0f}ms] vx={act[0]:+.2f} wz={act[1]:+.2f} '
                f'arm={[round(float(x), 2) for x in act[2:6]]} grip={g:+.3f}' + ('  (주행 중: 팔 고정)' if driving else ''))
            if abs(act[1]) > 0.25 and abs(act[0]) < 0.03:
                spin_since = spin_since or time.monotonic()
                if time.monotonic() - spin_since > search_s:
                    result = 'lost'
                    break
            else:
                spin_since = None
            if execute:
                if lat > 0.6:
                    io.twist(0, 0)
                else:
                    io.mark_motion(act[0], act[1])
                    io.twist(act[0], act[1])
                if lat <= 0.6 and not driving:
                    safe, fixed = safe_arm_target(io, tgt)
                    if fixed:
                        log('  (바닥 보호: 팔 목표가 바닥 아래 → ' + ('올려서 보냄' if safe is not None else '이번 주기 생략') + ')')
                    if safe is not None:
                        io.joints(io.arm, ARM, safe, period * 1.5)
                    io.joints(io.grip, [GRIP], [g], period * 1.5)
            # 끝 판단: 닫기 명령이 계속되면 집기 단계가 끝난 것
            was_open = was_open or state[6] > 0.005
            if g < -0.005 and not driving and was_open:
                closed_since = closed_since or time.monotonic()
                if time.monotonic() - closed_since >= hold_s:
                    result = 'picked' if state[6] > -0.008 else 'missed'   # 덜 닫혔으면 무언가 잡음
                    why = grasp_pose_problem(io, state[2:6])
                    if result == 'picked' and why:
                        log(f'  (교사 집기 자세와 다름: {why} → 집기 실패로 판단)')
                        result = 'missed'
                    break
            else:
                closed_since = None
            m_loop.append(time.monotonic() - t0)
            time.sleep(max(0.0, period - (time.monotonic() - t0)))
    finally:
        if execute:
            io.twist(0, 0)
        if metrics is not None:
            metrics.update(steps=len(m_inf), inference=summarize_ms(m_inf), cycle_work=summarize_ms(m_loop),
                           image_age=summarize_ms(m_age), base_cmd_to_motion=summarize_ms(io.motion_latency))
    return result



def run_vla_approach(policy, io, instruction, seconds=40.0, hz=4.0, stop_event=None, log=print,
                     stop_s=1.5, min_drive_s=1.0, search_s=6.0, metrics=None, save_prefix=None, max_wz=0.25,
                     r6_vla_approved=False):
    """VLA로 '다가가기'만: 바퀴는 VLA 출력, 팔은 home 고정(명령 안 보냄).
    VLA가 충분히 전진한 뒤 멈춤(|vx|<0.02, |wz|<0.08)을 stop_s초 유지하면 도착으로 봄.
    그리퍼 열림 예측(마지막 값)은 모아 두었다가 IK 집기의 '벌릴 양'으로 넘김(교안 튜터 방식).
    반환: 'arrived' | 'lost' | 'timeout' | 'interrupted' | 'no_sensor' | 'not_ready:<사유>'
    R6 모드는 r6_vla_approved가 아니면 운동 없이 not_ready(R6 접근은 approach_r6 규칙 접근 사용).
    준비 실패면 바퀴 명령 전에 not_ready(모드 무관)."""
    from request_log import summarize_ms
    period = 1.0 / hz
    t_end = time.monotonic() + seconds
    drive_t, still_since, spin_since, waited = 0.0, None, None, 0
    grips, m_inf = [], []
    io.motion_latency = []
    import r6_ready
    if r6_ready.arm_mode() == 'r6' and r6_vla_approved is not True:
        log('  (R6: VLA 접근 미승인 — 운동 없이 끝냄)')
        return 'not_ready:vla_not_approved_r6'
    ok, why = prepare(io, log, PREPARE_TIMEOUT_S)
    if not ok:
        return 'not_ready:' + why
    result = 'timeout'
    try:
        while time.monotonic() < t_end:
            t0 = time.monotonic()
            if stop_event is not None and stop_event.is_set():
                result = 'interrupted'
                break
            o = io.observe()
            if o is None:
                waited += 1
                io.twist(0, 0)
                if waited in (5, 25):
                    log('  (카메라·관절 대기 중) ' + io.why())
                if waited > 25:
                    result = 'no_sensor'
                    break
                time.sleep(0.2)
                continue
            image, state = o
            if save_prefix and not m_inf:
                image.save(f'{save_prefix}_start.jpg', quality=90)     # 진단용: VLA가 처음 본 장면
            last_image = image
            ts = time.monotonic()
            act = np.clip(policy.predict(image, instruction, state), LOW, HIGH)
            lat = time.monotonic() - ts
            m_inf.append(lat)
            vx, g = float(act[0]), float(act[6])
            # 교사의 '방향 맞추기'는 각도와 상관없이 0.4 rad/s로 돌고 바퀴 이동량(odom)으로 멈춤 → 영상만 보는 VLA는
            # 언제 멈출지 몰라 지나침. 회전 속도를 낮춰(기본 0.25) 한 주기(0.25 s)에 도는 각도를 줄임
            wz = float(np.clip(act[1], -max_wz, max_wz))
            grips.append(g)
            log(f'[{lat * 1000:4.0f}ms] 접근 vx={vx:+.2f} wz={wz:+.2f} grip예측={g:+.3f}')
            if lat > 0.6:
                io.twist(0, 0)
            else:
                io.mark_motion(vx, wz)
                io.twist(vx, wz)
            if abs(vx) > 0.03:
                drive_t += period
            if abs(act[1]) > 0.25 and abs(vx) < 0.03:       # 탐색 회전 판단은 제한 전 원래 출력으로
                spin_since = spin_since or time.monotonic()
                if time.monotonic() - spin_since > search_s:
                    result = 'lost'
                    break
            else:
                spin_since = None
            if abs(vx) < 0.02 and abs(wz) < 0.08 and drive_t >= min_drive_s:
                still_since = still_since or time.monotonic()
                if time.monotonic() - still_since >= stop_s:
                    result = 'arrived'
                    break
            else:
                still_since = None
            time.sleep(max(0.0, period - (time.monotonic() - t0)))
    finally:
        io.twist(0, 0)
        io.stop_base()
        if save_prefix and m_inf:
            last_image.save(f'{save_prefix}_end.jpg', quality=90)     # 진단용: 끝날 때 장면
    if metrics is not None:
        tail = grips[-8:] or [0.015]
        metrics.update(steps=len(m_inf), inference=summarize_ms(m_inf), drive_s=round(drive_t, 2),
                       base_cmd_to_motion=summarize_ms(io.motion_latency),
                       grip_pred=round(float(np.median(tail)), 4))
    return result


if __name__ == '__main__':
    # 연결 점검: python vla_core.py  (8초 동안 각 토픽 수신 개수 출력)
    import rclpy
    rclpy.init()
    io = RobotIO('vla_check')
    for _ in range(4):
        time.sleep(2)
        print(io.why(), flush=True)
    o = io.observe()
    print('observe:', None if o is None else (o[0].size, np.round(o[1], 3).tolist()))
    io.close()
    rclpy.try_shutdown()
