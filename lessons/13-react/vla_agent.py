#!/usr/bin/env python3
"""계층형 VLA 에이전트 — gemma4(계획) + 학습한 VLA(집기 동작) + Pi 기술(놓기·이동). PC에서 실행.

  사용자 한국어 지시 ──▶ gemma4:e4b (카메라 영상·로봇 상태·지난 결과를 보고 '다음 한 단계'만 결정)
       ├─ vla   : 학습한 VLA(SmolVLM2 + Δ 출력층)가 영어 지시문으로 바퀴·팔을 직접 제어해 집기
       ├─ place : Pi pi_pick_ik.py 기술로 앞에 내려놓기
       ├─ move / turn : 직진(m)·제자리 회전(도)
       ├─ open / home : 그리퍼 열기 / 팔 접기
       └─ done / fail
  결과(picked/missed/placed …)를 다시 gemma에 넣어 다음 단계를 정함. 새 지시를 치면 즉시 중단·재계획.

실행(PC, 로봇 쪽은 bringup·pi_arm_exec·pi_exec_cont·pi_pick_ik 실행):
  cd ~/waffle-mpx-lyrical/lessons/13-react && source ../../tools/lyrical_env.bash && export ROS_DOMAIN_ID=23 ROS_STATIC_PEERS=<Pi IP>
  PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages" HF_HUB_OFFLINE=1 \
    ~/IsaacLab/.venv/bin/python vla_agent.py ~/pick_runs/real-pick-vla-delta.pt            # 계획만 + VLA 예측만(안 움직임)
    ~/IsaacLab/.venv/bin/python vla_agent.py ~/pick_runs/real-pick-vla-delta.pt --execute  # 실제 실행
로봇 없이 계획만 시험: --dry-run <사진.jpg>   (ROS 없이, 각 단계 결과를 가상으로 성공 처리)
"""
import argparse
import json
import math
import threading
import time
from pathlib import Path
from urllib.request import Request, urlopen

import arm_task_ledger
from vla_core import TRAINED, run_vla

MODEL = 'gemma4:e4b'
# Ollama 호출 설정(pc_all.py가 바꿈). think=False는 '추론 안 함'이 아니라 '생각 토큰(thinking)을 따로 내지 않음'.
# 문맥 길이·keep_alive를 모든 호출에서 같게 해야 Ollama가 같은 gemma를 다시 올리지 않는다.
LLM = {'url': 'http://localhost:11434', 'think': False, 'num_ctx': 4096, 'keep_alive': '10m',
       'temperature': 0.2, 'num_predict': 256, 'timeout': 60}
_TL = threading.local()   # 마지막 호출의 지연·토큰(thinking 영향 보고용) — 스레드마다 따로(여러 발화·계획이 동시에 부름)


def last_call():
    """이 스레드에서 마지막으로 부른 ask()의 지연·토큰·think."""
    return dict(getattr(_TL, 'last', {}))
STEPS = ['vla', 'place', 'move', 'turn', 'open', 'home', 'done', 'fail']
SCHEMA_STEP = {'type': 'object', 'properties': {
    'step': {'type': 'string', 'enum': STEPS}, 'text': {'type': 'string'}, 'value': {'type': 'number'}},
    'required': ['step', 'text', 'value']}
PLAN_SCHEMA = {'type': 'object', 'properties': {
    'reason': {'type': 'string'},
    'steps': {'type': 'array', 'maxItems': 8, 'items': SCHEMA_STEP}},
    'required': ['reason', 'steps']}
COLORS = ['red', 'blue', 'green', 'yellow']
FAILS = ('missed', 'timeout', 'error', 'aborted', 'no_response', 'no_sensor', 'interrupted', 'place_bad')


def vla_text(text):
    """계획기가 만든 문장 → VLA가 학습한 문장 형태로 맞춤(색만 반영)."""
    t = text.lower()
    color = next((c for c in COLORS if c in t), 'red')
    return TRAINED[0].format(c=color)


def planner_prompt(goal, holding, history):
    phrases = ' | '.join(t.format(c='<color>') for t in TRAINED)
    return (
        "You are the high-level planner of a mobile manipulator (TurtleBot3 Waffle with a 4-DOF arm and gripper, "
        "front RGB camera; the attached image is the current camera view).\n"
        f"User instruction (Korean): '{goal}'\n"
        f"Gripper holding an object: {holding}\n"
        f"Executed steps so far (step, argument, result): {history[-8:]}\n"
        "Write the ORDERED list of steps that completes the REST of the instruction. Steps listed above as executed "
        "are already done: never repeat or undo them. Each listed step runs exactly once, in order. Available steps:\n"
        f"- vla: run the learned vision-language-action policy that drives to a visible object and grasps it; "
        "afterwards the gripper is shown to the camera to confirm the grasp. "
        f"text = ONE English sentence in one of these forms: {phrases} (color in English, e.g. red). "
        "It was trained on red blocks; other colors may fail. Use only when the gripper is empty.\n"
        "- place: put the held object down in front of the robot, fold the arm, then back up and check with the "
        "camera that it stands where it was put (only when holding).\n"
        "- move: drive straight; value = meters (+forward, -backward, at most 1.0).\n"
        "- turn: rotate in place; value = degrees (+left, -right).\n"
        "- open: open the gripper (drop). home: fold the arm.\n"
        "- done: put it last when the instruction will be complete. fail: impossible or unsafe; explain in text.\n"
        "Rules: follow the order and quantities exactly (e.g. '왼쪽으로 90도 돌아서' = one turn with value +90). "
        "If the last vla result was missed, retry once (optionally move -0.3 first). If the target is not visible, "
        "turn to search first.\n"
        "Respond in JSON: reason (short Korean), steps = list of {step, text (English sentence for vla, else short "
        "note), value (0 if unused)}."
    )


def ask(prompt, img_b64, schema=None, think=None):
    msg = {'role': 'user', 'content': prompt}
    if img_b64:
        msg['images'] = [img_b64]
    th = LLM['think'] if think is None else think
    body = {'model': MODEL, 'stream': False, 'think': th, 'format': schema or PLAN_SCHEMA,
            'keep_alive': LLM['keep_alive'],
            'options': {'temperature': LLM['temperature'], 'num_ctx': LLM['num_ctx'],
                        # thinking을 켜면 생각 토큰도 num_predict에 들어가므로 넉넉히
                        'num_predict': LLM['num_predict'] if th in (False, None) else max(LLM['num_predict'], 2048)},
            'messages': [msg]}
    req = Request(LLM['url'] + '/api/chat', data=json.dumps(body).encode(),
                  headers={'Content-Type': 'application/json'})
    t0 = time.monotonic()
    with urlopen(req, timeout=LLM['timeout']) as r:
        out = json.load(r)
    _TL.last = dict(think=th, wall_s=round(time.monotonic() - t0, 2),
                     prompt_tokens=out.get('prompt_eval_count'), out_tokens=out.get('eval_count'),
                     thinking_chars=len(out['message'].get('thinking') or ''))
    return json.loads(out['message']['content'])


class Executor:
    """단계 실행. execute=False면 VLA는 예측만, 기술은 보내지 않음."""
    def __init__(self, io, policy, execute, log):
        self.io, self.policy, self.execute, self.log = io, policy, execute, log
        self.rec, self.last_metrics = None, {}

    # Codex R3-A (12-06): the unconfirmed-arm-task latch lives in the ledger shared by everything driving this io
    # (pc_all: the Launcher's, bound to the raw io), not on this Executor. A new Executor / job / GuardedIO sees it.
    @property
    def arm_ledger(self):
        io = self.__dict__.get('io')
        return None if io is None else arm_task_ledger.ledger_for(io)

    @property
    def arm_pending(self):
        led = self.arm_ledger
        return None if led is None else led.pending_id

    @arm_pending.setter
    def arm_pending(self, task_id):
        """Only marking is allowed; clearing needs arrival or measured-stop evidence (ArmLedger)."""
        if task_id is None:
            raise AttributeError('arm_pending is cleared only by arrival / measured-stop evidence')
        self.arm_ledger.mark_pending(task_id, 'set')

    def holding(self):
        o = self.io.observe(max_age=2.0)
        return bool(o is not None and -0.0085 < o[1][6] < 0.0)

    def image(self):
        return self.io.jpeg_b64()

    def skill(self, task, states, timeout):
        if not self.execute:
            return 'skipped(shadow)'
        seq0 = self.io.latest['pick_seq']
        if self.rec is not None:
            task = {**task, 'request_id': self.rec.id}
        self.io.send_json(self.io.pick_task, task)
        d = self.io.pick_result(seq0, states, timeout)
        self.last_metrics['pi_ack_s'] = self.io.last_ack_s
        if d is None:
            return 'no_response(Pi pi_pick_ik.py 실행 확인)'
        return d['state'] + (f" ({d.get('message')})" if d.get('message') else '')

    def run(self, step, text, value, stop):
        io = self.io
        if self.arm_pending is not None:
            # Codex R3: an R6 arm goal was sent and is still unconfirmed (no arrival, no confirmed stop).
            # No non-stop step may run; the job ends (not_ready is terminal in _agent_loop).
            return f'not_ready(arm_task_unconfirmed: {self.arm_pending})'
        if step == 'vla':
            r = run_vla(self.policy, io, text, execute=self.execute, seconds=45 if self.execute else 8,
                        stop_event=stop, log=lambda s: self.log('  ' + s), metrics=self.last_metrics)
            if not self.execute:
                return f'shadow({r})'           # 그림자 모드: 로봇이 안 움직이니 실패로 보지 않음
            if r == 'picked':
                # 카메라 사각지대에서 집었으므로, 그리퍼를 카메라 앞에 들어 보여 '잡았음' 확인
                color = next((c for c in COLORS if c in text.lower()), 'red')
                v = self.skill({'action': 'verify_grasp', 'color': color},
                               ('grasp_verified', 'grasp_unverified', 'error', 'aborted'), 60)
                return 'picked(verified)' if v.startswith('grasp_verified') else f'missed({v})'
            return r
        if step == 'place':
            # 놓은 뒤 물러나서 다시 찾아 '놓은 자리에 서 있음'까지 확인
            r = self.skill({'action': 'place', 'height': 0.06, 'verify': True},
                           ('place_ok', 'place_bad', 'error', 'aborted'), 120)
            return 'placed(verified)' if r.startswith('place_ok') else r
        if step == 'move':
            v = max(min(value, 1.0), -1.0)
            return self.skill({'action': 'move', 'value': v}, ('moved', 'error', 'aborted'), 30)
        if step == 'turn':
            if not self.execute:
                return 'skipped(shadow)'
            deg = max(min(value, 180), -180)
            io.motion_latency = []
            io.mark_motion(0.0, 1.0)
            io.send_json(io.base, {'action': 'left' if deg > 0 else 'right', 'value': abs(deg), 'then': 'stop'})
            # Same default angular speed as the Pi; interruptible wait.
            if stop.wait(abs(math.radians(deg)) / .20 + 1.0):
                return 'interrupted'
            if io.motion_latency:
                self.last_metrics['base_cmd_to_motion_s'] = round(io.motion_latency[0], 3)
            return f'turned {deg:+.0f}°'
        if step in ('open', 'home'):
            if not self.execute:
                return 'skipped(shadow)'
            import r6_ready
            if r6_ready.arm_mode() == 'r6':
                return self.r6_arm_step(step, stop)
            io.send_json(io.arm_task, {'action': step})
            time.sleep(2.5)
            return step + ' ok'
        return step


    def r6_arm_step(self, step, stop, timeout=8.0, stop_timeout=2.0):
        """R6 home/open (Codex R3, re-review R3-A/B/C 12-06). Before sending: nothing pending in the shared ledger, and
        the current /arm_status must pass pick_r6_guard.validate_arm (fresh receipt, R6 profile/frames, motion_ready,
        no fault, current joints inside R6, fresh joint/grip ages) and be idle. The drive-pose validator is never used
        here: an arm in the drive pose (j4 outside R6) has no reviewed transition to home -> not_ready, no command.
        The task id is marked pending in the SAME lock as the publish. Success only from a FRESH status that again
        passes validate_arm and arrived(). Pi rejection / timeout / interruption -> scoped stop for this task id and
        wait for MEASURED-stop evidence (arm_task_ledger.stop_evidence). Without it the task stays pending in the
        shared ledger and every later non-stop output (any job) is refused."""
        import uuid
        from pick_r6_guard import arrived, validate_arm
        io, led = self.io, self.arm_ledger
        if led.blocked():
            return f'not_ready(arm_task_unconfirmed: {led.pending_id})'
        with io.lock:
            snap = getattr(io, 'arm_snapshot', None)
        if not (isinstance(snap, tuple) and len(snap) == 2 and isinstance(snap[0], dict)):
            return 'not_ready(arm_status_missing)'
        try:
            d0 = validate_arm(snap, time.monotonic())
        except (ValueError, TypeError, KeyError) as e:
            return f'not_ready(arm_status_invalid: {e})'
        if d0.get('busy') is not False:
            return 'not_ready(arm_busy)'
        seq0 = d0['status_seq']
        tid = 'agent:' + uuid.uuid4().hex
        send = getattr(io, 'send_arm_task', None)          # GuardedIO: guard + ledger under pub_lock
        sent = send({'action': step, 'arm_task_id': tid}) if send else led.send_task(io, {'action': step, 'arm_task_id': tid})
        if not sent:
            return 'not_ready(arm_task_blocked)'
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if stop.is_set():
                return self._r6_arm_stop(tid, 'interrupted', stop_timeout)
            with io.lock:
                snap = getattr(io, 'arm_snapshot', None)
            now = time.monotonic()
            d = snap[0] if isinstance(snap, tuple) and len(snap) == 2 and isinstance(snap[0], dict) else None
            if d is not None and _fresh_receipt(snap, now) and d.get('arm_task_id') == tid and d.get('fault'):
                # Pi rejected this task: a fault is not proof the arm is still; stop + measured evidence.
                return self._r6_arm_stop(tid, f"not_ready(arm_rejected: {d.get('fault')})", stop_timeout)
            try:
                if d is not None and validate_arm(snap, now) and arrived(d, tid, seq0, grip=(step == 'open')):
                    if led.clear_arrived(tid):
                        return step + ' ok(arrived)'
                    break                                   # a stop was already sent for it -> measured stop only
            except (TypeError, ValueError, KeyError):
                pass
            time.sleep(0.1)
        return self._r6_arm_stop(tid, 'not_ready(arm_unconfirmed)', stop_timeout)

    def _r6_arm_stop(self, tid, result, stop_timeout):
        """Scoped Pi arm 'stop' (hold measured pose, no torque change) for tid, then wait for measured-stop evidence in
        the shared ledger. A cancelled job's GuardedIO still lets this one stop out because it is scoped to the pending
        id (Codex R3-B); if the Launcher already sent a stop for it, that one is reused. No evidence -> stays pending."""
        io, led = self.io, self.arm_ledger
        with io.lock:
            snap = getattr(io, 'arm_snapshot', None)
        seq_s = snap[0].get('status_seq') if isinstance(snap, tuple) and len(snap) == 2 and isinstance(snap[0], dict) else None
        with led.lock:
            p = led.pending
            have_stop = p is not None and p['task_id'] == tid and p['stop_id'] is not None
        if p is None or p['task_id'] != tid:
            return result + ' [arm_already_resolved]' if p is None else f'not_ready({result}; other_arm_task_pending)'
        if not have_stop:
            send = getattr(io, 'send_arm_stop', None)
            try:
                sid = send(tid) if send else led.send_stop(io, tid, seq_s, time.monotonic())
            except Exception as e:                      # noqa: BLE001 - publish error: unknown, keep pending
                return f'not_ready({result}; arm_stop_publish_error {e!r})'
            if sid is None and led.pending_id == tid:
                return f'not_ready({result}; arm_stop_not_sent)'
        t0, ev = time.monotonic(), 'none'
        while time.monotonic() - t0 < stop_timeout:
            with io.lock:
                snap = getattr(io, 'arm_snapshot', None)
            ev = led.observe(snap, time.monotonic())
            if led.pending_id != tid:
                return result + ' [arm_stopped(measured)]' if result.startswith('not_ready') else f'not_ready({result}; arm_stopped(measured))'
            if ev == 'rejected':
                break
            time.sleep(0.05)
        tag = {'held_output': 'arm_hold_output_unmeasured', 'rejected': 'arm_stop_rejected'}.get(ev, 'arm_stop_unconfirmed')
        return f'{result} [{tag}]' if result.startswith('not_ready') else f'not_ready({result}; {tag})'


def _fresh_receipt(snap, now, max_age=.5):
    try:
        age = float(now) - float(snap[1])
    except (TypeError, ValueError, IndexError):
        return False
    return math.isfinite(age) and 0 <= age <= max_age


def _stop_confirmed(snap, now, sid, seq_s):
    """Deprecated (Codex R3-C 12-06): a single status can never prove a measured stop. Kept so old callers get False
    instead of the previous hold-output/timer proxy. Use arm_task_ledger.stop_evidence over several statuses."""
    if not (isinstance(snap, tuple) and len(snap) == 2) or not _fresh_receipt(snap, now):
        return False
    return arm_task_ledger.stop_evidence([snap], sid, seq_s, float('-inf')) == 'measured_stopped'


class DryExecutor:
    """로봇 없이 계획 시험: 고정 사진, 단계 결과는 가상 성공."""

    def __init__(self, image_path, log):
        import base64
        self.b64 = base64.b64encode(Path(image_path).read_bytes()).decode()
        self.held, self.log = False, log
        self.rec, self.last_metrics = None, {}

    def holding(self):
        return self.held

    def image(self):
        return self.b64

    def run(self, step, text, value, stop):
        time.sleep(0.3)
        if step == 'vla':
            self.held = True
            return 'picked(verified)'
        if step in ('place', 'open'):
            self.held = False
            return 'placed(verified)' if step == 'place' else 'open ok'
        return {'move': f'moved {value:+.2f} m', 'turn': f'turned {value:+.0f}°', 'home': 'home ok'}.get(step, step)


def describe(st):
    s = st['step']
    if s == 'vla':
        return f'vla "{st.get("text", "")}"'
    if s in ('move', 'turn'):
        return f'{s} {float(st.get("value", 0) or 0):+g}'
    return s


def agent_loop(ex, goal, stop, log, max_replans=3, rec=None, explain_fail=True):
    """request_id 기록을 붙여 실행하고, 끝나면 결과를 남김. 실패·중단이면 LLM이 원인을 설명."""
    if rec is None:
        return _agent_loop(ex, goal, stop, log, max_replans)
    ex.rec = rec

    def rlog(s):
        log(s)
        rec.event(s)
    rlog(f'[요청] request_id {rec.id}')
    final = 'error'
    try:
        final = _agent_loop(ex, goal, stop, rlog, max_replans, rec)
    except Exception as e:
        rec.error(repr(e))
        rlog(f'[오류] {e!r}')
    finally:
        rec.finish(final)
        ex.rec = None
    if final not in ('done', 'all_steps_done', 'stopped') and explain_fail:
        from explain import explain_record, format_explanation
        log(format_explanation(explain_record(rec)))
    log(f'[기록] {rec.path}')
    return final


def _agent_loop(ex, goal, stop, log, max_replans=3, rec=None):
    """전체 단계를 한 번 계획해 차례로 실행. 실패한 단계가 나오면 지금까지의 결과를 넣어 다시 계획.
    반환: done | fail | stopped | connection | replan_limit | all_steps_done"""
    history = []
    for _ in range(1 + max_replans):
        if stop.is_set():
            log('[계획] 중단됨')
            return 'stopped'
        t0 = time.monotonic()
        prec = rec.step_start('plan', model=MODEL) if rec else None
        try:
            plan = ask(planner_prompt(goal, ex.holding(), history), ex.image())
        except Exception as e:
            log(f'[계획 오류] {e}')
            if rec:
                rec.step_end(prec, 'error', message=repr(e))
                rec.error(f'계획 오류: {e!r}')
            time.sleep(1)
            continue
        steps = plan.get('steps', [])
        for st in steps:
            if st['step'] == 'vla':
                st['text'] = vla_text(st.get('text', ''))   # 학습한 문장 형태로 맞춤
        if rec:
            rec.step_end(prec, 'ok', llm_s=round(time.monotonic() - t0, 2), llm=last_call(), reason=plan.get('reason', ''),
                         plan=[describe(st) for st in steps])
        log(f'[계획 {time.monotonic() - t0:.1f}s] {plan.get("reason", "")}')
        log('          ' + ' → '.join(describe(st) for st in steps))
        failed = False
        for st in steps:
            if stop.is_set():
                log('[계획] 중단됨')
                return 'stopped'
            step, text, value = st['step'], st.get('text', ''), float(st.get('value', 0) or 0)
            if step in ('done', 'fail'):
                log(f'[끝] {step} {text}')
                return step
            srec = rec.step_start(step, text=text, value=value) if rec else None
            ex.last_metrics = {}
            if step == 'place' and not ex.holding():
                result = 'skipped(not holding)'     # 잡은 게 없으면 놓기 생략
            else:
                result = ex.run(step, text, value, stop)
            if rec:
                rec.step_end(srec, result, **ex.last_metrics)
            history.append((step, text if step == 'vla' else value, result))
            log(f'[결과] {describe(st)} → {result}')
            if str(result).startswith('not_ready'):
                log('[끝] 시작 준비·팔 상태 확인 실패 — 재계획하지 않고 멈춤')
                return 'not_ready'
            if str(result).startswith(('no_sensor', 'no_response')):
                log('[끝] 로봇 연결 문제(카메라·관절 또는 Pi 기술 노드 응답 없음) — 재계획하지 않고 멈춤')
                return 'connection'
            if any(str(result).startswith(f) for f in FAILS):
                failed = True
                log('[재계획] 실패한 단계가 있어 지금까지 결과로 다시 계획합니다')
                break
        if not failed:
            log('[끝] 계획한 단계를 모두 실행함')
            return 'all_steps_done'
    log('[끝] 재계획 한도 초과')
    return 'replan_limit'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('policy', type=Path, nargs='?')
    ap.add_argument('--execute', action='store_true')
    ap.add_argument('--dry-run', type=Path, metavar='IMAGE', help='ROS·로봇 없이 계획만 시험(사진 한 장 사용)')
    ap.add_argument('--goal', help='한 번만 실행할 지시(없으면 대화형 입력)')
    ap.add_argument('--device', default='cuda')
    ap.add_argument('--no-explain', action='store_true', help='실패해도 LLM 설명 안 함')
    args, ros_args = ap.parse_known_args()
    log = lambda s: print(s, flush=True)

    io = None
    if args.dry_run:
        ex = DryExecutor(args.dry_run, log)
    else:
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        from vla_core import RobotIO, load_policy
        if args.policy is None:
            ap.error('정책 체크포인트 경로가 필요합니다')
        log('VLA 모델 불러오는 중…')
        policy, kind = load_policy(args.policy, args.device)
        rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
        io = RobotIO('vla_agent')
        ex = Executor(io, policy, args.execute, log)
        log(f'준비 완료 (VLA {kind}, {"실행" if args.execute else "그림자: VLA 예측만·기술 안 보냄"})')

    state = {'thread': None, 'stop': threading.Event()}

    def start(goal):
        if state['thread'] and state['thread'].is_alive():
            state['stop'].set()
            state['thread'].join(timeout=5)
        state['stop'] = threading.Event()
        from request_log import RequestLog
        rec = RequestLog(goal, 'agent', environment='offline' if args.dry_run else 'real',
                         input_source='test_input' if args.dry_run else 'live_model',
                         meta={'policy': str(args.policy), 'execute': args.execute, 'planner': MODEL})
        state['thread'] = threading.Thread(target=agent_loop, args=(ex, goal, state['stop'], log),
                                           kwargs={'rec': rec, 'explain_fail': not args.no_explain}, daemon=True)
        state['thread'].start()

    try:
        if args.goal:
            start(args.goal)
            state['thread'].join()
            return
        log("지시를 입력하세요. 새 지시 = 즉시 전환, '정지' = 멈춤, 'q' = 종료")
        while True:
            text = input('지시 > ').strip()
            if text.lower() in ('q', 'exit', '종료'):
                break
            if text in ('정지', '멈춰', 'stop'):
                state['stop'].set()
                if io:
                    io.stop_base()
                    io.send_json(io.pick_task, {'action': 'stop'})
                log('[정지]')
                continue
            if text:
                start(text)
    except KeyboardInterrupt:
        pass
    finally:
        state['stop'].set()
        if io:
            io.close()
            import rclpy
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
