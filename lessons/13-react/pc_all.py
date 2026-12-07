#!/usr/bin/env python3
"""PC 통합 실행기 — 명령 하나로 로컬 LLM(gemma4)·VLA·음성 입출력을 준비하고, 말로 로봇 명령과 일반 대화를 받는다.

Pi의 `ros2 launch ~/pi_all.launch.py`에 해당하는 PC 쪽 진입점이다. 설계·정책은 PC_ALL.md.

  마이크 ─▶ voice_bridge(별도 프로세스, ai-style-mixer venv: VAD·STT CPU small int8·TTS CPU)
              │ stdout JSON Lines: ready / stop / wake / utterance / said / error
              ▼
  pc_all.py ─ stop        ──▶ 즉시 정지(LLM·계획·스레드 join을 기다리지 않음) + 취소된 작업의 늦은 명령 차단
            ─ utterance   ──▶ 분기: 로봇 명령 → (needs_confirm면 확인) → vla_agent 계획·실행
                                    상태 질문 → 현재 작업 상태로 답
                                    일반 대화 → 같은 gemma(같은 num_ctx·keep_alive)로 짧게 답
            ─ 안내        ──▶ 브리지 stdin {"type":"say"} → said로 완료 확인

모드(기본은 로봇이 움직이지 않음):
  (기본)        ROS + VLA 정책 로드, 그림자 모드: VLA는 예측만, Pi 기술은 안 보냄
  --execute     실제 실행(바퀴·팔이 움직임)
  --no-robot    ROS·VLA 없이 음성+LLM만(계획은 --dry-image 사진으로, 단계 결과는 가상 성공)
  --mock FILE   네트워크·장치 없는 모의 시험(가짜 브리지·가짜 LLM·가짜 로봇)

시작(PC):
  cd ~/waffle-mpx-lyrical/lessons/13-react && source ../../tools/lyrical_env.bash && export ROS_DOMAIN_ID=23
  PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages" HF_HUB_OFFLINE=1 \\
    ~/IsaacLab/.venv/bin/python pc_all.py ~/pick_runs/real-pick-vla-delta.pt            # 그림자(안 움직임)
    ~/IsaacLab/.venv/bin/python pc_all.py ~/pick_runs/real-pick-vla-delta.pt --execute  # 실제 실행
종료: Ctrl+C(로봇 정지 → 브리지 종료 → 정리). 말로 '로봇아 프로그램 종료'.
"""
import argparse
import json
import os
import re
import signal
import subprocess
import sys
import threading
import time
import uuid
from pathlib import Path
from urllib.request import Request, urlopen

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import arm_task_ledger  # noqa: E402
import vla_agent  # noqa: E402

STYLE_DIR = Path.home() / 'git/BEOM/ai-style-mixer'
STYLE_PY = STYLE_DIR / '.venv/bin/python'
THINK = {'off': False, 'on': True, 'low': 'low', 'medium': 'medium', 'high': 'high'}

# 로봇 명령으로 바로 보는 말 = '동작 지시' 낱말(동사형). 사물 명사(캔·병·팔)만 있으면 LLM이 가른다(검토 P2).
ACTION_RE = re.compile(r'(집어|잡아|주워|넣어|놓아|내려놔|버려|수거해|치워|가져와|갖다\s*놔|옮겨|앞으로\s*가|뒤로\s*가|'
                       r'물러나|돌아|회전해|이동해|가\s*줘|와\s*줘|찾아|열어|접어)')
# 질문·부정·가정이면 동작 낱말이 있어도 LLM 분기로(예: '캔 집어 줄 수 있어?', '앞으로 가지 마')
NOT_ORDER_RE = re.compile(r'(\?|뭐|어디|왜|어떻게|언제|누가|몇|수\s*있|가능|인가|일까|하니|했니|나요|까요|어때|'
                          r'하지\s*마|가지\s*마|말고|안\s*돼|않|못\s*해|면\s*어떨|라면)')
STATUS_RE = re.compile(r'(뭐\s*하고|뭐하|상태|어디까지|몇\s*개|끝났|진행|하고\s*있)')
# 확인 대답은 정규화한 문장 전체가 아래 중 하나와 같아야 함(앞부분만 같으면 안 됨, 검토 P1-3)
YES_SET = {'네', '예', '응', '어', '그래', '맞아', '맞아요', '좋아', '좋아요', '해', '해줘', '해주세요', '해요', '실행',
           '실행해', '실행해줘', '진행', '진행해', '진행해줘', '네해줘', '네해주세요', '응해줘', '오케이', '네맞아요', '네네'}
NO_SET = {'아니', '아니요', '아니오', '아뇨', '아니야', '취소', '취소해', '취소해줘', '하지마', '하지마세요', '안해',
          '됐어', '됐어요', '아니하지마', '노'}
# 확인 대답의 의심 표시 중 'short_speech'(짧은 말)는 '네'가 원래 짧으므로 허용, 나머지는 다시 묻기
CONFIRM_OK_DOUBTS = {'short_speech'}
QUIT_RE = re.compile(r'(프로그램\s*(종료|꺼|끝)|실행기\s*(종료|꺼))')

ROUTER_SCHEMA = {'type': 'object', 'properties': {
    'intent': {'type': 'string', 'enum': ['robot', 'chat']},
    'goal': {'type': 'string'}, 'reply': {'type': 'string'}},
    'required': ['intent', 'goal', 'reply']}


def now():
    return time.monotonic()


class Bridge:
    """음성 브리지 하위 프로세스. stdout은 JSON Lines만, stderr는 따로 계속 읽어 파일에 기록."""

    def __init__(self, cmd, cwd, on_msg, on_exit, err_log, env=None):
        self.on_msg, self.on_exit = on_msg, on_exit
        self.proc = subprocess.Popen(cmd, cwd=cwd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=subprocess.PIPE, text=True, bufsize=1, env=env,
                                     start_new_session=True)   # Ctrl+C가 자식에게 직접 가지 않게(정리 순서를 우리가 정함)
        self.wlock = threading.Lock()
        self.next_id = 0
        self.said = {}            # id → said 메시지
        self.said_cv = threading.Condition()
        self.err_f = open(err_log, 'a', encoding='utf-8')
        threading.Thread(target=self._read_err, daemon=True).start()
        threading.Thread(target=self._read_out, daemon=True).start()

    def _read_err(self):
        for line in self.proc.stderr:
            self.err_f.write(line)
            self.err_f.flush()

    def _read_out(self):
        for line in self.proc.stdout:
            line = line.strip()
            if not line:
                continue
            try:
                msg = json.loads(line)
            except ValueError:
                self.err_f.write(f'[pc_all] stdout에 JSON이 아닌 줄: {line[:200]}\n')
                continue
            if msg.get('type') == 'said':
                with self.said_cv:
                    self.said[msg.get('id')] = msg
                    self.said_cv.notify_all()
            self.on_msg(msg)
        self.on_exit(self.proc.wait())   # EOF = 브리지 종료

    def send(self, obj):
        try:
            with self.wlock:
                self.proc.stdin.write(json.dumps(obj, ensure_ascii=False) + '\n')
                self.proc.stdin.flush()
            return True
        except (BrokenPipeError, ValueError, OSError):
            return False

    def say(self, text, listen=True, pre=None):
        with self.wlock:
            self.next_id += 1
            sid = f's{self.next_id}'
        if pre:
            pre(sid)
        self.send({'type': 'say', 'text': text, 'id': sid, 'listen': listen})
        return sid

    def wait_said(self, sid, timeout):
        end = now() + timeout
        with self.said_cv:
            while sid not in self.said:
                left = end - now()
                if left <= 0 or self.proc.poll() is not None:
                    return None
                self.said_cv.wait(left)
            return self.said[sid]

    def close(self, timeout=5.0):
        """우리가 띄운 브리지만 끝낸다: quit → stdin 닫기 → 기다림 → SIGTERM → SIGKILL."""
        if self.proc.poll() is None:
            self.send({'type': 'quit'})
            try:
                self.proc.stdin.close()
            except OSError:
                pass
            try:
                self.proc.wait(timeout)
            except subprocess.TimeoutExpired:
                self.proc.terminate()
                try:
                    self.proc.wait(3)
                except subprocess.TimeoutExpired:
                    self.proc.kill()
                    self.proc.wait()
        self.err_f.flush()
        return self.proc.returncode


class Job:
    def __init__(self, token, goal):
        self.token, self.goal = token, goal
        self.stop = threading.Event()
        self.cancelled = False
        self.thread = None
        self.result = None
        self.t0 = now()
        self.pi_busy = False      # Pi에 맡긴 기술이 아직 끝 상태를 안 알림
        self.wait_pi, self.seq0 = False, 0
        self.wait_arm = False     # 공유 팔 원장에 미확인 R6 팔 작업이 있었음(Codex R3-A)


class GuardedIO:
    """작업별 RobotIO 대리자.
    - 취소된 작업의 발행은 버린다(정지 명령만 통과). 발행과 취소가 같은 잠금(pub_lock)을 쓰므로 취소 뒤엔 하나도 안 나감.
    - 바퀴 속도를 사용자 결정값으로 자름(--max-vx 0.08, --max-wz 0.20).
    - Pi에 맡긴 기술(/pick_task)이 아직 도는지 기록(job.pi_busy) → 새 지시가 오면 Pi 취소 완료를 기다린 뒤 시작."""

    def __init__(self, io, job, launcher):
        self._io, self._job, self._L = io, job, launcher
        self._lock = launcher.pub_lock
        # Codex R3-A (12-06): one arm-task ledger per Launcher, bound to the raw io, shared by every job.
        led = getattr(launcher, 'arm_ledger', None)
        if led is None:
            led = arm_task_ledger.ledger_for(io)
        else:
            arm_task_ledger.bind(io, led)
        self._ledger = led

    @property
    def arm_ledger(self):
        return self._ledger

    def __getattr__(self, name):
        return getattr(self._io, name)

    @property
    def pi_idle_confirmed(self):
        """R6 준비 증거(r6_ready): 이 작업이 취소되지 않았고 런처가 Pi 유휴(첫 probe 완료·대기 중인 Pi 명령 없음)를 확인한 상태."""
        with self._lock:
            return (not self._job.cancelled and bool(self._L.pi_ready) and self._L.pi_pending is None
                    and not self._job.pi_busy)

    def _guard(self, what, fn, is_stop=False):
        with self._lock:
            if self._job.cancelled or (not is_stop and (not self._L.pi_ready or self._L.pi_pending is not None
                                                          or self._ledger.blocked())):
                self._L.on_block(self._job, what)
                return None
            return fn()

    def send_arm_task(self, task):
        """R6 /arm_task with an arm_task_id: guard checks, then ledger marks it pending and publishes, all under pub_lock."""
        with self._lock:
            if (self._job.cancelled or not self._L.pi_ready or self._L.pi_pending is not None or self._ledger.blocked()):
                self._L.on_block(self._job, 'arm_task')
                return False
            return self._ledger.send_task(self._io, task)

    def send_arm_stop(self, task_id):
        """Codex R3-B: a stop scoped to the CURRENT pending arm task id passes even for a cancelled job (it can only
        stop that task; no newer arm task can exist while it is pending). Out of scope -> not sent (None)."""
        with self._lock:
            snap = getattr(self._io, 'arm_snapshot', None)
            seq = snap[0].get('status_seq') if isinstance(snap, tuple) and len(snap) == 2 and isinstance(snap[0], dict) else None
            return self._ledger.send_stop(self._io, task_id, seq, now())

    def send_json(self, pub, d):
        act = d.get('action')
        stop = act == 'stop' or (act == 'twist' and not d.get('vx') and not d.get('wz'))
        if act == 'twist' and not stop:
            d = {**d, 'vx': self._L.clamp(d.get('vx', 0), self._L.a.max_vx), 'wz': self._L.clamp(d.get('wz', 0), self._L.a.max_wz)}

        def go():
            if pub is self._io.pick_task and not stop:
                self._job.pi_busy = True
                self._L.command_serial += 1
                command_id = f'{self._L.session_id}:{self._L.command_serial}'
                self._L.pi_pending = {'command_id': command_id, 'cancel_id': None,
                                      'seq0': self._io.latest.get('pick_seq', 0)}
                self._job.pi_command_id = command_id
                return self._io.send_json(pub, {**d, 'command_id': command_id})
            return self._io.send_json(pub, d)
        return self._guard(act or '?', go, stop)

    def twist(self, vx, wz):
        stop = vx == 0 and wz == 0
        vx, wz = self._L.clamp(vx, self._L.a.max_vx), self._L.clamp(wz, self._L.a.max_wz)
        return self._guard('twist', lambda: self._io.twist(vx, wz), stop)

    def joints(self, pub, names, values, dt):
        return self._guard('joints', lambda: self._io.joints(pub, names, values, dt))

    def stop_base(self):
        return self._guard('stop_base', self._io.stop_base, True)

    def pick_result(self, seq0, states, timeout):
        command_id = getattr(self._job, 'pi_command_id', None)
        d = self._io.pick_result(seq0, states, timeout, command_id=command_id)
        if d is None:
            return None
        if not self._L.wait_pi_idle(self._job, self._L.a.pi_abort_wait):
            return None
        self._job.pi_busy = False
        return d


def norm(text):
    return re.sub(r'[\s.,!?~…·"\'’”]+', '', text or '')


class Launcher:
    def __init__(self, args, io=None, make_executor=None):
        self.a = args
        self.io = io                      # 원본 RobotIO(정지는 이걸로 바로 보냄)
        self.make_executor = make_executor
        self.pub_lock = threading.RLock()  # 잠금 순서: pub_lock → state_lock (재진입: 팔 원장이 같은 잠금을 씀)
        self.arm_ledger = arm_task_ledger.ArmLedger(lock=self.pub_lock)   # Codex R3-A: job과 무관한 팔 미확인 상태
        self.state_lock = threading.Lock()
        self.job = None
        self.pi_pending = None  # independent of Job lifetime; only matching idle ACK clears it
        self.pi_ready = not (getattr(args, 'execute', False) or bool(args.mock))
        self.command_serial = 0
        self.session_id = uuid.uuid4().hex
        self.token = 0
        self.gen = 0                      # 발화 세대: 새 발화·정지·종료마다 +1 → 이전 발화 처리 결과는 무효
        self.pending = None               # 확인 기다리는 명령 {'text','created','t','say_id'}
        self.chat_hist = []
        self.bridge = None
        self.done = threading.Event()
        self.exit_reason = None
        self.exit_code = 0
        self.ready = {}
        self.clamped = 0
        self.log_dir = Path(args.log_dir).expanduser()
        self.log_dir.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime('%Y%m%d-%H%M%S')
        self.log_f = open(self.log_dir / f'pc_all-{stamp}.log', 'a', encoding='utf-8')
        self.err_log = self.log_dir / f'voice_bridge-{stamp}.stderr.log'
        self.summary = {'events': [], 'stops': [], 'blocked': [], 'says': [], 'jobs': [], 'dropped': [], 'placement': {}}
        self.summary['placement']['stt_requested'] = stt_options(args)

    # ---------- 기록 ----------
    def log(self, s):
        line = f'{time.strftime("%H:%M:%S")} {s}'
        print(line, flush=True)
        self.log_f.write(line + '\n')
        self.log_f.flush()

    def ev(self, kind, **kw):
        self.summary['events'].append({'t': round(now(), 3), 'kind': kind, **kw})

    def clamp(self, v, lim):
        v = float(v or 0)
        if abs(v) > lim:
            self.clamped += 1
            return lim if v > 0 else -lim
        return v

    # ---------- 말하기 ----------
    def say(self, text, listen=False, pre=None):
        """pre(sid)는 보내기 전에 불림(said가 먼저 와도 id를 놓치지 않게)."""
        if not self.bridge:
            self.log(f'[말] {text}')
            return None
        sid = self.bridge.say(text, listen, pre=pre)
        self.summary['says'].append({'id': sid, 'text': text, 'listen': listen})
        self.log(f'[말 {sid}] {text}')
        return sid

    # ---------- 브리지 메시지 ----------
    def on_msg(self, msg):
        t = msg.get('type')
        if t == 'stop':                                    # 가장 먼저, 이 스레드에서 바로
            self.emergency_stop('voice', msg)
            return
        if t == 'ready':
            self.ready = msg
            self.summary['placement']['stt'] = {k: msg.get(k) for k in ('stt_device', 'stt_model', 'stt_compute_type', 'follow_up', 'echo_cancel', 'listen')}
            self.log(f'[브리지 준비] STT {msg.get("stt_device")}/{msg.get("stt_model")} · 에코 제거 '
                     f'{msg.get("echo_cancel")} · 호출어 {msg.get("wake")} · 듣기 {msg.get("listen")}')
            self.ev('ready')
            return
        if t == 'utterance':
            with self.state_lock:
                if self.done.is_set():
                    return
                self.gen += 1                              # 이 발화가 가장 새것 → 이전 발화 처리 결과는 무효
                g = self.gen
            msg = {**msg, '_received_at': now()}
            self.ev('utterance', text=msg.get('text'), needs_confirm=msg.get('needs_confirm'), gen=g)
            # 분기·LLM 호출은 따로(브리지 읽기 스레드를 막으면 다음 stop을 늦게 읽음)
            threading.Thread(target=self.handle_utterance, args=(msg, g), daemon=True).start()
            return
        if t == 'said':
            self.ev('said', id=msg.get('id'), completed=msg.get('completed'))
            with self.state_lock:
                p = self.pending
                if p and p.get('say_id') == msg.get('id'):
                    if msg.get('completed') is True and not msg.get('failed'):
                        p['t'] = p['t'] or now()                     # 확인 질문을 다 읽은 때부터 대답 시간을 잼
                    else:
                        self.pending = None                # 질문이 끊김·실패 → 확인 없이 실행하지 않음
                        self.log('[확인 취소] 확인 질문을 끝까지 읽지 못함' + (' (TTS 실패)' if msg.get('failed') else ''))
            return
        if t == 'wake':
            self.log('[호출어] 듣는 중')
            return
        if t == 'error':
            self.log(f'[브리지 오류] {msg.get("text")}' + (' (fatal)' if msg.get('fatal') else ''))
            self.ev('bridge_error', fatal=bool(msg.get('fatal')))
            if msg.get('fatal'):
                self.shutdown('bridge_fatal', 2)
            return
        # 모르는 type은 무시(브리지가 메시지를 늘려도 깨지지 않게)

    def on_bridge_exit(self, code):
        if not self.done.is_set():
            self.log(f'[브리지 종료] 종료 코드 {code} (EOF)')
            self.shutdown('bridge_exit', 2)

    # ---------- 정지 ----------
    def _publish_stop(self):
        """pub_lock 안에서 부름: 바퀴 정지 + Pi 기술 취소."""
        if self.io is None:
            return
        try:
            self.io.stop_base()
            pending = self.pi_pending
            task = {'action': 'stop'}
            if pending is not None:
                pending['cancel_id'] = uuid.uuid4().hex
                task.update(cancel_id=pending['cancel_id'], target_command_id=pending['command_id'])
            self.io.send_json(self.io.pick_task, task)
        except Exception as e:                    # noqa: BLE001
            self.log(f'[정지 발행 오류] {e!r}')
        self._publish_arm_stop()

    def _publish_arm_stop(self):
        """pub_lock 안에서 부름(Codex R3-B): 미확인 R6 팔 작업이 있으면 그 id로 범위를 묶은 정지를 보냄. 확인은 wait_arm_idle."""
        tid = self.arm_ledger.pending_id
        if tid is None or self.io is None:
            return
        try:
            arm_task_ledger.bind(self.io, self.arm_ledger)
            snap = getattr(self.io, 'arm_snapshot', None)
            seq = snap[0].get('status_seq') if isinstance(snap, tuple) and len(snap) == 2 and isinstance(snap[0], dict) else None
            sid = self.arm_ledger.send_stop(self.io, tid, seq, now())
            self.ev('arm_stop_sent', task=tid, stop=sid)
        except Exception as e:                    # noqa: BLE001 - 팔 작업은 미확인 그대로(비정지 출력 차단 유지)
            self.log(f'[팔 정지 발행 오류] {e!r}')

    def emergency_stop(self, source, msg=None):
        t0 = now()
        with self.pub_lock:      # 진행 중인 발행이 끝난 뒤 취소·정지 발행 → 이후 새 작업 생성·발행과 엇갈리지 않음
            with self.state_lock:
                self.gen += 1                       # 처리 중인 발화(분기 LLM 대기 등)도 무효
                job = self.job
                if job:
                    job.cancelled = True
                    job.stop.set()
                had_pending = self.pending is not None
                self.pending = None
            self._publish_stop()
        dt = now() - t0
        rec = {'t': round(t0, 3), 'source': source, 'handled_ms': round(dt * 1000, 2), 'job': job.token if job else None,
               'had_pending': had_pending}
        if msg and msg.get('t_emit'):
            rec['bridge_to_handled_ms'] = round((time.time() - msg['t_emit']) * 1000, 1)
        self.summary['stops'].append(rec)
        self.log(f'[정지] {source} — 처리 {rec["handled_ms"]} ms' + (f', 작업 #{job.token} 취소' if job else ''))
        if source == 'voice':
            self.say('작업을 취소했어요. 다음 지시를 말해 주세요.', listen=True)   # 정지어가 든 문장은 읽지 않음(R032)

    def on_block(self, job, what):
        self.summary['blocked'].append({'job': job.token, 'what': what, 't': round(now(), 3)})
        self.log(f'[차단] 취소된 작업 #{job.token}의 늦은 명령 {what}')

    def valid(self, g):
        return self.gen == g and not self.done.is_set()

    def drop(self, g, why, text):
        self.summary['dropped'].append({'gen': g, 'why': why, 'text': text})
        self.log(f'[무시] "{text}" — {why}')

    # ---------- 발화 처리 ----------
    def handle_utterance(self, msg, g):
        received_at = msg.get('_received_at', now())
        text = (msg.get('text') or '').strip()
        if not text:
            return
        self.log(f'[들음] "{text}"' + (f' (확인 필요: {msg.get("doubts")})' if msg.get('needs_confirm') else ''))
        if QUIT_RE.search(text):
            self.say('실행기를 끝낼게요.', listen=False)
            self.shutdown('voice_quit', 0)
            return
        n = norm(text)
        with self.state_lock:
            p = self.pending
            if p and now() - (p['t'] if p['t'] is not None else p['created']) > \
                    self.a.confirm_timeout + (0 if p['t'] is not None else 30):
                self.pending = p = None
                self.log('[확인 만료]')
        if p:
            if n in YES_SET:
                if p['t'] is None or received_at < p['t']:
                    self.drop(g, '확인 질문 완료 전 수신한 긍정', text)
                    return
                doubts = set(msg.get('doubts') or []) - CONFIRM_OK_DOUBTS
                if msg.get('needs_confirm') and doubts:     # 잘못 들었을 수 있는 '네' → 실행하지 않고 다시 물음
                    self.ask_confirm(p['text'], g, again=True)
                    return
                if not self.start_job(p['text'], g, consume=p, response_t=received_at):
                    self.drop(g, '확인이 이미 쓰였거나 정지·새 발화로 무효', text)
                return
            if n in NO_SET:
                with self.state_lock:
                    if self.pending is p:
                        self.pending = None
                self.say('알겠어요, 하지 않을게요.', listen=True)
                return
            with self.state_lock:            # 다른 말 = 확인 버리고 새 말로 다시 판단(새 지시도 아래 확인을 거침)
                if self.pending is p:
                    self.pending = None
        if n in YES_SET or n in NO_SET:
            self.drop(g, '완료된 확인 질문이 없는 응답', text)
            return
        if STATUS_RE.search(text) and not ACTION_RE.search(text):
            self.say(self.status_text(), listen=True)
            return
        if ACTION_RE.search(text) and not NOT_ORDER_RE.search(text):
            intent, goal, reply = 'robot', text, ''
        else:
            intent, goal, reply = self.route(text)
        if not self.valid(g):                # 분기 LLM을 기다리는 사이 정지·종료·새 발화가 옴
            self.drop(g, '분기 중 정지·종료 또는 더 새 발화', text)
            return
        if intent == 'chat':
            self.say(reply or '음, 다시 말해 줄래요?', listen=True)
            return
        goal = goal or text
        need = self.a.confirm == 'always' or (self.a.confirm == 'auto' and msg.get('needs_confirm'))
        if need:
            self.ask_confirm(goal, g)
            return
        if not self.start_job(goal, g):
            self.drop(g, '작업 시작 직전 정지·종료 또는 더 새 발화', text)

    def ask_confirm(self, goal, g, again=False):
        p = {'text': goal, 'created': now(), 't': None, 'say_id': None}
        with self.state_lock:
            if not self.valid(g):
                return
            self.pending = p
        self.ev('confirm_ask', text=goal, again=again)

        def pre(sid):
            with self.state_lock:
                if self.pending is p:
                    p['say_id'] = sid
        q = ("잘 못 들었어요. 하려면 '네', 아니면 '아니요'라고 다시 말해 주세요." if again
             else f'"{goal}" 이렇게 들었어요. 할까요? 네 또는 아니요로 답해 주세요.')
        self.say(q, listen=True, pre=pre)

    def route(self, text):
        """규칙으로 못 가른 말: gemma 한 번 호출로 로봇 명령인지 대화인지 + 대화면 대답까지."""
        hist = ' / '.join(f'{r}: {m}' for r, m in self.chat_hist[-6:])
        prompt = (
            "너는 분리수거 이동 로봇(바퀴 + 4축 팔, 손목 카메라)의 말동무 겸 비서다. 한국어로만 답한다.\n"
            f"최근 대화: {hist or '없음'}\n"
            f"사용자 말: '{text}'\n"
            "이 말이 로봇에게 지금 몸을 움직이라는 분명한 지시(이동·집기·놓기·수거·찾기)면 intent=robot, "
            "goal=그 지시를 짧은 한국어 명령문으로, reply=''.\n"
            "질문(…뭐야? …할 수 있어?), 부정·금지(…하지 마), 가정, 인사·잡담·감정 표현이면 intent=chat, goal='', "
            "reply=1~2문장의 짧고 친근한 대답. 물건 이름(캔·페트병·종이팩)이나 '팔'이 들어 있어도 지시가 아니면 chat.\n"
            "대답에 '멈춰·정지·그만·스톱·중단·중지' 같은 낱말은 쓰지 마라(음성 정지어로 오인됨).")
        t0 = now()
        try:
            out = vla_agent.ask(prompt, None, schema=ROUTER_SCHEMA, think=THINK[self.a.chat_think])
        except Exception as e:                    # noqa: BLE001
            self.log(f'[분기 오류] {e!r}')
            return 'chat', '', '지금은 대답하기 어려워요. 다시 말해 줄래요?'
        self.ev('route', intent=out.get('intent'), llm_s=round(now() - t0, 2), call=vla_agent.last_call())
        if out.get('intent') == 'chat':
            self.chat_hist += [('사용자', text), ('로봇', out.get('reply', ''))]
        return out.get('intent', 'chat'), out.get('goal', ''), out.get('reply', '')

    def status_text(self):
        with self.state_lock:
            job = self.job
        if not job:
            return '지금은 쉬고 있어요. 지시를 말해 주세요.'
        if job.thread and job.thread.is_alive() and not job.cancelled:
            return f'"{job.goal}" 하는 중이에요. {now() - job.t0:.0f}초 지났어요.'
        return f'마지막 작업 "{job.goal}" 결과는 {job.result or "취소"}예요.'

    # ---------- 작업 ----------
    def start_job(self, goal, g, consume=None, response_t=None):
        """세대 g가 아직 유효하고(정지·종료·더 새 발화 없음) 확인(consume)이 그대로일 때만 같은 잠금 안에서 작업을 만듦.
        이전 작업이 있으면 같은 잠금 안에서 취소 + 바퀴 정지 + Pi 기술 취소(/pick_task stop)를 먼저 보냄."""
        with self.pub_lock:
            with self.state_lock:
                if not self.valid(g):
                    return False
                if consume is not None:
                    if (self.pending is not consume or consume.get('t') is None or
                            response_t is None or response_t < consume['t'] or
                            now() - consume['t'] > self.a.confirm_timeout):
                        return False
                    self.pending = None                  # 확인은 한 번만 쓰임
                old = self.job
                old_running = bool(old and old.thread and old.thread.is_alive() and not old.cancelled)
                wait_pi = self.pi_pending is not None
                wait_arm = self.arm_ledger.blocked()
                if old:
                    old.cancelled = True
                    old.stop.set()
                seq0 = self.io.latest.get('pick_seq', 0) if (self.io is not None and hasattr(self.io, 'latest')) else 0
                if old_running or wait_pi or wait_arm:
                    self._publish_stop()                 # 새 작업 발행보다 먼저 나감(같은 pub_lock)
                if not self.pi_ready and self.pi_pending is None and self.io is not None:
                    probe_id = uuid.uuid4().hex
                    self.pi_pending = {'command_id': None, 'cancel_id': None, 'probe_id': probe_id,
                                       'seq0': self.io.latest.get('pick_seq', 0)}
                    self.io.send_json(self.io.pick_task, {'action': 'idle_query', 'probe_id': probe_id})
                wait_pi = self.pi_pending is not None
                self.token += 1
                job = self.job = Job(self.token, goal)
                job.wait_pi, job.seq0, job.wait_arm = wait_pi, seq0, wait_arm
        ex = self.make_executor(job, self)
        self.summary['jobs'].append({'token': job.token, 'goal': goal, 'waited_pi': wait_pi})
        self.say(f'"{goal}" 시작할게요.', listen=False)
        self.log(f'[작업 #{job.token}] {goal} ({"실행" if self.a.execute else "그림자/모의"})'
                 + (' — 이전 Pi 기술 취소 완료를 기다림' if wait_pi else ''))

        def run():
            if job.wait_pi and not self.wait_pi_idle(job, self.a.pi_abort_wait):
                job.result = 'stopped' if job.cancelled else 'pi_not_idle'
                self.log(f'[작업 #{job.token}] 일치하는 Pi 유휴 ACK 없음 — 실행 차단')
                self.finish_job(job)
                return
            if (job.wait_arm or self.arm_ledger.blocked()) and not self.wait_arm_idle(job, self.a.pi_abort_wait):
                job.result = 'stopped' if job.cancelled else 'arm_unconfirmed'
                self.log(f'[작업 #{job.token}] 팔 작업 {self.arm_ledger.pending_id} 정지 측정 근거 없음 — 실행 차단')
                self.finish_job(job)
                return
            from request_log import RequestLog
            rec = None
            if not self.a.mock:
                rec = RequestLog(goal, 'agent', environment='offline' if self.a.no_robot else 'real',
                                 input_source='voice', meta={'launcher': 'pc_all', 'execute': self.a.execute,
                                                             'planner': vla_agent.MODEL, 'llm': dict(vla_agent.LLM)})
            try:
                job.result = vla_agent.agent_loop(ex, goal, job.stop, lambda s: self.log(f'  #{job.token} {s}'),
                                                  rec=rec, explain_fail=not self.a.no_explain and not self.a.mock)
            except Exception as e:                        # noqa: BLE001
                job.result = f'error({e!r})'
            self.finish_job(job)

        job.thread = threading.Thread(target=run, daemon=True)
        job.thread.start()
        return True

    def wait_pi_idle(self, job, timeout):
        """No lock while waiting; newest cancel/probe identity is rechecked atomically."""
        deadline = now() + timeout
        while now() < deadline and not job.cancelled and not self.done.is_set():
            with self.pub_lock:
                pending = self.pi_pending
                if pending is None:
                    return self.pi_ready
                cancel_id = pending.get('cancel_id')
                match = {'idle_protocol': 1}
                if cancel_id:
                    match['cancel_id'] = cancel_id
                    if pending['command_id'] is not None:
                        match['command_id'] = pending['command_id']
                elif pending.get('probe_id'):
                    match['probe_id'] = pending['probe_id']
                else:
                    match['command_id'] = pending['command_id']
                seq0 = pending['seq0']
            d = self.io.pick_result(seq0, ('idle',), min(.05, max(deadline-now(), 0)), **match)
            if d is not None:
                with self.pub_lock:
                    if self.pi_pending is pending and pending.get('cancel_id') == cancel_id:
                        self.pi_pending = None
                        self.pi_ready = True
                        self.ev('pi_idle', **match)
                        return True
        return False

    def wait_arm_idle(self, job, timeout):
        """Codex R3-A/C: 공유 원장의 미확인 팔 작업이 도착 또는 측정 정지 근거로 풀릴 때까지(잠금 밖에서 대기).
        정지가 아직 안 나갔으면(발행 오류 등) 다시 보냄. 시간 초과·취소면 False(원장은 그대로)."""
        deadline = now() + timeout
        while not self.done.is_set() and not job.cancelled:
            with self.pub_lock:
                if not self.arm_ledger.blocked():
                    return True
                p = self.arm_ledger.pending
                if p is not None and p['stop_id'] is None:
                    self._publish_arm_stop()
                snap = getattr(self.io, 'arm_snapshot', None) if self.io is not None else None
                self.arm_ledger.observe(snap, now())
                if not self.arm_ledger.blocked():
                    self.ev('arm_idle', task=p['task_id'] if p else None)
                    return True
            if now() >= deadline:
                return False
            time.sleep(.02)
        return False

    def finish_job(self, job):
        for j in self.summary['jobs']:
            if j['token'] == job.token:
                j['result'] = job.result
        self.log(f'[작업 #{job.token} 끝] {job.result}')
        with self.state_lock:
            current = self.job is job and not job.cancelled
        if current and not self.done.is_set():
            ok = job.result in ('done', 'all_steps_done')
            self.say('다 했어요.' if ok else f'잘 안 됐어요. 결과는 {job.result}예요.', listen=True)

    # ---------- 종료 ----------
    def shutdown(self, reason, code=0):
        with self.pub_lock:
            with self.state_lock:
                if self.done.is_set():
                    return
                self.done.set()                          # 잠금 안에서 → 이후 어떤 발화도 작업을 만들 수 없음
                self.exit_reason, self.exit_code = reason, code
        self.log(f'[종료] {reason}')
        self.emergency_stop('shutdown')

    def finish(self):
        with self.state_lock:
            job = self.job
        if job and job.thread:
            job.thread.join(timeout=3)
            if job.thread.is_alive():
                self.log('[종료] 작업 스레드가 3초 안에 안 끝남(LLM 응답 대기 중일 수 있음) — 명령은 차단된 상태로 둠')
        if self.bridge:
            code = self.bridge.close()
            self.summary['bridge_exit_code'] = code
            self.summary['bridge_pid'] = self.bridge.proc.pid
        self.summary['exit_reason'] = self.exit_reason
        self.summary['clamped'] = self.clamped
        if self.a.summary:
            Path(self.a.summary).write_text(json.dumps(self.summary, ensure_ascii=False, indent=1))
        self.log(f'[정리 끝] 브리지 stderr 기록: {self.err_log}')


# ---------------- 준비 확인 ----------------
def http_json(url, body=None, timeout=10):
    data = None if body is None else json.dumps(body).encode()
    req = Request(url, data=data, headers={'Content-Type': 'application/json'})
    with urlopen(req, timeout=timeout) as r:
        return json.load(r)


def check_ollama(log):
    """Ollama가 이미 떠 있는지 확인하고 gemma를 우리 설정(num_ctx·keep_alive)으로 올린 뒤 GPU 적재율을 표시.
    Ollama를 띄우거나 끄지 않는다(우리 것이 아님)."""
    L = vla_agent.LLM
    try:
        tags = http_json(L['url'] + '/api/tags', timeout=3)
    except Exception as e:                            # noqa: BLE001
        raise SystemExit(f'Ollama에 연결할 수 없습니다({L["url"]}): {e}\n  → 다른 터미널에서 `ollama serve`(또는 서비스)를 먼저 켜 주세요.')
    names = [m['name'] for m in tags.get('models', [])]
    if vla_agent.MODEL not in names:
        raise SystemExit(f'{vla_agent.MODEL} 모델이 없습니다(있는 것: {names}). 받기는 사용자 승인 후 `ollama pull {vla_agent.MODEL}`.')
    t0 = time.monotonic()
    http_json(L['url'] + '/api/generate', {'model': vla_agent.MODEL, 'prompt': '', 'keep_alive': L['keep_alive'],
                                           'options': {'num_ctx': L['num_ctx']}}, timeout=120)
    ps = http_json(L['url'] + '/api/ps', timeout=5)
    m = next((x for x in ps.get('models', []) if x.get('name') == vla_agent.MODEL), None)
    if not m:
        raise SystemExit('gemma가 올라가지 않았습니다(/api/ps에 없음).')
    pct = 100.0 * m.get('size_vram', 0) / max(m.get('size', 1), 1)
    info = {'model': vla_agent.MODEL, 'gpu_pct': round(pct, 1), 'size_gb': round(m.get('size', 0) / 1e9, 2),
            'vram_gb': round(m.get('size_vram', 0) / 1e9, 2), 'num_ctx': m.get('context_length', L['num_ctx']),
            'load_s': round(time.monotonic() - t0, 1)}
    log(f'[Ollama] {vla_agent.MODEL}: GPU {info["gpu_pct"]}% ({info["vram_gb"]}/{info["size_gb"]} GB), '
        f'num_ctx {info["num_ctx"]}, keep_alive {L["keep_alive"]}, think {L["think"]}')
    try:   # Ollama llamacpp 실행기는 size를 작게 보고하는 경우가 있어(실측 349 MB) 전체 그래픽 메모리도 같이 표시
        used, total = subprocess.run(['nvidia-smi', '--query-gpu=memory.used,memory.total', '--format=csv,noheader,nounits'],
                                     capture_output=True, text=True, timeout=5).stdout.split('\n')[0].split(',')
        info['gpu_used_mb'], info['gpu_total_mb'] = int(used), int(total)
        log(f'[GPU] 전체 사용 {int(used)}/{int(total)} MiB (nvidia-smi)')
    except Exception:                                 # noqa: BLE001
        pass
    if pct < 99.0:
        log('[경고] gemma 일부가 CPU에 있음 → 응답이 크게 느려짐. Isaac Sim·학습 등 GPU를 쓰는 다른 프로그램을 확인하세요.')
    return info


def stt_options(a):
    """시작 때 고정할 STT 배치. GPU 선택 실패를 CPU 전환으로 숨기지 않는다."""
    device, model, compute = a.stt_device, a.stt_model, a.stt_compute_type
    if device not in ('cpu', 'cuda'):
        raise ValueError('STT 장치는 cpu 또는 cuda여야 합니다')
    if not model.strip():
        raise ValueError('STT 모델 이름이 비었습니다')
    allowed = {'cpu': {'auto', 'int8', 'float32'},
               'cuda': {'auto', 'int8_float16', 'float16', 'float32'}}
    if compute not in allowed[device]:
        raise ValueError(f'STT {device}에서 지원하도록 정한 계산 형식이 아닙니다: {compute}')
    if compute == 'auto':
        compute = 'int8' if device == 'cpu' else 'int8_float16'
    owned = ('--stt-device', '--stt-model', '--stt-compute-type')
    for arg in a.bridge_arg:
        key = arg.split('=', 1)[0]
        if key.startswith('--') and any(flag.startswith(key) for flag in owned):
            raise ValueError('STT 옵션은 --bridge-arg 대신 실행기의 --stt-device/--stt-model/--stt-compute-type으로 지정하세요')
    return {'stt_device': device, 'stt_model': model, 'stt_compute_type': compute}


def bridge_cmd(a):
    opts = stt_options(a)
    common = ['--wake', a.wake, '--listen', a.listen,
              '--stt-device', opts['stt_device'], '--stt-model', opts['stt_model'],
              '--stt-compute-type', opts['stt_compute_type'], '--follow-up', '30']
    if a.mock:
        return [sys.executable, str(HERE / 'voice_bridge_mock.py'), '--scenario', a.mock, *common], str(HERE)
    return [str(STYLE_PY), 'scripts/voice_bridge.py', *common, *a.bridge_arg], str(STYLE_DIR)


# ---------------- 모의(장치 없음) ----------------
class FakeIO:
    """RobotIO 흉내: 발행을 기록하고, /pick_task는 Pi pi_pick_ik처럼 worker 하나로 처리(stop = abort, 도는 중엔 busy)."""
    pick_task, base, arm_task, arm, grip = 'pick_task', 'base', 'arm_task', 'arm', 'grip'

    def __init__(self, launcher, pi_s):
        self.L, self.pi_s = launcher, pi_s
        self.latest = {'pick_seq': 0, 'pick': None}
        self.sent = launcher.summary.setdefault('published', [])
        self.pi_states = launcher.summary.setdefault('pi_states', [])
        self.cv = threading.Condition()
        self.worker, self.abort, self.wid = None, threading.Event(), 0
        self.last_ack_s = None
        self.active = False
        self.command_id = None
        self.cancel_waiters = []
        self.events = []
        self.cleanup_s = .05

    def _status(self, state, wid, **kw):
        with self.cv:
            d = {'state': state, 'worker': wid, 'command_id': self.command_id, **kw}
            self.latest['pick_seq'] += 1
            self.latest['pick'] = d
            self.events.append((self.latest['pick_seq'], dict(d)))
            self.pi_states.append({'t': round(now(), 3), **d})
            self.cv.notify_all()

    def send_json(self, pub, d):
        self.sent.append({'t': round(now(), 3), 'pub': pub, 'd': d})
        if pub != self.pick_task:
            return
        with self.cv:
            action = d.get('action')
            if action == 'idle_query':
                self._status('busy' if self.active else 'idle', self.wid,
                             idle_protocol=1, probe_id=d.get('probe_id'))
                return
            if action == 'stop':
                self.abort.set()
                cancel, target = d.get('cancel_id'), d.get('target_command_id')
                if cancel:
                    if not self.active:
                        self._status('idle', self.wid, idle_protocol=1, cancel_id=cancel, command_id=target)
                    elif target is None or target == self.command_id:
                        self.cancel_waiters.append((cancel, self.command_id))
                    else:
                        self._status('cancel_mismatch', self.wid, cancel_id=cancel, command_id=target)
                return
            if self.active:
                self._status('busy', self.wid, command_id=d.get('command_id'), active_command_id=self.command_id)
                return
            self.abort.clear()
            self.wid += 1
            self.active, self.command_id = True, d.get('command_id')
            wid, command_id = self.wid, self.command_id

        def work():
            end = now() + self.pi_s
            while now() < end and not self.abort.is_set():
                self.sent.append({'t': round(now(), 3), 'pub': 'pi_arm', 'd': {'action': 'move', 'worker': wid}})
                time.sleep(.02)
            self._status('aborted' if self.abort.is_set() else 'moved', wid)
            self._status('record_end', wid)  # terminal must survive this following state
            time.sleep(self.cleanup_s)
            with self.cv:
                self.sent.append({'t': round(now(), 3), 'pub': 'pi_base', 'd': {'action': 'stop', 'worker': wid}})
                self.active = False
                self._status('idle', wid, idle_protocol=1, command_id=command_id)
                waiters, self.cancel_waiters = self.cancel_waiters, []
                for cancel, target in waiters:
                    self._status('idle', wid, idle_protocol=1, command_id=target, cancel_id=cancel)
        self.worker = threading.Thread(target=work, daemon=True)
        self.worker.start()

    def pick_result(self, seq0, states, timeout, **match):
        end = now() + timeout
        with self.cv:
            while True:
                for seq, d in self.events:
                    if seq > seq0 and d['state'] in states and all(d.get(k) == v for k,v in match.items()):
                        return dict(d)
                left = end - now()
                if left <= 0:
                    return None
                self.cv.wait(left)

    def twist(self, vx, wz):
        self.send_json(self.base, {'action': 'twist', 'vx': vx, 'wz': wz})

    def stop_base(self):
        self.twist(0, 0)
        self.send_json(self.base, {'action': 'stop', 'value': 0})

    def joints(self, pub, names, values, dt):
        self.send_json(pub, {'action': 'joints', 'values': list(values)})

    def close(self):
        pass


class MockExecutor:
    """vla 단계: 0.1 s 간격 twist 10번(일부러 stop을 확인하지 않음 → 늦은 명령 차단 시험).
    move 단계: 실제 Executor.skill처럼 Pi(/pick_task)에 맡기고 결과를 기다림."""

    def __init__(self, io, step_s):
        self.io, self.step_s = io, step_s
        self.rec, self.last_metrics = None, {}

    def holding(self):
        return False

    def image(self):
        return None

    def run(self, step, text, value, stop):
        if step == 'move':
            seq0 = self.io.latest['pick_seq']
            self.io.send_json(self.io.pick_task, {'action': 'move', 'value': value})
            d = self.io.pick_result(seq0, ('moved', 'error', 'aborted', 'busy'), 30)
            return 'no_response' if d is None else d['state']
        for _ in range(10):
            self.io.twist(0.3, 0.0)                    # 일부러 상한(0.08)보다 큼 → 자르기 시험
            time.sleep(self.step_s / 10)
        return 'interrupted' if stop.is_set() else f'{step} ok'


def mock_ask(plan_s, route_s):
    def ask(prompt, img_b64, schema=None, think=None):
        vla_agent._TL.last = dict(think=think, mock=True)
        if schema is ROUTER_SCHEMA:
            time.sleep(route_s)                        # 분기 LLM 대기 — 이 사이 stop·종료·새 발화 시험
            said = prompt.split("사용자 말: '")[1].split("'")[0]
            if '부탁' in said or '정리' in said:
                return {'intent': 'robot', 'goal': said, 'reply': ''}
            return {'intent': 'chat', 'goal': '', 'reply': '안녕하세요! 오늘도 같이 정리해 봐요.'}
        time.sleep(plan_s)                             # 계획(생각) 중 — 이 사이에 stop이 와도 바로 처리돼야 함
        return {'reason': '모의 계획', 'steps': [{'step': 'vla', 'text': 'Pick up the red block.', 'value': 0},
                                                 {'step': 'move', 'text': '', 'value': 0.2},
                                                 {'step': 'done', 'text': '', 'value': 0}]}
    return ask


# ---------------- think 비교(실제 Ollama) ----------------
def bench_think(a, log):
    import base64
    img = base64.b64encode(Path(a.dry_image).read_bytes()).decode()
    goals = ['빨간 블록을 집어서 앞에 놓아 줘', '왼쪽으로 90도 돌고 30센티 앞으로 가', '캔을 찾아서 집은 다음 뒤로 20센티 물러나']
    rows = []
    for mode in a.bench_think.split(','):
        for g in goals:
            t0 = now()
            try:
                plan = vla_agent.ask(vla_agent.planner_prompt(g, False, []), img, think=THINK[mode])
                steps = ' → '.join(vla_agent.describe(s) for s in plan.get('steps', []))
            except Exception as e:                        # noqa: BLE001
                steps = f'오류 {e!r}'
            c = vla_agent.last_call()
            rows.append({'think': mode, 'goal': g, 'wall_s': round(now() - t0, 2), 'out_tokens': c.get('out_tokens'),
                         'thinking_chars': c.get('thinking_chars'), 'plan': steps})
            log(f'[think {mode}] {rows[-1]["wall_s"]} s, 출력 {c.get("out_tokens")} 토큰, 생각 {c.get("thinking_chars")}자 | {g} → {steps}')
    out = Path(a.log_dir).expanduser() / f'think_bench-{time.strftime("%Y%m%d-%H%M%S")}.json'
    out.write_text(json.dumps(rows, ensure_ascii=False, indent=1))
    log(f'[think 비교] {out}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('policy', type=Path, nargs='?', help='VLA 체크포인트(기본 모드·--execute에 필요)')
    ap.add_argument('--execute', action='store_true', help='실제 실행(바퀴·팔이 움직임). 없으면 그림자 모드')
    ap.add_argument('--no-robot', action='store_true', help='ROS·VLA 없이 음성+LLM만(--dry-image 필요)')
    ap.add_argument('--dry-image', type=Path, help='--no-robot·--bench-think에서 계획에 쓸 사진')
    ap.add_argument('--mock', metavar='SCENARIO.json', help='장치·네트워크 없는 모의 시험')
    ap.add_argument('--mission', nargs='?', const='', metavar='FIXTURE.json',
                    help='분리수거 미션 모의(--mock과 함께만, 운영 연결 아님). fixture 없으면 운영 기본값이라 집기 거부')
    ap.add_argument('--mock-plan-s', type=float, default=1.5, help='모의 계획(LLM) 지연')
    ap.add_argument('--mock-route-s', type=float, default=0.05, help='모의 분기(LLM) 지연')
    ap.add_argument('--mock-step-s', type=float, default=1.0, help='모의 vla 단계 길이')
    ap.add_argument('--mock-pi-s', type=float, default=0.3, help='모의 Pi 기술(move) 길이')
    ap.add_argument('--think', choices=THINK, default='off', help='계획(gemma) thinking. 기본 off(생각 토큰 없이 바로 JSON)')
    ap.add_argument('--chat-think', choices=THINK, default='off', help='분기·대화 호출의 thinking')
    ap.add_argument('--num-ctx', type=int, default=4096, help='모든 gemma 호출의 문맥 길이(챗봇 .env PERSONA_LLM_NUM_CTX와 맞출 것)')
    ap.add_argument('--keep-alive', default='10m')
    ap.add_argument('--confirm', choices=['auto', 'always', 'never'], default=None,
                    help='로봇 명령 실행 전 확인. 기본: --execute면 always, 아니면 auto(브리지 needs_confirm일 때만)')
    ap.add_argument('--confirm-timeout', type=float, default=30.0, help='확인 질문을 다 읽은 뒤 대답을 기다리는 초')
    ap.add_argument('--max-vx', type=float, default=0.08, help='PC가 보내는 전진 속도 상한(m/s, 사용자 결정 0.08)')
    ap.add_argument('--max-wz', type=float, default=0.20, help='PC가 보내는 회전 속도 상한(rad/s, 사용자 결정 0.20)')
    ap.add_argument('--pi-abort-wait', type=float, default=8.0, help='새 지시 때 이전 Pi 기술 취소 완료를 기다리는 초')
    ap.add_argument('--wake', default='로봇')
    ap.add_argument('--listen', default='enrolled', choices=['enrolled', 'all'])
    ap.add_argument('--stt-device', choices=['cpu', 'cuda'], default='cpu', help='STT 장치(기본 cpu, cuda는 동시 VRAM 확인 후 명시 선택)')
    ap.add_argument('--stt-model', default='small', help='STT 모델(기본 small)')
    ap.add_argument('--stt-compute-type', choices=['auto', 'int8', 'int8_float16', 'float16', 'float32'], default='auto',
                    help='auto: CPU int8 / CUDA int8_float16. 장치와 맞지 않는 조합은 시작 전에 거부')
    ap.add_argument('--bridge-arg', action='append', default=[], help='브리지에 그대로 넘길 인자(여러 번)')
    ap.add_argument('--no-explain', action='store_true')
    ap.add_argument('--device', default='cuda')
    ap.add_argument('--log-dir', default='~/robot_requests/pc_all')
    ap.add_argument('--summary', help='종료 때 요약 JSON(시험용)')
    ap.add_argument('--bench-think', metavar='off,on', help='계획 지연·결과를 think 설정별로 비교하고 끝냄(--dry-image 필요)')
    a, ros_args = ap.parse_known_args()
    try:
        stt_options(a)  # 모델/ROS/로그 자원을 얻기 전에 옵션 충돌·계산형식 검사
    except ValueError as exc:
        ap.error(str(exc))
    if a.mission is not None and (not a.mock or a.execute or a.no_robot or a.policy or a.bench_think):
        ap.error('--mission은 --mock 모의에서만 씁니다(실행·그림자·로봇 없음 모드와 같이 쓸 수 없음)')
    if a.confirm is None:
        a.confirm = 'always' if a.execute or a.mission is not None else 'auto'
    vla_agent.LLM.update(think=THINK[a.think], num_ctx=a.num_ctx, keep_alive=a.keep_alive)

    if a.bench_think:
        if not a.dry_image:
            ap.error('--bench-think에는 --dry-image가 필요합니다')
        check_ollama(print)
        bench_think(a, print)
        return

    io = None
    ros_up = False
    L = Launcher(a)
    L.log(f'[시작] 모드: {"모의" if a.mock else "로봇 없음" if a.no_robot else "실행" if a.execute else "그림자(안 움직임)"}'
          f' · 계획 think {a.think} · 대화 think {a.chat_think} · num_ctx {a.num_ctx} · 확인 {a.confirm}'
          f' · 속도 상한 {a.max_vx} m/s·{a.max_wz} rad/s')
    L.log(f'[STT 요청] {stt_options(a)} (브리지 ready의 실제값은 별도 기록)')

    def on_sig(signum, frame):
        L.shutdown('ctrl_c' if signum == signal.SIGINT else 'sigterm', 130 if signum == signal.SIGINT else 143)
    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)
    try:                                       # 준비 단계(모델 로드·ROS) 중 실패·Ctrl+C도 같은 정리로
        if a.mock:
            vla_agent.ask = mock_ask(a.mock_plan_s, a.mock_route_s)
            io = FakeIO(L, a.mock_pi_s)
            L.summary['placement'].update(gemma={'mock': True}, vla={'mock': True})
            make = lambda job, l: MockExecutor(GuardedIO(io, job, l), a.mock_step_s)  # noqa: E731
            if a.mission is not None:              # Lv3 L3-45 Q2: 모의 미션(mission_sim_adapter는 여기서만 불러옴)
                import mission_sim_adapter
                io, mk = mission_sim_adapter.build(L, a.mission, FakeIO, a.mock_pi_s)
                vla_agent.ask = mission_sim_adapter.mission_ask(vla_agent.ask, a.mock_plan_s)
                make = lambda job, l: mk(GuardedIO(io, job, l), job, l.log)  # noqa: E731
        else:
            L.summary['placement']['gemma'] = check_ollama(L.log)
            if a.no_robot:
                if not a.dry_image:
                    ap.error('--no-robot에는 --dry-image가 필요합니다')
                make = lambda job, l: vla_agent.DryExecutor(a.dry_image, l.log)  # noqa: E731
            else:
                if a.policy is None:
                    ap.error('VLA 체크포인트가 필요합니다(로봇 없이 시험은 --no-robot --dry-image 사진)')
                import rclpy
                import torch
                from rclpy.signals import SignalHandlerOptions
                from vla_core import RobotIO, load_policy
                L.log('VLA 모델 불러오는 중…')
                policy, kind = load_policy(a.policy, a.device)
                vram = round(torch.cuda.memory_allocated() / 1e9, 2) if a.device.startswith('cuda') else 0
                L.summary['placement']['vla'] = {'kind': kind, 'device': a.device, 'torch_vram_gb': vram}
                L.log(f'[VLA] {kind} · {a.device} · torch {vram} GB')
                rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
                ros_up = True
                io = RobotIO('pc_all')
                make = lambda job, l: vla_agent.Executor(GuardedIO(io, job, l), policy, a.execute, l.log)  # noqa: E731
        L.io = io if not a.no_robot else None
        L.make_executor = make
        if L.done.is_set():
            raise SystemExit(L.exit_code)
        cmd, cwd = bridge_cmd(a)
        if not a.mock and not STYLE_PY.exists():
            raise SystemExit(f'음성 브리지 Python이 없습니다: {STYLE_PY}')
        L.log(f'[브리지 시작] {" ".join(cmd)}')
        L.bridge = Bridge(cmd, cwd, L.on_msg, L.on_bridge_exit, L.err_log)
        while not L.done.wait(0.2):
            pass
    finally:
        if not L.done.is_set():
            L.shutdown('startup_error', 1)
        L.finish()
        if io is not None and not a.mock:
            io.close()
        if ros_up:
            import rclpy
            rclpy.try_shutdown()
        L.log('[끝] Ollama는 그대로 둠(실행기가 띄운 것이 아님)')
    sys.exit(L.exit_code)


if __name__ == '__main__':
    main()
