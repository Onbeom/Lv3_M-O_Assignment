#!/usr/bin/env python3
"""voice_bridge.py 흉내(모의 시험용, 마이크·모델·네트워크 없음). 같은 JSON Lines 규약.

시나리오 JSON: {"events": [{"t": 초(ready 기준), "msg": {...}} | {"t": 초, "exit": 코드} | {"t": 초, "close_stdout": true}],
               "stderr_lines": 숫자(stderr 소음 줄 수, 파이프 막힘 시험), "say_s": 읽기 시간}
stdin의 say마다 say_s 뒤 said(completed true). stop 메시지를 내면 읽던 say는 completed false.
"""
import argparse
import json
import sys
import threading
import time

ap = argparse.ArgumentParser()
ap.add_argument('--scenario', required=True)
ap.add_argument('--record')
a, rest = ap.parse_known_args()
sc = json.load(open(a.scenario))
out_lock = threading.Lock()
speaking = {}          # id → 취소 Event
got = []


def emit(obj):
    with out_lock:
        sys.stdout.write(json.dumps(obj, ensure_ascii=False) + '\n')
        sys.stdout.flush()


def opt(name, default=None):
    return rest[rest.index(name) + 1] if name in rest else default


say_q = []
say_ev = threading.Event()
cur = {'ev': None}


def say_cv_set():
    say_ev.set()


def cancel_all():
    """실제 브리지처럼: 읽던 것 끊고(completed false), 대기열은 dropped."""
    if cur['ev']:
        cur['ev'].set()
    while say_q:
        m = say_q.pop(0)
        emit({'type': 'said', 'id': m.get('id'), 'completed': False, 'dropped': True})


def speaker():
    """say를 한 번에 하나씩 차례로 읽음(실제 브리지와 같은 순서)."""
    while True:
        say_ev.wait()
        say_ev.clear()
        while say_q:
            m = say_q.pop(0)
            ev = threading.Event()
            cur['ev'] = ev
            cancelled = ev.wait(sc.get('say_s', 0.2))
            cur['ev'] = None
            emit({'type': 'said', 'id': m.get('id'), 'completed': not cancelled})


threading.Thread(target=speaker, daemon=True).start()


def stdin_loop():
    for line in sys.stdin:
        try:
            m = json.loads(line)
        except ValueError:
            emit({'type': 'error', 'text': 'bad json'})
            continue
        got.append(m)
        if m.get('type') == 'quit':
            break
        if m.get('type') == 'say':
            say_q.append(m)
            say_cv_set()
        if m.get('type') == 'stop_speaking':
            cancel_all()
    if a.record:
        json.dump(got, open(a.record, 'w'), ensure_ascii=False)
    import os
    os._exit(0)


def noise():
    for i in range(sc.get('stderr_lines', 0)):
        sys.stderr.write(f'[mock stderr] {i} ' + 'x' * 200 + '\n')
    sys.stderr.flush()


threading.Thread(target=noise, daemon=True).start()
emit({'type': 'ready', 'stt_device': opt('--stt-device'), 'stt_model': opt('--stt-model'),
      'stt_compute_type': opt('--stt-compute-type'), 'follow_up': opt('--follow-up'),
      'echo_cancel': True, 'wake': opt('--wake'), 'tts': True, 'listen': opt('--listen')})
threading.Thread(target=stdin_loop, daemon=True).start()
t0 = time.time()
uid = 0
for e in sc['events']:
    time.sleep(max(0.0, t0 + e['t'] - time.time()))
    if 'exit' in e:
        sys.stderr.write('[mock] 강제 종료\n')
        sys.stderr.flush()
        import os
        os._exit(e['exit'])
    msg = dict(e['msg'])
    msg.setdefault('t_emit', time.time())
    if msg['type'] == 'utterance':
        uid += 1
        msg.setdefault('id', uid)
        msg.setdefault('needs_confirm', False)
        msg.setdefault('doubts', [])
    if msg['type'] == 'stop':                      # 실제 브리지: 소리 멈춤 → stop → 취소한 said
        if cur['ev']:
            cur['ev'].set()
        emit(msg)
        cancel_all()
        continue
    emit(msg)
    if msg.get('type') == 'error' and msg.get('fatal'):
        time.sleep(0.2)
        sys.exit(1)
# 시나리오가 끝나도 stdin이 닫힐 때까지 살아 있음(실제 브리지처럼)
while True:
    time.sleep(1)
