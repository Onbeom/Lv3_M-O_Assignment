#!/usr/bin/env python3
"""요청(request_id)별 기록 파일 — 지시 하나를 처리한 과정을 JSON 한 파일로 남김.

  ~/robot_requests/<request_id>.json   : 지시, 환경, 단계별 결과·응답속도, 오류, 로그 끝부분, LLM 설명
  ~/robot_requests/index.jsonl         : 끝난 요청 한 줄 요약(최근 것 찾기용)

request_id 형식: YYYYMMDD-HHMMSS-xxxx (xxxx = 무작위 16진수 4자리). Pi로 보내는 /pick_task에도 같이 넣어
Pi 쪽 /pick_status에 되돌아오게 함(어느 요청의 응답인지 구분).

조회:
  python3 request_log.py              # 최근 10건 요약
  python3 request_log.py latest       # 가장 최근 요청 전체
  python3 request_log.py <request_id> # 특정 요청 전체
표준 라이브러리만 사용(시스템 python3로 실행 가능).
"""
import datetime as _dt
import json
import os
import secrets
import sys
import threading
import time
from pathlib import Path

ROOT = Path(os.environ.get('ROBOT_REQUESTS_DIR', str(Path.home() / 'robot_requests')))
MAX_EVENTS = 400


def new_id():
    return _dt.datetime.now().strftime('%Y%m%d-%H%M%S-') + secrets.token_hex(2)


def _now_iso():
    return _dt.datetime.now().astimezone().isoformat(timespec='milliseconds')


def summarize_ms(values):
    """지연 목록(초) → {n, avg_ms, p95_ms, max_ms}."""
    v = sorted(float(x) for x in values)
    if not v:
        return {'n': 0}
    return {'n': len(v), 'avg_ms': round(sum(v) / len(v) * 1000, 1),
            'p95_ms': round(v[min(len(v) - 1, int(0.95 * (len(v) - 1) + 0.5))] * 1000, 1),
            'max_ms': round(v[-1] * 1000, 1)}


class RequestLog:
    """지시 하나의 기록. 매 변경마다 파일을 원자적으로 다시 씀(중간에 죽어도 그때까지 남음)."""

    def __init__(self, instruction, kind, environment='real', input_source='live_model', meta=None,
                 root=ROOT, request_id=None):
        self.root = Path(root)
        self.root.mkdir(parents=True, exist_ok=True)
        self.id = request_id or new_id()
        self.path = self.root / f'{self.id}.json'
        self.t0 = time.monotonic()
        self.lock = threading.Lock()
        self.data = {
            'request_id': self.id,
            'kind': kind,                        # vla_run | agent | ...
            'instruction': instruction,
            'environment': environment,          # real | sim | offline
            'input_source': input_source,        # live_model | recorded_output | test_input
            'created_at': _now_iso(),
            'finished_at': None,
            'duration_s': None,
            'result': None,
            'meta': meta or {},
            'steps': [],
            'errors': [],
            'events': [],
            'explanation': None,
        }
        self.save()

    # ---------- 기록 ----------
    def elapsed(self):
        return round(time.monotonic() - self.t0, 3)

    def event(self, text):
        """로그 한 줄(시각 포함). 너무 길면 앞부분을 버림."""
        with self.lock:
            ev = self.data['events']
            ev.append([self.elapsed(), str(text)])
            if len(ev) > MAX_EVENTS:
                del ev[:len(ev) - MAX_EVENTS]
        self.save()

    def error(self, message, **info):
        with self.lock:
            self.data['errors'].append({'t': self.elapsed(), 'message': str(message), **info})
        self.save()

    def step_start(self, name, **info):
        rec = {'name': name, 'start_t': self.elapsed(), 'end_t': None, 'duration_s': None, 'result': None, **info}
        with self.lock:
            self.data['steps'].append(rec)
        self.save()
        return rec

    def step_end(self, rec, result, **metrics):
        with self.lock:
            rec['end_t'] = self.elapsed()
            rec['duration_s'] = round(rec['end_t'] - rec['start_t'], 3)
            rec['result'] = result
            rec.update(metrics)
        self.save()

    def set(self, key, value):
        with self.lock:
            self.data[key] = value
        self.save()

    def finish(self, result):
        with self.lock:
            self.data['result'] = result
            self.data['finished_at'] = _now_iso()
            self.data['duration_s'] = self.elapsed()
        self.save()
        line = {k: self.data[k] for k in ('request_id', 'kind', 'created_at', 'instruction', 'result', 'duration_s')}
        with open(self.root / 'index.jsonl', 'a', encoding='utf-8') as f:
            f.write(json.dumps(line, ensure_ascii=False) + '\n')

    def save(self):
        with self.lock:
            text = json.dumps(self.data, ensure_ascii=False, indent=1, default=str)
        tmp = self.path.with_suffix('.json.tmp')
        tmp.write_text(text, encoding='utf-8')
        os.replace(tmp, self.path)


# ---------- 조회 ----------
def load(ref='latest', root=ROOT):
    """'latest' | request_id | 파일 경로 → (경로, dict)."""
    root = Path(root)
    p = Path(ref)
    if not p.is_file():
        if ref == 'latest':
            files = sorted(root.glob('*.json'))
            if not files:
                raise FileNotFoundError(f'{root}에 기록이 없습니다')
            p = files[-1]
        else:
            p = root / f'{ref}.json'
    return p, json.loads(p.read_text(encoding='utf-8'))


def main():
    if len(sys.argv) > 1:
        p, d = load(sys.argv[1])
        print(json.dumps(d, ensure_ascii=False, indent=1))
        return
    idx = ROOT / 'index.jsonl'
    if not idx.is_file():
        print(f'{ROOT}에 끝난 요청이 없습니다')
        return
    for line in idx.read_text(encoding='utf-8').splitlines()[-10:]:
        d = json.loads(line)
        print(f"{d['request_id']}  {d['kind']:<8} {str(d['result']):<22} {d['duration_s']:>7}s  {d['instruction']}")


if __name__ == '__main__':
    main()
