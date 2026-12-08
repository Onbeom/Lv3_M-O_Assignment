#!/usr/bin/env python3
"""Lv3 DEMO-FRONT-SMOOTH-01 S2: v13m 실물 펴기 보고서(capture_move_*.json)의 breakaway 기록으로 관절별 Drive Mode(속도 기반) 근거 표를 만든다.
읽기만 함(장치 접근 0). 판정: 관절마다 표본 ≥10, 실행 ≥5회, 모두 profile vel 8/acc 3에서
  최대 속도 ≤ 2×(8×0.229 rpm = 125 tick/s) 그리고 breakaway 순간 이동 ≤ 60 tick(시간 기반 8 ms였다면 55 tick 경유점을 사실상 즉시 이동).
출력: ~/p3_demo_search/drive_mode_evidence.json (smooth_arm_move.py가 커밋 전에 확인)."""
import glob, json, hashlib, time
from collections import defaultdict
from pathlib import Path
EXPECT = 8 * 0.229 * 4096 / 60
rows = defaultdict(list); files = []
for f in sorted(glob.glob(str(Path.home() / 'p3_capture_release_v13*/reports/capture_move_*.json'))):
    try:
        d = json.loads(Path(f).read_text())
    except Exception:
        continue
    prof = (d.get('summary') or {}).get('profile')
    n0 = sum(len(v) for v in rows.values())
    for e in d.get('events', []):
        if e.get('kind') == 'breakaway' and e.get('t_s', 0) > 0:
            rows[e['joint']].append(dict(file=Path(f).name, ticks=e['ticks_moved'], t_s=e['t_s'], profile=prof))
    if sum(len(v) for v in rows.values()) > n0:
        files.append(dict(file=f, sha256=hashlib.sha256(Path(f).read_bytes()).hexdigest()))
joints = {}
for j in (1, 2, 3, 4):
    r = rows.get(j, []); sp = [abs(x['ticks']) / x['t_s'] for x in r]
    ok = (len(r) >= 10 and len({x['file'] for x in r}) >= 5 and all(x['profile'] == {'vel': 8, 'acc': 3} for x in r)
          and max(sp) <= 2 * EXPECT and max(abs(x['ticks']) for x in r) <= 60)
    joints[str(j)] = dict(n=len(r), runs=len({x['file'] for x in r}), speed_tick_s=dict(min=round(min(sp), 1) if sp else None,
                          median=round(sorted(sp)[len(sp) // 2], 1) if sp else None, max=round(max(sp), 1) if sp else None),
                          max_abs_ticks=max((abs(x['ticks']) for x in r), default=None), velocity_based=bool(ok))
out = dict(kind='drive_mode_evidence', made=time.strftime('%Y-%m-%dT%H:%M:%S'), expected_tick_s_at_vel8=round(EXPECT, 1),
           rule='n>=10, runs>=5, profile 8/3, max speed <= 2x expected, breakaway move <= 60 tick', joints=joints, sources=files)
p = Path.home() / 'p3_demo_search/drive_mode_evidence.json'; p.write_text(json.dumps(out, indent=1))
print(json.dumps(joints)); print(p, hashlib.sha256(p.read_bytes()).hexdigest())
