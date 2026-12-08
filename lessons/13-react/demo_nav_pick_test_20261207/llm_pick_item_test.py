#!/usr/bin/env python3
"""터미널 대화: 텍스트 -> 로컬 gemma4(Ollama, 대화 기억) -> 대답 + 행동(find 물품 찾기·집기 / turn 회전 / move 직진).
물품은 아래 목록 중에서만 고른다. 사용자 12-08 결정: 실행 전 Y/n·수거함 여부를 묻지 않고, 말한 것만 바로 Pi search_spin.py로 실행한다.
"잡아서 수거함에 놔/넣어/버려"처럼 수거함을 말하면 --bin, 아니면 집었다 내려놓기만.
사용: python3 llm_pick_item_test.py   (끝내기: q 또는 Ctrl+D). Pi 주소는 P3_PI 환경변수(기본 pa23@pa23.local).
"""
import json, os, shlex, subprocess, sys, time, urllib.request
PI = os.environ.get('P3_PI', 'pa23@pa23.local')
BASE = ('source ~/p3_capture_runtime_v13l/capture_env_v2t.bash && cd ~/p3_demo_search && '
        'ROS_LOG_DIR=/dev/shm/ros_log python3 search_spin.py')
SEARCH = BASE + ' --pick'


BIN_WORDS = ('수거함', '버려', '버리', '넣어', '넣기', '갖다 놔', '갖다놔', '치워')


def wants_bin(text, plan):
    """수거함까지: 사용자 말에 수거함 관련 말이 있을 때만(사용자 12-08 "시킨 것만"). LLM bin 값은 무시 —
    gemma가 "찾아서 잡아"에도 bin=true를 냄(12-08 16시 실물 3회)."""
    return any(w in text for w in BIN_WORDS)


def run_pi(label, run):
    """Pi에서 바로 실행(묻지 않음, 사용자 12-08). 종료 코드 반환."""
    print(f'  [실행] {label}')
    print(f'  [ssh {PI}] {run}')
    host = PI.split('@')[-1]               # pa23.local 이름 해석이 가끔 끊김(12-08) → 최대 10초 다시 시도(주소가 바뀌어도 이름으로)
    for i in range(10):
        if subprocess.call(['getent', 'hosts', host], stdout=subprocess.DEVNULL) == 0:
            break
        if i == 0:
            print(f'  {host} 이름 해석 실패 → 다시 시도(최대 10 s)')
        time.sleep(1)
    else:
        print(f'  {host}를 못 찾음: Pi 켜짐·같은 Wi-Fi 확인')
        return 255
    rc = subprocess.call(['ssh', '-tt', PI, 'bash -lc ' + shlex.quote(run)])
    print(f'  [Pi 종료 코드 {rc}]')
    return rc

ITEMS = {
    'coke250': ('콜라 250ml 캔', .026),
    'pokeball_soda220_label': ('포켓볼 소다 220ml 페트(라벨 있음)', .026),
    'pokeball_soda220_nolabel': ('포켓볼 소다 220ml 투명 페트(라벨 없음)', .026),
    'chocoemong190_choco': ('초코에몽 190ml 우유팩(초코)', .02),
    'chocoemong190_matcha': ('초코에몽 190ml 우유팩(말차)', .02),
}
SYSTEM = f"""너는 재활용 수거 로봇의 대화형 계획기다. 한국어로 짧게 대답한다.
사용자와 대화하면서, 사용자가 치우거나 찾을 물품을 정하면 그 물품 하나를 고른다. 애매하면 되묻는다.
고를 수 있는 물품 key: {', '.join(ITEMS)}
설명: {'; '.join(f'{k}={v[0]}' for k, v in ITEMS.items())}
로봇이 할 수 있는 일(action):
- find: 물품 찾기·집기. 제자리에서 계속 돌며 팔 카메라로 찾고, 한 바퀴에 없으면 0.3 m 전진해 다시 찾는다. 찾으면 다가가 팔로 집는다.
  bin=true면 수거함을 먼저 찾아 기억한 뒤 물품을 집어 수거함 앞 입구로 넣는다(사용자가 수거함·버려·넣어·치워를 말할 때). bin=false면 들었다가 내려놓는다.
- turn: 제자리 회전. deg에 각도(왼쪽 +, 오른쪽 −). 예: 우회전 90도 → -90, 좌회전 → 90, 뒤로 돌아 → 180.
- move: 직진. m에 거리(앞 +, 뒤 −). 거리를 말하지 않으면 0.3.
- none: 대화만(질문·인사·애매할 때). 로봇이 못 하는 일은 못 한다고 말한다.
반드시 JSON 한 줄만 출력:
{{"reply": "<사용자에게 할 말>", "action": "find|turn|move|none", "item": "<key 또는 null>", "orientation": "standing 또는 lying", "category": "can|pet|pack|null", "deg": <숫자 또는 null>, "m": <숫자 또는 null>, "bin": true 또는 false}}
find일 때만 item을 채운다(자세가 언급되지 않으면 standing). turn/move/none이면 item은 null. 이전 대화의 물품을 다시 고르지 않는다."""


def ask(messages):
    body = dict(model='gemma4:e4b', stream=False, format='json', options=dict(temperature=0), messages=messages)
    req = urllib.request.Request('http://127.0.0.1:11434/api/chat', json.dumps(body).encode(),
                                 {'Content-Type': 'application/json'})
    with urllib.request.urlopen(req, timeout=90) as r:
        return json.loads(r.read())['message']['content']


def main():
    messages = [dict(role='system', content=SYSTEM)]
    first = ' '.join(sys.argv[1:]).strip()
    print('대화 시작 (끝내기: q 또는 Ctrl+D). 말한 동작은 묻지 않고 바로 Pi에서 실행합니다. 멈추려면 Ctrl+C.')
    while True:
        if first:
            text, first = first, ''
            print(f'나> {text}')
        else:
            try:
                text = input('나> ').strip()
            except (EOFError, KeyboardInterrupt):
                print(); break
        if text in ('q', 'quit', 'exit', '끝'):
            break
        if not text:
            continue
        messages.append(dict(role='user', content=text))
        t0 = time.time()
        try:
            raw = ask(messages)
            plan = json.loads(raw)
        except Exception as e:  # LLM 오류면 이번 말만 버리고 대화 계속
            print(f'[LLM 오류: {e}]'); messages.pop(); continue
        messages.append(dict(role='assistant', content=raw))
        print(f'로봇> {plan.get("reply", "")}   [gemma4 {time.time() - t0:.1f}s]')
        act = plan.get('action') or ('find' if plan.get('item') not in (None, 'null', '') else 'none')
        if act == 'turn':
            try:
                deg = float(plan.get('deg'))
            except (TypeError, ValueError):
                print('  (각도 없음 -> 실행 안 함)'); continue
            if not -360 <= deg <= 360 or deg == 0:
                print('  (각도 범위 밖 -> 실행 안 함)'); continue
            run_pi(f'제자리 {"왼쪽" if deg > 0 else "오른쪽"} {abs(deg):.0f}° 회전', f'{BASE} --turn {deg:g}'); continue
        if act == 'move':
            try:
                m = float(plan.get('m') if plan.get('m') is not None else 0.3)
            except (TypeError, ValueError):
                print('  (거리 없음 -> 실행 안 함)'); continue
            if not -1.0 <= m <= 1.5 or m == 0:
                print('  (거리는 -1.0~1.5 m만 -> 실행 안 함)'); continue
            run_pi(f'{"전진" if m > 0 else "후진"} {abs(m):.2f} m', f'{BASE} --move {m:g}'); continue
        item = plan.get('item'); ori = plan.get('orientation') or 'standing'
        if act != 'find' or item in (None, 'null', ''):
            continue
        if item not in ITEMS or ori not in ('standing', 'lying'):
            print('  (목록 밖 답 -> 명령 만들지 않음)'); continue
        to_bin = wants_bin(text, plan)
        print(f'  [계획] {json.dumps(plan, ensure_ascii=False)} → 수거함 {"넣기" if to_bin else "안 함"}')
        run = SEARCH + f' --item {item} --orientation {ori}' + (' --bin' if to_bin else ' --hold')
        what = ('수거함 찾기 → 물품 찾기 → 집기 → 수거함 앞 입구로 넣기 → 후진 → 팔 복귀' if to_bin
                else '물품 찾기 → 정면 접근 → 팔로 집어 들고 멈춤(엔터를 치면 그 자리에 내려놓음, 60 s 지나면 자동) → 팔 복귀. 사진은 Pi photos/ 폴더')
        rc = run_pi(what + ' (로봇·팔 움직임, 바퀴는 Ctrl+C로 정지)', run)
        if rc not in (None, 0):
            print('  실패/중단. 대화 계속.')

if __name__ == '__main__':
    main()
