#!/usr/bin/env python3
"""터미널 대화: 텍스트 -> 로컬 gemma4(Ollama, 대화 기억) -> 대답 + (정해지면) 대상 물품 -> Pi에 붙여 넣을 원주 명령.
물품은 아래 목록 중에서만 고른다. 로봇 실행은 사용자가 y로 답할 때만 ssh로 한다.
사용: python3 llm_pick_item_test.py   (끝내기: q 또는 Ctrl+D)
물품이 정해지면 물어본 뒤 ssh로 Pi에서 바로 실행(--dry 먼저, 그다음 실제). Pi 주소는 P3_PI 환경변수.
"""
import json, os, shlex, subprocess, sys, time, urllib.request
PI = os.environ.get('P3_PI', 'pa23@10.2.150.147')
SEARCH = ('source ~/p3_capture_runtime_v13l/capture_env_v2t.bash && cd ~/p3_demo_search && '
          'ROS_LOG_DIR=/dev/shm/ros_log python3 search_spin.py --pick')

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
로봇은 제자리에서 조금씩 돌며 팔 카메라(왼쪽을 봄)로 물품을 찾고, 한 바퀴에 없으면 앞이 비었을 때 0.3 m 전진해 다시 찾는다(벽·물체가 가까우면 멈춤). 찾으면 물품 정면으로 다가가 팔로 집어 들어 올렸다가 내려놓는다. 수거함 넣기는 초안이다(수거함을 먼저 찾아 위치를 기억하고, 집은 뒤 앞 입구로 넣는다). 
반드시 JSON 한 줄만 출력:
{{"reply": "<사용자에게 할 말>", "item": "<key 또는 null>", "orientation": "standing 또는 lying", "category": "can|pet|pack|null"}}
자세가 언급되지 않으면 standing. 물품이 아직 정해지지 않았으면 item은 null."""


def ask(messages):
    body = dict(model='gemma4:e4b', stream=False, format='json', options=dict(temperature=0), messages=messages)
    req = urllib.request.Request('http://127.0.0.1:11434/api/chat', json.dumps(body).encode(),
                                 {'Content-Type': 'application/json'})
    with urllib.request.urlopen(req, timeout=90) as r:
        return json.loads(r.read())['message']['content']


def main():
    messages = [dict(role='system', content=SYSTEM)]
    first = ' '.join(sys.argv[1:]).strip()
    print('대화 시작 (끝내기: q 또는 Ctrl+D). 로봇에는 아무 명령도 보내지 않습니다.')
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
        item = plan.get('item'); ori = plan.get('orientation') or 'standing'
        if item in (None, 'null', ''):
            continue
        if item not in ITEMS or ori not in ('standing', 'lying'):
            print('  (목록 밖 답 -> 명령 만들지 않음)'); continue
        print(f'  [계획] {json.dumps(plan, ensure_ascii=False)}')
        cmd = (f'source ~/p3_capture_runtime_v13l/capture_env_v2t.bash && cd ~/p3_capture_runtime_v13l && '
               f'ROS_LOG_DIR=/dev/shm/ros_log python3 orbit_simple_v2.py --item {item} --orientation {ori} '
               f'--obj-radius {ITEMS[item][1]}')
        try:
            to_bin = (input('  수거함에 넣기까지 할까요?(초안, 수거함 먼저 찾음) [y/N] ').strip().lower() or 'n') in ('y', 'yes', 'ㅛ', '네', '응')
        except (EOFError, KeyboardInterrupt):
            print(); to_bin = False
        run = SEARCH + (' --bin' if to_bin else '')
        what = ('수거함 찾기 → 물품 찾기 → 집기 → 수거함 앞 입구로 넣기 → 후진 → 팔 복귀' if to_bin
                else '물품 찾기 → 정면 접근 → 팔로 집기·들기 → 내려놓기 → 팔 복귀')
        steps = ((what + ' (로봇·팔 움직임, 바퀴는 Ctrl+C로 정지)', run, 'y'),)
        for label, run, default in steps:
            try:
                ans = input(f'  Pi에서 {label} 실행할까요? [{"Y/n" if default == "y" else "y/N"}] ').strip().lower() or default
            except (EOFError, KeyboardInterrupt):
                print(); ans = 'n'
            if ans not in ('y', 'yes', 'ㅛ', '네', '응'):
                print('  실행 안 함. 대화 계속.'); break
            print(f'  [ssh {PI}] {run}')
            rc = subprocess.call(['ssh', '-tt', PI, 'bash -lc ' + shlex.quote(run)])
            print(f'  [Pi 종료 코드 {rc}]')
            if rc != 0:
                print('  실패/중단 -> 다음 단계 실행 안 함. 대화 계속.'); break

if __name__ == '__main__':
    main()
