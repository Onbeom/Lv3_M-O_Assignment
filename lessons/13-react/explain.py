#!/usr/bin/env python3
"""로그·에러 메시지를 LLM(gemma4, 로컬 Ollama)이 한국어로 설명 — 무슨 일이 있었나 / 원인 / 다음에 할 일.

  python3 explain.py                     # 가장 최근 요청 기록(~/robot_requests) 설명 → 기록 파일에도 저장
  python3 explain.py <request_id>        # 특정 요청
  python3 explain.py --text "There is no status packet!"
  ros2 launch ... 2>&1 | tail -80 | python3 explain.py -     # 아무 로그나 표준입력으로
  python3 explain.py --no-llm ...        # LLM 없이 알려진 문제 표만 대조

이 프로젝트에서 실제로 겪은 문제(아래 KNOWN)를 근거로 먼저 대조하고, 그 결과를 LLM에 같이 줘서
지어낸 원인보다 확인된 원인을 우선하도록 함. 표준 라이브러리만 사용.
"""
import argparse
import json
import re
import sys
from urllib.request import Request, urlopen

MODEL = 'gemma4:e4b'
OLLAMA = 'http://' + 'localhost:11434/api/chat'

# (패턴, 원인, 할 일) — 이 로봇에서 확인된 것만
KNOWN = [
    (r'no_sensor|수신 개수 \{[^}]*\'jpeg\': 0',
     '카메라·관절 토픽이 PC에 안 옴: Pi 주소가 바뀌었거나, 환경 변수(ROS_DOMAIN_ID·ROS_STATIC_PEERS) 미설정, '
     'pi_cam_relay 미실행, 또는 원본 영상이 Wi-Fi를 막음',
     'getent hosts <Pi 이름>.local 로 Pi 주소 확인 → ROS_STATIC_PEERS 갱신, Pi에서 pi_cam_relay 실행 확인, '
     'ros2 topic hz /camera/color/jpeg 로 5 Hz 수신 확인'),
    (r'There is no status packet|Can\'t control joints',
     'OpenCR–다이나믹셀 통신 끊김: 배터리 전압 부족 또는 팔을 뻗은 채 오래 버팀',
     '배터리 충전/교체 → Pi bringup 재시작(컨트롤러가 꺼져 팔 토크가 풀린 상태)'),
    (r'subscriber is inactive|controller.*(inactive|unconfigured)',
     '컨트롤러가 비활성: 하드웨어 오류 뒤 꺼졌거나 시작 시 관절이 한계 밖',
     'bringup 재시작. 반복되면 팔을 접은 자세에서 켜기(enforce_command_limits: false 적용 여부 확인)'),
    (r"Frames didn't arrived|Frames Timeout|Incomplete video frame|정렬 깊이/camera_info 수신 없음",
     'RealSense D435 스트림 멈춤(주로 깊이): Pi USB 대역폭·전원 부족(배터리 약함), USB2 포트 연결, 케이블 접촉. '
     '컬러 중계(/camera/color/jpeg)는 살아 있어도 정렬 깊이가 끊기면 교사 인식이 실패함',
     'Pi launch를 Ctrl+C로 끄고 배터리 확인 → 카메라 USB를 Pi의 파란(USB3) 포트에 다시 꽂고 → launch 재시작. '
     '확인: ros2 topic hz /camera/aligned_depth_to_color/image_raw 가 15~30 Hz'),
    (r'no_response',
     'Pi 기술 노드(pi_pick_ik·pi_arm_exec)가 응답하지 않음',
     'Pi에서 pi_all.launch.py(또는 해당 노드) 실행 여부와 환경 변수 확인'),
    (r'\bbusy\b',
     'Pi 기술 노드가 이전 작업을 아직 수행 중',
     '/pick_task 에 {"action":"stop"} 보낸 뒤 다시 요청'),
    (r'\blost\b',
     'VLA가 제자리 회전만 계속함: 대상이 카메라 화면에 없음(학습 시연에는 회전 3초 이내만 있음)',
     '빨간 블록을 로봇 정면 50~80 cm, 화면 안에 두고 다시 실행'),
    (r'교사 집기 자세와 다름|missed',
     '그리퍼를 닫은 자세가 교사 시연 범위(앞 0.29~0.31 m, 바닥 위 1~11 cm) 밖 또는 그리퍼가 끝까지 닫힘(빈손)',
     '시작 자세(home·그리퍼 열림) 확인, 대상 위치를 시연 조건에 맞추기. 반복되면 시연 추가 수집'),
    (r'grasp_unverified',
     '카메라 확인에서 그리퍼 위치에 대상 색이 보이지 않음(못 잡았거나 가려짐)',
     '~/grasp_check.jpg 확인(Pi). 놓친 경우 다시 집기'),
    (r'place_bad',
     '놓은 뒤 물러나서 다시 찾았을 때 대상이 놓은 자리에 없음(쓰러짐·굴러감)',
     '놓는 높이(height) 확인, 물체가 넘어지지 않는 바닥인지 확인'),
    (r'No module named \'torch\'|No module named torch',
     '시스템 python3로 실행함(torch 없음)',
     '~/IsaacLab/.venv/bin/python 으로 실행(REAL_VLA.md 명령 참고)'),
    (r'최종 결과: timeout|결과: timeout',
     'VLA가 정해진 시간 안에 집기를 끝내지 못함(그리퍼를 닫지 않음): 대상에 다가가지 못했거나 마지막 접근에서 머뭇거림',
     '대상을 정면 50~80 cm에 두고 재시도. 반복되면 그림자 모드로 어느 단계에서 멈추는지 확인'),
    (r'lease|cmd_vel.*(old|stale)|clock|시계',
     '명령 시간 초과: Pi와 PC 시계 차이나 Wi-Fi 지연으로 명령이 늦게 도착',
     'Pi 시계 확인(date), 필요하면 sudo date -s 로 맞추기. 바퀴 명령은 /robot_task(Pi 시계)로 보내는지 확인'),
]

SCHEMA = {'type': 'object', 'properties': {
    'summary': {'type': 'string'},
    'causes': {'type': 'array', 'items': {'type': 'string'}, 'maxItems': 3},
    'next_steps': {'type': 'array', 'items': {'type': 'string'}, 'maxItems': 4}},
    'required': ['summary', 'causes', 'next_steps']}



def match_known(text):
    out = []
    for pat, cause, todo in KNOWN:
        if re.search(pat, text, re.IGNORECASE):
            out.append({'pattern': pat, 'cause': cause, 'todo': todo})
    return out


def record_to_text(d, max_chars=6000):
    """요청 기록 dict → LLM에 줄 요약 텍스트."""
    lines = [f"지시: {d.get('instruction')}", f"종류: {d.get('kind')}  환경: {d.get('environment')}",
             f"최종 결과: {d.get('result')}  걸린 시간: {d.get('duration_s')} s"]
    for s in d.get('steps', []):
        extra = {k: v for k, v in s.items() if k not in ('name', 'start_t', 'end_t', 'result')}
        lines.append(f"단계 {s['name']}: 결과 {s.get('result')}  {json.dumps(extra, ensure_ascii=False)}")
    for e in d.get('errors', []):
        lines.append(f"오류(t={e.get('t')}s): {e.get('message')}")
    ev = d.get('events', [])[-40:]
    if ev:
        lines.append('마지막 로그:')
        lines += [f'  [{t}s] {s}' for t, s in ev]
    text = '\n'.join(lines)
    return text[-max_chars:]


def ask_llm(text, known, timeout=90):
    hint = '\n'.join(f"- 원인: {k['cause']} / 할 일: {k['todo']}" for k in known) or '- (일치하는 알려진 문제 없음)'
    prompt = (
        "너는 TurtleBot3 Waffle Pi + OpenMANIPULATOR-X 로봇(ROS 2, PC=판단, Raspberry Pi=실행)의 운영 도우미다.\n"
        "아래 실행 기록/로그를 읽고, 로봇을 처음 쓰는 사람도 이해하도록 짧은 한국어로 설명해라.\n"
        "이 로봇에서 이미 확인된 문제 목록과 일치하는 것이 있으면 그것을 원인으로 우선 써라. 기록에 근거가 없는 "
        "추측은 '추정'이라고 표시해라. 성공한 경우에는 성공했다고만 짧게 말하고 원인은 비워도 된다.\n"
        f"확인된 문제 중 일치한 것:\n{hint}\n\n기록:\n{text}\n\n"
        "JSON으로 답해라: summary(무슨 일이 있었나, 1~2문장), causes(가능한 원인 최대 3개), "
        "next_steps(사용자가 할 일, 명령이 있으면 그대로, 최대 4개)."
    )
    body = {'model': MODEL, 'stream': False, 'think': False, 'format': SCHEMA,
            'options': {'temperature': 0.1, 'num_predict': 400},
            'messages': [{'role': 'user', 'content': prompt}]}
    req = Request(OLLAMA, data=json.dumps(body).encode(), headers={'Content-Type': 'application/json'})
    with urlopen(req, timeout=timeout) as r:
        return json.loads(json.load(r)['message']['content'])


def explain(text, use_llm=True, timeout=90):
    """텍스트(기록 요약 또는 로그) → {'summary','causes','next_steps','known','source'}."""
    known = match_known(text)
    if use_llm:
        try:
            out = ask_llm(text, known, timeout)
            out['known'], out['source'] = [k['cause'] for k in known], MODEL
            return out
        except Exception as e:   # Ollama 꺼짐 등 → 알려진 문제 표만
            fallback_note = f'LLM 사용 불가({type(e).__name__}: {e}) — 알려진 문제 표만 대조'
    else:
        fallback_note = 'LLM 미사용 — 알려진 문제 표만 대조'
    return {'summary': fallback_note if not known else f'{fallback_note}. 일치 {len(known)}건',
            'causes': [k['cause'] for k in known], 'next_steps': [k['todo'] for k in known],
            'known': [k['cause'] for k in known], 'source': 'known_table'}


def explain_record(rec, use_llm=True, timeout=90):
    """RequestLog 객체 또는 dict를 설명하고, RequestLog면 결과를 기록 파일에도 넣음."""
    d = rec.data if hasattr(rec, 'data') else rec
    out = explain(record_to_text(d), use_llm, timeout)
    if hasattr(rec, 'set'):
        rec.set('explanation', out)
    return out


def format_explanation(out):
    lines = [f"[설명·{out.get('source')}] {out.get('summary', '')}"]
    for c in out.get('causes', []):
        lines.append(f'  원인: {c}')
    for s in out.get('next_steps', []):
        lines.append(f'  할 일: {s}')
    return '\n'.join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('ref', nargs='?', default='latest', help="request_id | 기록 파일 | latest | - (표준입력)")
    ap.add_argument('--text', help='설명할 에러 메시지/로그')
    ap.add_argument('--no-llm', action='store_true')
    args = ap.parse_args()
    use_llm = not args.no_llm
    if args.text or args.ref == '-':
        text = args.text if args.text else sys.stdin.read()
        print(format_explanation(explain(text[-6000:], use_llm)))
        return
    from request_log import load
    path, d = load(args.ref)
    out = explain(record_to_text(d), use_llm)
    d['explanation'] = out
    path.write_text(json.dumps(d, ensure_ascii=False, indent=1), encoding='utf-8')
    print(f"{d['request_id']}  지시: {d.get('instruction')}  결과: {d.get('result')}")
    print(format_explanation(out))


if __name__ == '__main__':
    main()
