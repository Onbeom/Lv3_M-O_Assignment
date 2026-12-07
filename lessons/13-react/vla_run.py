#!/usr/bin/env python3
"""학습한 Waffle VLA를 실물에서 단독 실행 — PC(GPU)에서 실행.

입력: D435 RGB + 지시문 + 로봇 상태(/odom 속도, /joint_states 팔·그리퍼)
출력(매 주기): [전진 m/s, 회전 rad/s, joint1~4 rad, 그리퍼 m] — 모델이 직접 내는 저수준 행동
  · 바퀴: /robot_task {"action":"twist"} → Pi pi_exec_cont.py가 Pi 시계로 /cmd_vel 발행
  · 팔·그리퍼: 컨트롤러에 직접 관절 목표(한 주기 최대 이동량 제한)
모델: learning/policy.py(절대 목표) 또는 vla_delta.py(Δ 목표) 체크포인트 — 자동 인식.
그리퍼 '닫기' 명령이 2.5초 유지되면 집기 끝으로 보고 멈춤(picked/missed 출력).
picked면(--execute) Pi verify_grasp로 그리퍼를 카메라 앞에 들어 '진짜 잡았는지' 확인.
기록: ~/robot_requests/<request_id>.json(지시·결과·응답속도·로그), 실패면 gemma4가 원인·할 일을 한국어로 설명.
안전: 주행 중 팔 고정, 제자리 회전 6초 넘으면 lost, 닫은 자세가 교사 범위 밖이면 missed, 바닥 보호.

실행 예:
  ~/IsaacLab/.venv/bin/python vla_run.py ~/pick_runs/real-pick-vla-delta.pt "Pick up the red block." --execute
  (--execute 없으면 예측만 출력 = 그림자 모드)
"""
import argparse
from pathlib import Path

import rclpy

from vla_core import RobotIO, load_policy, run_vla


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('policy', type=Path)
    ap.add_argument('instruction')
    ap.add_argument('--execute', action='store_true', help='실제로 움직임(없으면 예측만 출력)')
    ap.add_argument('--hz', type=float, default=4.0)
    ap.add_argument('--seconds', type=float, default=60.0, help='최대 실행 시간')
    ap.add_argument('--max-joint-speed', type=float, default=0.6, help='rad/s, 한 주기 관절 이동 제한')
    ap.add_argument('--device', default='cuda')
    ap.add_argument('--no-explain', action='store_true', help='실패해도 LLM 설명 안 함')
    ap.add_argument('--grasp', choices=('vla', 'ik'), default='vla',
                    help='ik: VLA는 다가가기만(바퀴, 멈추면 도착) + 그리퍼 벌림 예측 → Pi 교사 IK로 집기·확인(교안 튜터 방식)')
    ap.add_argument('--fallback', action='store_true',
                    help='--grasp ik에서 VLA 다가가기가 lost·timeout이면 교사(색 인식·회전 탐색·추종)가 이어서 다가가 집기')
    ap.add_argument('--place', action='store_true', help='--grasp ik에서 잡은 뒤 IK로 앞에 내려놓기·확인까지')
    ap.add_argument('--approach', choices=('vla', 'rule'), default='vla',
                    help='vla: 다가가기부터 VLA / rule: Pi 교사 approach(색 인식·화면 가운데 추종·odom 접근)로 다가간 뒤 VLA는 팔·그리퍼만(바퀴 무시)')
    args, ros_args = ap.parse_known_args()

    from request_log import RequestLog
    rec = RequestLog(args.instruction, 'vla_run', environment='real', input_source='live_model',
                     meta={'policy': str(args.policy), 'execute': args.execute, 'hz': args.hz, 'seconds': args.seconds})

    def log(s):
        print(s, flush=True)
        rec.event(s)

    log(f'request_id: {rec.id}  (기록: {rec.path})')
    log('모델 불러오는 중…')
    st = rec.step_start('load_model')
    policy, kind = load_policy(args.policy, args.device)
    rec.step_end(st, 'ok', model_kind=kind)
    log(f'모델 종류: {kind}')
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    io = RobotIO('vla_run')
    log(f'지시: "{args.instruction}"  ({"실행" if args.execute else "예측만"}, {args.hz} Hz, 최대 {args.seconds:.0f}s)')
    final = 'interrupted'
    try:
        metrics = {}
        color = next((c for c in ('red', 'green', 'blue', 'yellow') if c in args.instruction.lower()), 'red')
        if args.approach == 'rule' and args.execute:
            log(f'규칙 다가가기: Pi pi_pick_ik approach({color}) …')
            st = rec.step_start('approach', color=color)
            from vla_core import prepare_start
            prepare_start(io, log)
            seq0 = io.latest['pick_seq']
            io.send_json(io.pick_task, {'action': 'approach', 'color': color, 'request_id': rec.id})
            d = io.pick_result(seq0, ('approached', 'error', 'aborted', 'busy'), 120)
            a = 'no_response' if d is None else d['state']
            rec.step_end(st, a, pi_ack_s=io.last_ack_s, pi_reply=d)
            log(f'다가가기 결과: {a}' + (f" ({d.get('message')})" if d and d.get('message') else '')
                + (f" 집을 점 link1={d.get('grasp')}" if a == 'approached' else ''))
            if a != 'approached':
                final = f'approach_{a}'
                raise SystemExit
        if args.grasp == 'ik' and args.execute:
            final = vla_approach_then_ik(policy, io, args, rec, log, color)
            raise SystemExit
        st = rec.step_start('vla', instruction=args.instruction)
        r = run_vla(policy, io, args.instruction, execute=args.execute, seconds=args.seconds, hz=args.hz,
                    wheels=(args.approach == 'vla'),
                    max_joint_speed=args.max_joint_speed, log=log, metrics=metrics)
        rec.step_end(st, r, **metrics)
        log(f'결과: {r}')
        log(speed_line(metrics))
        final = r
        if r == 'picked' and args.execute:
            # 그리퍼가 카메라 사각지대에 있으므로, Pi 교사 노드의 카메라 확인으로 '진짜 잡았는지' 검증
            log('카메라로 잡았는지 확인 중…(Pi pi_pick_ik verify_grasp)')
            st = rec.step_start('verify_grasp', color=color)
            seq0 = io.latest['pick_seq']
            io.send_json(io.pick_task, {'action': 'verify_grasp', 'color': color, 'request_id': rec.id})
            d = io.pick_result(seq0, ('grasp_verified', 'grasp_unverified', 'error', 'aborted'), 60)
            v = 'no_response' if d is None else d['state']
            rec.step_end(st, v, pi_ack_s=io.last_ack_s, pi_reply=d)
            log(f'확인: {"Pi 응답 없음(pi_pick_ik 실행 확인)" if d is None else v}  (Pi 첫 응답 {io.last_ack_s}s)')
            final = 'picked(verified)' if v == 'grasp_verified' else f'missed({v})'
    except KeyboardInterrupt:
        log('Ctrl+C로 중단')
    except SystemExit:
        pass
    except Exception as e:
        rec.error(repr(e))
        final = 'error'
        raise
    finally:
        with io.lock:
            mine = [d for d in io.pick_log if d.get('request_id') == rec.id]
        rec.set('pi_status', mine)            # Pi 교사의 단계별 상태(인식 높이·IK 오차·잡기 판정·놓기 확인 등)
        io.close()
        rec.finish(final)
        print('정지', flush=True)
        rclpy.try_shutdown()
        if not final.startswith(('picked(verified)', 'placed(verified)')) and not args.no_explain:
            from explain import explain_record, format_explanation
            print('LLM 설명 만드는 중…(끄려면 --no-explain)', flush=True)
            print(format_explanation(explain_record(rec)), flush=True)
        print(f'기록: {rec.path}', flush=True)


def pi_skill(io, rec, log, name, task, states, timeout):
    st = rec.step_start(name, **{k: v for k, v in task.items() if k != 'action'})
    seq0 = io.latest['pick_seq']
    io.send_json(io.pick_task, {**task, 'request_id': rec.id})
    d = io.pick_result(seq0, states, timeout)
    r = 'no_response' if d is None else d['state']
    rec.step_end(st, r, pi_ack_s=io.last_ack_s, pi_reply=d)
    log(f'{name}: {r}' + (f" ({d.get('message') or d.get('case') or ''})" if d else ' (Pi pi_pick_ik 응답 없음)'))
    return r, d


def vla_approach_then_ik(policy, io, args, rec, log, color):
    """VLA = 다가가기(영상으로 조향·정지) + 그리퍼 벌림 예측, 집기·놓기 = Pi IK 교사."""
    from vla_core import run_vla_approach
    m = {}
    st = rec.step_start('vla_approach', instruction=args.instruction)
    r = run_vla_approach(policy, io, args.instruction, seconds=args.seconds, hz=args.hz, log=log, metrics=m,
                         save_prefix=str(rec.path.with_suffix('')))
    log(f'장면 사진: {rec.path.with_suffix("")}_start.jpg / _end.jpg')
    rec.step_end(st, r, **m)
    log(f'VLA 다가가기: {r} (주행 {m.get("drive_s")} s, 그리퍼 벌림 예측 {m.get("grip_pred")} m)')
    if r != 'arrived':
        if not (args.fallback and r in ('lost', 'timeout')):
            return f'approach_{r}'
        log(f'VLA 다가가기 {r} → 교사 다가가기로 넘김(--fallback, 기록에 남음)')
        rec.set('fallback', f'vla_approach_{r}')
    # Pi pick: 남은 거리는 교사가 다시 재서 접근(멀면 추종, 가까우면 재측정·odom 접근) → IK 집기 → 잡기 확인
    r, d = pi_skill(io, rec, log, 'ik_pick', {'action': 'pick', 'color': color, 'open_width': m.get('grip_pred'),
                                             'verify': True},
                    ('grasp_verified', 'grasp_unverified', 'missed', 'error', 'aborted', 'busy'), 180)
    if r != 'grasp_verified':
        return f'pick_{r}'
    if not args.place:
        return 'picked(verified)'
    r, d = pi_skill(io, rec, log, 'ik_place', {'action': 'place', 'verify': True, 'color': color},
                    ('place_ok', 'place_bad', 'error', 'aborted', 'busy'), 120)
    return 'placed(verified)' if r == 'place_ok' else f'place_{r}'


def speed_line(m):
    def f(k):
        v = m.get(k) or {}
        return f"{v['avg_ms']:.0f}/{v['max_ms']:.0f}ms" if v.get('n') else '-'
    return (f"응답속도: 추론 평균/최대 {f('inference')}, 한 주기 처리 {f('cycle_work')}, 영상 나이 {f('image_age')}, "
            f"바퀴 명령→움직임 {f('base_cmd_to_motion')}, 시작 준비 {m.get('prepare_s', '-')}s, "
            f"첫 행동까지 {m.get('first_action_s', '-')}s")

if __name__ == '__main__':
    main()
