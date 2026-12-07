# CODEX_FIX_20261207c — MISSION-SIM-CLAUDE-20261207-01 재검토 2 잔여 S2-A·S2-B·S3 반영

근거: `ToClaude.md` 맨 위 Codex 재검토 2 회신(turn 01a24df0-3063-72f3-aa9c-90f22d443315).
범위: CPU·모의·파일 수정만. 로봇·Pi·ROS·도메인 23·GPU 실행 0, 커밋 0, git 추적 파일 수정 0(아래 파일은 모두 비추적).
C6(운영 연결 보류)와 손가락–바닥 검증 보류는 그대로다. "모의 통과"는 운영 준비가 아니다. S1 확인분은 건드리지 않았다.

## 파일과 SHA256(앞 8자리)
| 파일 | 수정 전 | 수정 후 |
|---|---|---|
| `carry_route_gate.py` | f723bf45 | 23b260ae |
| `mission_sim_adapter.py` | 44ea6d0f | c057a7d9 |
| `test_carry_route_gate.py` | 6d0c987f | 0a410433 |
| `test_mission_sim.py` | 4c149136 | 819ef315 |

- 바뀌지 않은 파일: `carry_evidence_v3.py` 3a8e37be, `carry_planner.py` a171243b, `carry_rules_v2.py` 31c4485c, `look_around_rules_v1.py` 3a699386, `pc_all.py` 638759d1.
- 원본은 `artifacts/codex_fix_20261207c/pre/`, 수정본은 `post/`(각각 SHA256SUMS)에 있다. 되돌리려면 `pre/` 파일을 복사한다.

## S2-A 차단이 풀린 뒤 지난 정착 창을 쓰는 문제
- `tick`이 막힘이 아닌 상태(ok·arrived)를 돌려주면 그 차단 구간은 끝난다. 이때 `blocked`, `blocked_seen`, `block_epoch`, 정착 표본(`_settle`)을 모두 지운다.
- `resolve_blocked`는 현재 차단 구간이 있을 때만 판단한다(`blocked is None`이면 `wait(not_blocked)`). 라이다에 새로 막힘이 잡혀도 새 `blocked` tick이 오기 전이면 `not_blocked`다. 새 tick이 오면 새 구간과 새 창이 시작된다.
- **해제 뒤 전이 정의:** 같은 승인 토큰이 그대로 이어진다. 매 tick 검사(남은 쓸기 칸 seen_clear, cross-track, 방향, 후진, 넓힘 증가, 위치 신선도)는 바뀌지 않는다. 다른 경로로 가려면 호출부가 새 `authorize`를 요청해야 한다.
- 모의 대기 루프: `not_blocked`이고 게이트 상태가 ok·arrived면 `route_unblocked` 표식을 남기고, 막힌 구간부터 같은 경로를 이어 간다. 기존에는 지난 창으로 `reroute`가 나왔다. 시나리오 S7b(벽이 6 s 뒤 치워짐)는 이제 `route_unblocked`가 나오고 `reroute`는 없다.
- 우회가 거부되면 원래 상태와 정착 표본을 함께 되돌린다.

## S2-B 순변위 평균이 최근 이동·왕복을 숨기는 문제
- 정착 판정은 **현재 시점에서 끝나는 최근 STOP_SETTLE_S(.2 s) 창**만 본다. 창 시작 표본은 `t_end − .2` 이전의 마지막 표본이어야 하고, 현재 차단 구간 안이어야 한다.
- 창 안 **모든 표본 간 이동의 합**(경로 길이)을 쓴다. 그래서 왕복도 상쇄되지 않고, 더 오래된 정지가 새 이동을 희석하지도 않는다. 창이 길어지면 판정은 더 엄격해질 뿐이다.
- 허용값:
  - xy: SETTLE_SPEED_MPS .005 × .2 s + SETTLE_NOISE_M .0005 = **.0015 m**
  - yaw: .5°/s × .2 s + .1° = **.2°**
  - 표본 간격 ≤ SETTLE_MAX_GAP_S .1 s(연속성)
  - 마지막 tick은 차단 tick이어야 하고, `current`는 그 tick의 위치(POSE_GAP .5 s 안)여야 한다.
- 허용 잡음과 표본 간격은 명목값이다. 정지 상태 위치 잡음은 실측 B9 대상이다(`MEASUREMENT_PROCEDURES_20261207.md`).
- 표본은 창 + 간격 한도만큼만 보관한다(상한 있음).
- 이름 `pose_settled_proxy`와 "바퀴 정지 근거 아님" 표기는 그대로다. C6에는 실제 측정의 출처·시각/세대·정지 명령 뒤 연속성·잔류 이동 근거가 따로 필요하다.

## S3 pi_* 기록과 try_no 범위
- `pi_arm`·`pi_base`(pc_all FakeIO의 모의 Pi 작업 기록)는 이 모의 미션에서 받지 않는다. 기록 하나만 있어도 `channel_unsupported_in_mission` 사건이다. 같은 이름이라고 임의 payload를 정상 처리하지 않는다.
- 이번 모의 출력 집계로 이 기록이 0건임을 확인했다(`artifacts/codex_fix_20261207c/command_shapes.txt`). 이 파일이 COMMANDS 주석의 근거 경로다. 없는 20261207b 경로는 고쳤다.
- pick 의미 검사(형식 검사와 별개):
  - `try_no`는 정수 0 ≤ n < MAX_PICK_TRIES(2)이고, run_start·place 뒤 0부터 차례로 센다.
  - 미션의 실제 순서(0 → 놓침 → open → 1)는 통과한다. −1·99·2, place 없이 0을 반복, 세 번째 시도는 `pick_try_invalid`다.
- 판정기는 사후 판정이다. "형식이 맞는 stop을 정지 근거로 인정"하는 것이지 실제로 바퀴·팔이 멈췄다는 증거가 아니다(Codex 구분 그대로).

## 시험과 반례
- **gate 44 + 모의 33 = 77 통과**(340 s, exit 0), **PC38 통과**, **순수 120 통과**(gate·carry_rules_v2·look_around·arm_task_ledger). 시나리오 기록과 verdict는 `run/`에 있다. realmap_world 시험 12개도 함께 다시 통과했다.
- `artifacts/codex_fix_20261207c/`: tests.txt(gate + 모의), pc38.txt, pure.txt, run/(시나리오 기록·verdict), verify_recheck2_counterexamples.json.
- Codex 반례 재실행:
  - `verify_recheck2_counterexamples.py`: S2-A 해제 뒤 `wait(not_blocked)`. S2-B 희석·왕복 모두 False. S3 pi_* 두 기록 모두 `channel_unsupported_in_mission`, try_no −1·99 모두 `pick_try_invalid`. `all_blocked_after_fix: true`.
  - Codex `reproduce.py`를 그대로 돌리면 첫 assert에서 멈춘다(`codex_reproduce_after.txt`). 결함이 사라졌기 때문이다.
- 새 시험이 수정 전 코드에서는 실패하는지 확인했다: 게이트 새 시험 8개 중 7개가 실패했다. 잡음 허용 시험 1개는 수정 전후 모두 통과하는 것이 맞다.
- 새 시험
  - gate 8개: S2-A 3(해제 직후 호출, 새 라이다 hit 뒤 새 tick 전 호출, 우회 거부 뒤 해제·재진입), S2-B 5(Codex 희석·왕복, yaw 왕복, 표본 간격, 허용 잡음 안 정착)
  - 판정기 2개: pi_* 거부, try_no 범위·순서
  - S7b 기대 보강 1개

## 남은 것(이번 범위 밖)
F1 빈 손 이동(L3-47 K2 승인, base_motion_gate 구현 예정), F2(K3), 정지 지연·불확실성 실측, 최종 손가락–바닥 궤적 검증, C6 실제 정지 근거.
