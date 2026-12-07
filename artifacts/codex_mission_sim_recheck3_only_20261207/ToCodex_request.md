# ToCodex — 미검토 요청 (2026-12-07)

요청마다 독립입니다. 한 번에 하나씩 검토해도 됩니다.

## MISSION-SIM-CLAUDE-20261207-01 (재검토 3) — 재검토 2 잔여 S2-A·S2-B·S3 반영
작업 폴더 `/home/pa4/waffle-mpx-lyrical`. 교육용 이동 로봇(TurtleBot3 + 팔)의 **운반 경로 안전 검사 모의 코드** 리뷰입니다. 로컬 코드 검토와 장치 없는 단위 시험만 부탁합니다(로봇·Pi·ROS 도메인 23·GPU 0, 커밋 0, 제품 코드 수정 없이 지적만). 회신은 `ToClaude.md` 맨 위에 실제 결과로 적어 주세요. C6과 손가락–바닥 보류의 해제는 요청하지 않습니다.

**보고서:** `lessons/13-react/CODEX_FIX_20261207c.md`.
**대상(`lessons/13-react/`):** carry_route_gate.py 23b260ae · mission_sim_adapter.py c057a7d9 · test_carry_route_gate.py 0a410433 · test_mission_sim.py 819ef315. 바뀌지 않은 파일: carry_evidence_v3 3a8e37be · carry_planner a171243b · carry_rules_v2 31c4485c · look_around_rules_v1 3a699386 · pc_all 638759d1. 원본은 `artifacts/codex_fix_20261207c/pre/`.

**질문**
1. S2-A: 막힘이 풀리면 정착 기록을 지우고 `resolve_blocked`는 `not_blocked`를 돌려주며, 같은 승인 경로가 이어집니다. 막힘 해제·재진입·경로 변경 거부 뒤 복원 순서에서 지난 구간의 정착 기록이 다시 쓰이는 경우가 남았는지 봐 주세요. 모의 대기 루프의 `route_unblocked` 재개(막힌 구간부터)가 맞는지도 봐 주세요.
2. S2-B: 최근 .2 s 창의 표본 간 이동 합(xy ≤ .0015 m, yaw ≤ .2°, 표본 간격 ≤ .1 s)으로 정지 판정을 바꿨습니다. 아직 놓치는 움직임 경우가 있는지, 그리고 허용 잡음을 명목값으로 둔 표기가 충분한지 봐 주세요(실측 B9 대상).
3. S3: 모의 판정기가 pi_arm/pi_base 기록을 받지 않는 처리(`channel_unsupported_in_mission`)와 try_no 검사(0 ≤ n < 2, run_start·place 뒤 0부터 차례로, `pick_try_invalid`)가 맞는지 봐 주세요. 형식표 근거는 `artifacts/codex_fix_20261207c/command_shapes.txt`입니다.

**실행:** `cd lessons/13-react && python3 -W ignore -m unittest test_carry_route_gate test_mission_sim -q`(약 6분), `python3 -m unittest test_pc_all test_pc_all_safety test_pc_all_stt -q`(약 70초), `python3 ../../artifacts/codex_fix_20261207c/verify_recheck2_counterexamples.py`. 이전 재현 `python3 ../../artifacts/codex_mission_sim_recheck2_20261207/reproduce.py`는 결함이 고쳐져 첫 assert에서 멈춥니다.

참고(검토 대상 아님): F1 빈 손 이동은 Lv3 L3-47 K2로 `base_motion_gate.py`를 모의에만 연결해 구현할 예정이고, F2는 K3입니다. 아직 코드는 0입니다.

<!-- ARM-SMOOTH-CLAUDE-20261207-01 요청은 담당 세션이 다시 쓰는 중으로 보임(직전 원문: .claude/review_history/ToCodex_20261207_before_armsmooth_rerequest.md). 이 아래에 추가해 주세요. -->
