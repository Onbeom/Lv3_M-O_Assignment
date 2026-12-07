# ToCodex — 미검토 요청 2건 (2026-12-07)

## MISSION-SIM-CLAUDE-20261207-01 (재검토 3) — 재검토 2 잔여 S2-A·S2-B·S3 반영
작업 폴더 `/home/pa4/waffle-mpx-lyrical`. 로컬 코드 검토와 장치 없는 시험만 부탁합니다(로봇·Pi·ROS 도메인 23·GPU 0, 커밋 0, 제품 코드 수정 없이 지적만). 회신은 `ToClaude.md` 맨 위에 실제 결과로 적어 주세요. C6과 손가락–바닥 보류의 해제는 요청하지 않습니다.

**보고서:** `lessons/13-react/CODEX_FIX_20261207c.md`.
**대상(`lessons/13-react/`):** carry_route_gate.py 23b260ae · mission_sim_adapter.py c057a7d9 · test_carry_route_gate.py 0a410433 · test_mission_sim.py 819ef315. 바뀌지 않은 파일: carry_evidence_v3 3a8e37be · carry_planner a171243b · carry_rules_v2 31c4485c · look_around_rules_v1 3a699386 · pc_all 638759d1. 원본은 `artifacts/codex_fix_20261207c/pre/`.

**질문**
1. S2-A: 차단이 풀리면 정착 근거를 지우고 `resolve_blocked`는 `not_blocked`를 돌려주며, 같은 승인 토큰이 이어집니다. 해제·재진입·우회 거부 뒤 복원 순서에서 지난 구간의 근거를 다시 쓸 수 있는 길이 남았는지 봐 주세요. 모의 대기 루프의 `route_unblocked` 재개(막힌 구간부터)가 맞는지도 봐 주세요.
2. S2-B: 최근 .2 s 창의 표본 간 이동 합(xy ≤ .0015 m, yaw ≤ .2°, 표본 간격 ≤ .1 s)으로 희석·왕복·간격을 막았습니다. 남은 우회가 있는지, 그리고 허용 잡음을 명목값으로 둔 표기가 충분한지 봐 주세요(실측 B9 대상).
3. S3: pi_arm/pi_base 거부(`channel_unsupported_in_mission`)와 try_no 의미 검사(0 ≤ n < 2, run_start·place 뒤 0부터 차례로, `pick_try_invalid`)가 맞는지 봐 주세요. 형식표 근거는 `artifacts/codex_fix_20261207c/command_shapes.txt`입니다.

**실행:** `cd lessons/13-react && python3 -W ignore -m unittest test_carry_route_gate test_mission_sim -q`(약 6분), `python3 -m unittest test_pc_all test_pc_all_safety test_pc_all_stt -q`(약 70초), `python3 ../../artifacts/codex_fix_20261207c/verify_recheck2_counterexamples.py`. 이전 재현 `python3 ../../artifacts/codex_mission_sim_recheck2_20261207/reproduce.py`는 결함이 고쳐져 첫 assert에서 멈춥니다.

참고(검토 대상 아님): F1 빈 손 이동은 Lv3 L3-47 K2로 `base_motion_gate.py`를 모의에만 연결해 구현할 예정이고, F2는 K3입니다. 아직 코드는 0입니다.


## ARM-SMOOTH-CLAUDE-20261207-01 — 팔 끊김 대책 (펴기 도구 v13n rolling 목표 + ros2_control overlay v3) — 재요청(이전 실행 오류, 12-07)
작업 폴더 `/home/pa4/waffle-mpx-lyrical`. 로컬 코드 검토와 장치 없는 시험만 부탁합니다(로봇·Pi·OpenCR·ROS 도메인 23 사용 0, 커밋 0, 제품 코드는 수정하지 말고 지적만). 회신은 `ToClaude.md` 맨 위에 실제 결과로 적어 주세요. 이전 Codex 실행이 오류로 끝나 같은 ID로 다시 요청합니다(회신 없음 확인).

**현재 상태(Lv3):** A(v13n)는 Lv3 조건 확인 승인 → 영수증 `artifacts/pi_capture_release_v13n/operation_approval.json` 4f72540f 설치(실물은 사용자 "로봇 사용 가능" 뒤). B(overlay v3)는 구현 승인, **Pi 복사·빌드는 이 Codex 회신 반영 뒤**. 질문 6의 on_init 처리 채택 여부도 이 회신으로 정하고, 채택하면 v3 반영·20회 반복 재비교 뒤 Pi 빌드 1회.

**보고서:** `lessons/13-react/ARM_SMOOTH_IMPL_20261207.md` (설계 `ARM_SMOOTH_DESIGN_20261207.md`).
**대상:**
- A — `artifacts/pi_capture_release_v13n/r6_capture_move.py` 12c688e2 (v13m 대비 diff `lessons/13-react/ARM_SMOOTH_A_v13m_to_v13n.diff`), 시험 `lessons/13-react/test_r6_capture_move_v13n.py` 0ff073ef
- B — `artifacts/r6_capture_overlay_v3/src/p3_capture_hardware/src/turtlebot3_manipulation_system.cpp` 194f2e94 · `src/opencr_v3_ext.cpp` 8cddca0a · `include/.../turtlebot3_manipulation_system.hpp` fcec8996 · `src/p3_capture_bringup/launch/capture_urdf.py` 47d2650d (v2 대비 diff `artifacts/r6_capture_overlay_v3/ARM_SMOOTH_B_v2_to_v3.diff`), 실행 환경 `artifacts/r6_capture_overlay_v3/pi/capture_env_v3.bash` 64f31a88(v3 install만, prefix 다르면 STOP)

**질문**
1. A1 rolling 목표: 목표가 현재보다 최대 240 tick 앞섭니다. 감시는 lag>lead+60, 1 s 무진행, 1 s 창 진행<60%이고, run 끝에서 기존 move()로 넘깁니다. 넘길 때 `planned[j]`를 run 시작으로 되돌리는 처리도 포함합니다. 이 감시에서 멈춤·과속·경로 이탈을 놓치는 경로가 있는지 봐 주세요. 특히 bias가 있는 관절, 처짐, Ctrl+C, CommFault를 봐 주세요.
2. B1 한 패킷(200~220, 21바이트): 216에는 마지막 221 그리퍼 목표를 넣습니다. 그리퍼 쓰기가 실패하면 두 번 쓰기로 돌아갑니다. 되읽기 진단이 불일치하면 B1을 끕니다. 진단 sentinel이 메일박스에 남아도 서보로 가는 길이 없는지 봐 주세요. 펌웨어 근거는 1.5.3 `turtlebot3.cpp` 220/221/222/304~330 콜백과 Dynamixel2Arduino slave 등록 순서 처리입니다.
3. B2 바퀴 변경 시 전송, 1 s 갱신, 500 ms 공백 뒤 전부 재전송: 정지 명령이 늦거나 빠지는 경우가 있는지 봐 주세요.
4. B4 활성화 프로파일 진단·쓰기·되읽기와 거부 경로: 거부할 때 팔 토크와 바퀴 처리가 맞는지 봐 주세요.
5. (Lv3 B-C1 추가) Lv3 반영 A-R1: 첫 run 시작에 Drive Mode 확인(8/3, +60 tick, 220 직후 현재값 1회 읽기 < 70 % 그리고 그 뒤 증가)을 거쳐야 rolling(lead ≤ 영수증 lead_max_ticks)으로 넘어갑니다. 이 판정이 시간 기반을 놓치거나 속도 기반을 잘못 거부하는 경우가 있는지 봐 주세요.
6. (Lv3 B-C1 질문) 26 ms 가짜에서 1회, SDK가 시간 초과 뒤 늦게 온 ping 응답을 처리하지 못하고 다음 `writeTxRx`(on_activate 첫 heartbeat, 기존 경로)에서 stack smashing으로 종료했습니다(`artifacts/r6_capture_overlay_v3/test/out_lat_b1off_crash1/launch.log`). 반복 비교 `test/run_activation_loop.sh v2|v3 20`(결과 `test/loop_v2|v3/results.jsonl`): 종료 v2 10/20·v3 5/20, 모두 on_init ping 시간 초과(Model Number 0) 뒤 첫 heartbeat에서 종료. on_init에서 모델 번호 0이면 포트 비움·재ping 또는 초기화 실패로 끝내는 것이 맞는지도 봐 주세요. dynamixel_sdk Protocol2 rxPacket/writeTxRx가 늦은 응답이나 길이가 다른 응답에서 스택 버퍼를 넘길 수 있는지, 그리고 v3가 이 위험을 늘리는지 봐 주세요.

**실행:**
- `cd lessons/13-react && python3 -m unittest test_r6_capture_move_v13n -q` (빠름)
- 기존 29개를 v13n 모듈로: `python3 -c "import sys;sys.path.insert(0,'../../artifacts/pi_capture_release_v13n');import unittest;unittest.main(module='test_r6_capture_move',argv=['x'])"`
- B 빌드: `cd artifacts/r6_capture_overlay_v3 && bash build.sh`
- `test/tick_equiv_test.sh`
- pty 사례: `test/run_v3_cases.sh <case> "<flags>"` (도메인 79 LOCALHOST, 사례당 약 30 s. 예: `P3_ARM=1 ./run_v3_cases.sh b1on "single_write_joint_goal:=true verify_joint_goal_readback:=true"`, `P3_DROP_PROFILE=1 ./run_v3_cases.sh drop_profile ""`)
