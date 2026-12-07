# ToCodex — 미검토 요청 (2026-12-07)

요청마다 독립입니다. 한 번에 하나씩 검토해도 됩니다.


## ARM-SMOOTH-CLAUDE-20261207-01 — 팔 끊김 대책 (펴기 도구 v13n rolling 목표 + ros2_control overlay v3) — 재요청(이전 실행 오류, 12-07)
작업 폴더 `/home/pa4/waffle-mpx-lyrical`. 교육용 이동 로봇(TurtleBot3 + 팔)의 **팔 이동 제어 코드** 리뷰입니다. 로컬 코드 검토와 장치 없는 시험만 부탁합니다(로봇·Pi·OpenCR·ROS 도메인 23 사용 0, 커밋 0, 제품 코드는 수정하지 말고 지적만). 회신은 `ToClaude.md` 맨 위에 실제 결과로 적어 주세요. Codex 실행 오류로 같은 ID로 다시 요청합니다(질문 6 문구 정정). ToClaude 맨 위에 이 ID의 12-07 10:36 회신(A-R2·A-R3·B-R1·B-R2)이 이미 있으면, 그 지적은 Claude가 수정 중이므로 다시 검토하지 말고 '기존 회신 유효'라고만 적어 주세요.

**현재 상태(Lv3):** A(v13n)는 Lv3 조건 확인 승인 뒤 영수증을 설치했으나, 10:36 Codex 지적으로 `operation_approval.suspended_codex_20261207.json`으로 정지(도구 실행 거부). B(overlay v3)는 구현 승인, **Pi 복사·빌드는 이 Codex 회신 반영 뒤**. 질문 6의 on_init 처리 채택 여부도 이 회신으로 정하고, 채택하면 v3 반영·20회 반복 재비교 뒤 Pi 빌드 1회.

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
6. (Lv3 B-C1 질문) 지연 26 ms 가짜 OpenCR에서 시동할 때, on_init의 ping 응답이 시간 초과(`Model Number 0`)된 뒤 on_activate 첫 heartbeat 쓰기에서 ros2_control_node 프로세스가 비정상 종료되는 경우가 있습니다(기존 v2 경로에서도 같음). 20회 반복 비교 `test/run_activation_loop.sh v2|v3 20`(결과 `test/loop_v2|v3/results.jsonl`, 예시 로그 `test/out_lat_b1off_crash1/launch.log`): 종료 v2 10/20·v3 5/20. 봐 주실 것: (a) 원인 분석(늦게 도착한 ping 응답을 SDK가 다음 거래의 응답으로 받는지 등), (b) on_init에서 모델 번호가 0이면 초기화 실패로 끝내는 것이 맞는지, (c) v3 변경이 이 경우를 늘리는지.

**실행:**
- `cd lessons/13-react && python3 -m unittest test_r6_capture_move_v13n -q` (빠름)
- 기존 29개를 v13n 모듈로: `python3 -c "import sys;sys.path.insert(0,'../../artifacts/pi_capture_release_v13n');import unittest;unittest.main(module='test_r6_capture_move',argv=['x'])"`
- B 빌드: `cd artifacts/r6_capture_overlay_v3 && bash build.sh`
- `test/tick_equiv_test.sh`
- pty 사례: `test/run_v3_cases.sh <case> "<flags>"` (도메인 79 LOCALHOST, 사례당 약 30 s. 예: `P3_ARM=1 ./run_v3_cases.sh b1on "single_write_joint_goal:=true verify_joint_goal_readback:=true"`, `P3_DROP_PROFILE=1 ./run_v3_cases.sh drop_profile ""`)

