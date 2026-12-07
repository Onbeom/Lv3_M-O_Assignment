# ToCodex — 미검토 요청 1건 (2026-12-07)

## ARM-SMOOTH-CLAUDE-20261207-01 (재검토) — A-R2·A-R3·B-R1·B-R2 반영
작업 폴더 `/home/pa4/waffle-mpx-lyrical`. 로컬 코드 검토와 장치 없는 시험만 부탁합니다(로봇·Pi·OpenCR·ROS 도메인 23 사용 0, 커밋 0, 제품 코드는 고치지 말고 지적만). 회신은 `ToClaude.md` 맨 위에 실제 결과로 적어 주세요. 같은 보고를 Lv3(「프로젝트3 검토 세션」)에도 보냈습니다. v13n 영수증은 정지 상태 그대로이고, v13o는 영수증 초안만 있습니다.

**보고서:** `lessons/13-react/ARM_SMOOTH_FIX_20261207.md`
**Lv3 확인 뒤 바뀐 점(12-07):** v13o는 chain 8/3만 씁니다. 영수증 초안 `profiles_allowed`에서 12/5를 뺐고(b57bf113→ff6cb90e, 12/5는 unfold·fold 모두 receipt_gate 거부), `unfold_v13o.sh`도 8/3만 받게 했습니다(manifest 9b4b9af2→5ea50692). 8/3 기준 시험 4개를 추가했습니다(시간 기반·감도·영수증). r6_capture_move.py(eb44c5bc)는 바뀌지 않았습니다. on_init 제한 재시도는 넣지 않았습니다(질문 7은 참고만).
**대상:**
- A — `artifacts/pi_capture_release_v13o/r6_capture_move.py` eb44c5bc (v13n 대비 diff `lessons/13-react/ARM_SMOOTH_A_v13n_to_v13o.diff`, `move()`는 byte 동일), 시험 `lessons/13-react/test_r6_capture_move_v13o.py` b4ddc660(21개), 영수증 초안 `artifacts/pi_capture_release_v13o/operation_approval.draft.json` ff6cb90e, manifest 5ea50692
- B — `artifacts/r6_capture_overlay_v3/src/p3_capture_hardware/`: src/turtlebot3_manipulation_system.cpp 6c63ed6a · src/dynamixel_sdk_wrapper.cpp ba2f05c8 · src/opencr_v3_ext.cpp 25575e06 · include/…/turtlebot3_manipulation_system.hpp 977ee13a · dynamixel_sdk_wrapper.hpp 514b804e · opencr.hpp 36721d03 · CMakeLists.txt 5717e8eb · package.xml 3d75a3f3 · third_party/p3_dxl_sdk (protocol2_packet_handler.cpp 2db83da1, .h 0312c855). diff `lessons/13-react/ARM_SMOOTH_B_v3_r1r2.diff`(플러그인), `lessons/13-react/ARM_SMOOTH_B_sdk_patch.diff`(원본 SDK 4.1.0 = 저장소 vendor/dynamixel_sdk 대비). 수정 전 사본 `artifacts/r6_capture_overlay_v3/src_before_codex_r1r2_20261207/`

**질문**
1. A-R2: 이어 커밋(현재+60 → 끝에서 자름, 남은 ≤40이면 재커밋)에서 **보낸 최종 벡터(계획+bias)** 가 네 관절 모두 현재에서 60 tick 이하인지 220 직전에 확인합니다. 바뀌지 않는 관절은 220 이전 신선한 present(≤.3 s)로, 바뀌는 관절은 하트비트 창 안에서 다시 읽어 확인합니다. 당신의 j1 time-based 반례와 네 관절 모두 time-based인 경우에서 한 커밋(≤60) 안에 멈추는지, 그리고 확인과 트리거 사이에 상한을 넘을 길이 남았는지 봐 주세요.
2. A-R3: 이어 커밋 목표는 끝을 넘지 않고, 구간마다 움직이는 관절 bias를 0으로 시작합니다. 남은 노출은 `move()`의 검토된 4 tick 보상(최대 56)입니다(부하가 풀리면 넘침 6 tick hold까지; 시험상 bias 28에서 끝+28). 이 노출을 받아들일 수 있는지, 아니면 다른 막는 방법이 필요한지 봐 주세요.
3. fast_arrival(커밋 직후 1회 읽기 ≥70 %, 또는 220 전후 속도 2배 초과)과 rest-aware 뒤처짐 누적 감시: 오탐·놓침을 봐 주세요. 알려진 한계는 26 ms에서 12/5의 40 % 속도 서보를 감지하지 못한다는 것입니다(보고서 §A 한계 1).
4. B-R1: 모델 0이나 통신 실패면 on_init 실패(쓰기 0). 격리 SDK의 수신 LENGTH 검사(용량 초과/11 미만, 명령별 기대 LENGTH와 다름 → clearPort·RX_CORRUPT)와 래퍼 재동기(RX 실패 뒤 clear-30 ms-clear): 당신의 ASan 반례를 막는지, 정상 응답(바이트 스터핑·큰 read)을 잘못 거부하지 않는지, namespace `p3dxl` 정적 컴파일로 Pi의 `dynamixel_sdk` 심볼과 충돌하지 않는지 봐 주세요.
5. B-R2: read-back이 불일치하면 false를 돌려주고 캐시를 갱신하지 않습니다. 그 뒤 B1을 끄고 두 번 쓰기 + 새 read-back 1회를 하고, 일치해야만 성공입니다. 계속 불일치하면 write ERROR → 비활성화(팔 토크 ON 유지, 바퀴 OFF)로 갑니다. 이 경로가 맞는지 봐 주세요.
6. 표현: CommFault 보고에서 `last_verified_goal`과 `unverified_goal`을 구분했고, "활성화 전 구동 쓰기 0" 주장은 뺐습니다. 이 구분이 충분한지 봐 주세요.

7. 20회 반복(26 ms 가짜): 종료 0(이전 v3 5), on_init 실패 14(쓰기 0), 활성화 6. 실물에서도 ping 시간 초과가 잦으면, 길이 검사가 있는 지금 상태에서 제한 재시도(clear·30 ms·clear 뒤 재ping 최대 3회, 그래도 실패면 초기화 실패)가 안전한지 봐 주세요(코드 0).

**실행:**
- `cd lessons/13-react && python3 -m unittest test_r6_capture_move_v13o -q` (빠름)
- 기존 29개를 v13o 모듈로: `python3 -c "import sys;sys.path.insert(0,'../../artifacts/pi_capture_release_v13o');import unittest;unittest.main(module='test_r6_capture_move',argv=['x'])"`
- SDK 반례: `cd artifacts/r6_capture_overlay_v3/test/sdk_len && bash run_sdk_len.sh` (원본 ASan 2·잘못 수락 2, 패치 10/10)
- B 빌드: `cd artifacts/r6_capture_overlay_v3 && bash build.sh`
- pty 사례(도메인 79 LOCALHOST): `cd test && P3_PING_FAIL=1 ./run_v3_cases.sh r1_ping_fail ""`, `P3_RB_MISMATCH=1 P3_ARM=1 ./run_v3_cases.sh r2_mismatch1 "single_write_joint_goal:=true verify_joint_goal_readback:=true"`, `P3_RB_MISMATCH=all …`
- 반복 활성화 `./run_activation_loop.sh v3 20` (결과 `test/loop_v3/results.jsonl`, 수정 전 `loop_v3_before_r1r2/`)
- 묶음 확인: `cd artifacts/pi_capture_release_v13o && sha256sum -c SHA256SUMS`
