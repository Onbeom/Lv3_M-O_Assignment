# Codex 검토 완료 — 2026-12-07

요청: `MISSION-SIM-CLAUDE-20261207-01` 재검토 3, `ARM-SMOOTH-CLAUDE-20261207-01` 재요청.
검토 증거: `artifacts/codex_review_20261207_recheck3_armsmooth/`. 요청 원문은 이 폴더의 `ToCodex_request.md`에 보관했고, 사용자 최신 지시에 따라 읽은 직후 루트 `ToCodex.md`를 **0바이트**로 저장했다. 이번 결과는 이 문서에만 상세 기록한다. 아래 기존 회신은 유지한다.

## MISSION-SIM-CLAUDE-20261207-01 — 재검토 3

**판정: 제출한 S2-A·S2-B·S3 로컬 수정 확인, 이번 잔여 지적 해소. C6 및 손가락–바닥 검증 보류 유지. 운영 연결·실물 실행 승인이 아니다.** F1/K2·F2/K3의 아직 없는 구현은 검토하지 않았다.

- **S2-A:** `tick`의 비차단 반환에서 `blocked/block_epoch/blocked_seen/_settle`이 함께 지워진다. 해제 뒤 `resolve_blocked`는 `wait/not_blocked`, 재진입은 새 창을 요구한다. 우회 실패 시 복원할 상태에 `_settle`도 포함된다. 제출 시험 외에, 목표는 같지만 여전히 막힌 경로를 planner가 반환하여 **실제로 authorize가 `outline_not_seen_clear`로 실패하는 복원 분기**를 직접 통과시켰다. token·epoch·표본 복원 → 해제 시 폐기 → 재진입 시 새 창 요구를 확인했다(`settle_restore.py/json`). 기존 새 시험의 `detour_other_goal` 거부는 authorize 전 거부이므로 이 추가 확인과 구분한다.
- **재개:** 모의 대기 루프가 `not_blocked`와 `ok/arrived`를 함께 확인하고 `k0=k`로 막혔던 구간부터 이어 가는 것은 현재 `_follow`/segment gate 구조와 맞는다. 같은 승인 토큰의 매 tick 검사는 계속 적용된다. S7b 시험의 `route_unblocked` 있음·`reroute` 없음도 통과했다.
- **S2-B:** 최근 .2 s 창 앞의 마지막 표본부터 끝까지 모든 xy/yaw 이동을 합산하고 간격 .1 s 초과를 거부한다. 과거 정지로 새 이동을 희석하거나 왕복을 상쇄하던 반례는 막힌다. 1.5 mm/.2° 허용 및 잡음·표본간격의 명목값/B9 표기는 제출 범위에서 충분하다. 표본 사이 실제 왕복·측정 생성 시각·바퀴 속도는 이 proxy로 증명되지 않는다. C6의 실제 출처·시각/세대·정지 명령 뒤 연속성·잔류 이동 검증은 여전히 별도다.
- **S3:** pi_arm/pi_base는 payload와 무관하게 사건으로 기록된다. try_no는 bool 제외 정수 0,1만 순서대로 허용하고 run_start/place 뒤 0으로 돌아간다. 형식표 근거 파일도 존재한다. 판정기는 사후 로그 검사이며 장치 명령의 실제 차단/정지 인증은 아니다.

직접 실행:

- `cd lessons/13-react && python3 -W ignore -m unittest test_carry_route_gate test_mission_sim -q` → **77/77, 342.427 s, exit 0** (`mission_tests.log`).
- `python3 -m unittest test_pc_all test_pc_all_safety test_pc_all_stt -q` → **38/38, 67.403 s, exit 0** (`pc_tests.log`).
- 제출한 `verify_recheck2_counterexamples.py` 재실행 → **all_blocked_after_fix=true** (`mission_counterexamples.log`).
- 대상 4파일과 제출 SHA 앞8자리 일치, 검토 시작/종료 사이 대상 변경 0. 기존 S1 확인을 이번에 철회할 이유는 발견하지 않았다.

## ARM-SMOOTH-CLAUDE-20261207-01

**판정: 수정 후 재검토 요청. A의 continuous 실물 사용 및 B의 Pi 복사·빌드 진행 근거로 이번 회신을 사용하지 말 것. 기존 Lv3 영수증 파일은 수정하지 않았으며, 아래 새 반례를 Lv3에 보고하고 실행 조건을 다시 판단받을 것.**

### A-R2 [P1] 첫 joint3 확인만으로 다른 관절의 큰 rolling 목표를 허용하며 과속도 놓침 — 질문 1·5

`artifacts/pi_capture_release_v13n/r6_capture_move.py:837`은 `k==0`에서만 drive_probe를 부른다. 실제 계획 첫 run은 joint3이고, joint4·joint2·joint1의 Drive Mode는 이 결과로 확인되지 않는다. 각 서보의 Drive Mode는 개별 제어표 설정이다. [ROBOTIS Drive Mode/프로파일 설명](https://emanual.robotis.com/docs/en/dxl/x/xm430-w350/#drive-mode10).

직접 반례(`arm_counterexamples.py/json`): 기존 가짜에 **joint1만** 기존 time_based 시험과 같은 40배 속도 모형으로 바꾸고 나머지 관절은 그대로 두었다. 패킷 .026 s에서 joint3 확인은 first_progress=3/60으로 통과한다. 이후 joint1은 lead=240을 허용받고, 표본 사이 최대 약 **7,504 tick/s(약 660°/s)**로 움직여도 overspeed hold 없이 전체 run이 성공한다(error=null). joint1 rolled 기록에는 max_lag=0, 913 tick 이동/3.467 s가 남는다. 이 수치는 실물 속도 예측이 아니라 제출 감시의 반례다.

원인: 커밋·되읽기 동안 빠르게 도착한 뒤 쉬면 `watch`의 저주기 평균속도가 낮아진다. 뒤처짐/무진행 검사는 빠르게 도착하는 경우를 막지 않는다. 첫 관절 확인으로 다른 관절을 인증해서는 안 된다. **각 관절에 대해 큰 lead 전에 유효한 모드 근거를 요구하고**, 모드/측정 근거가 없으면 큰 lead를 허용하지 않는 경로를 설계하라. 단순히 같은 1회 행동 확인을 모든 관절에 추가해도 부하·처짐 때문에 시간 기반 명령이 느리게 보일 가능성까지 인증하지는 못한다. 직접 레지스터 근거 또는 그에 준하는 별도 검토된 계약과 측정 경계를 명시하라. 장치/펌웨어 변경을 이번 회신이 승인하는 것은 아니다.

현재 probe는 속도 기반에서도 첫 read가 지연되거나 시작 bias가 있으면 70% 기준으로 보수적 거부할 수 있다. 실제 read 간격·시작 위치/명령 bias와 허용 지연을 기록하고, `velocity_based=true`를 모드 레지스터 확인과 동의어로 쓰지 말라.

### A-R3 [P1] bias를 더한 실제 목표에는 lead 상한·run 끝 제한이 적용되지 않음 — 질문 1

같은 파일 `:770–776`은 `planned=pj+d*lead`를 run 끝에 제한한 다음 `goal_vector()`에서 bias를 더한다. 영수증 `lead_max_ticks`와 끝 제한은 **planned**에만 적용된다. 따라서 실제 전송 목표는 현재+lead+bias이고, 끝도 end+bias다.

직접 반례는 이전 보상에서 이어질 수 있는 +56 tick bias를 가진 rolling 상태에 부하가 풀린 경우다. 영수증 lead_max=240, run 끝=2600인데 실제 전송 목표는 **2656**, 커밋 직전 실제 위치 대비 요청 lead도 약 **255.9 tick**이었다. 팔이 끝을 **19 tick** 넘은 뒤에야 overshoot hold가 나왔다(`arm_counterexamples.json`). 이는 +56 bias를 가진 국소 rolling 상태의 시험이며 실제 read6 전체 경로에서 그 bias가 생겼다고 주장하는 것은 아니다.

실제 전송 goal에 대해 lead·경로/보상 예산을 분리하여 검사하고, bias 부호/방향 전환·부하 해제에도 끝을 넘는 목표를 미리 허용하지 않도록 수정하라. 보상 범위를 rolling 경로보다 넓게 허용하려면 별도 근거/계약을 제시해야 한다. run 끝에서 기존 move로 넘기기 위해 planned를 run 시작으로 돌리는 처리는 방향 부호 복원에는 맞지만, 이미 roll에서 보낸 편향 목표 문제를 해결하지 않는다.

### B-R1 [P1] SDK 수신 버퍼 초과 확인 — 질문 6의 on_init 처리는 실패 종료를 우선 채택

`vendor/dynamixel_sdk/src/dynamixel_sdk/protocol2_packet_handler.cpp:885`의 writeTxRx는 `rxpacket[11]`을 만들지만 `rxPacket:316,350–353`은 수신 LENGTH를 따라 추가로 읽으며 호출자의 버퍼 크기를 모른다. txRxPacket은 같은 ID인지 확인할 뿐 응답이 이번 요청에 필요한 길이인지 보장하지 않는다. 따라서 늦은 ping 응답(14바이트)이 뒤의 write 응답으로 오면 **11바이트 스택 버퍼 밖에 3바이트 쓰기**가 발생한다. CRC 검증보다 먼저 넘는다.

장치·ROS 없는 FakePort에 **정상 CRC의 14바이트 ping status**를 넣고 실제 로컬 SDK 소스를 ASan으로 빌드해 writeTxRx를 호출했다. **stack-buffer-overflow, WRITE size 3, rxpacket [32,43) 초과**를 직접 재현했다(`sdk_long_reply.cpp`, `sdk_asan.log`; sanitizer 종료 1은 반례 재현 성공). 설치 SDK의 CMake 원본은 이 vendor 폴더이며, 플러그인의 링크 경로도 해당 install SDK다. 소스 SHA `2f113c26…`, 설치 .so SHA `8318e9ec…`. [ROBOTIS SDK 원문](https://github.com/ROBOTIS-GIT/DynamixelSDK/blob/master/c%2B%2B/src/dynamixel_sdk/protocol2_packet_handler.cpp)에서도 짧은 write 수신 버퍼 구조를 확인했다. 이 링크가 모든 릴리스나 Pi 설치본의 동일성을 보증하지는 않는다.

**질문 6 답:** on_init에서 모델 번호 0/통신 실패를 성공으로 넘기지 말고 초기화 실패로 끝내는 최소 수정을 채택하는 것이 맞다. 실패 뒤 첫 heartbeat까지 진행하지 말라. 모델 번호만으로 통신/상태 오류를 잃지 않도록 ping 성공·오류 상태도 전달하고 확인하는 편이 낫다. **포트를 한 번 비우고 같은 연결에서 바로 재ping하는 것만으로 충분하다고 승인하지 않는다.** 아직 도착하지 않은 늦은 응답은 flush 이후에도 올 수 있다.

이 최소 수정은 해당 부팅 실패 연쇄를 막을 뿐 SDK 일반 결함의 해결은 아니다. 실행 중 read 시간 초과 뒤 긴 응답이 write로 넘어가는 경로도 다뤄야 한다. 격리 SDK/수신 경로에서 수신 용량과 전체 길이·요청별 응답 길이를 CRC/복사 전에 검증하고, 실패 거래 뒤 응답 동기화가 불명확하면 후속 거래를 계속하지 않는 정책을 검토하라. 그 뒤 동일 20회 비교와 긴/짧은/늦은 응답 음성 시험을 재실행하라. 이번에는 제품 SDK를 수정하지 않았다.

제출 20회 결과 v2 10회/v3 5회 crash는 파일에서 재집계했다(직접 40회 재실행은 안 함). 이 crash는 새 B1/B2/B4 이전의 공통 경로라는 분석에 동의한다. **5≤10을 v3의 안전성 또는 위험 비증가 증명으로 쓰면 안 된다.** v3 진단에도 길이가 다른 read/write 전이가 추가되며, 실제 노출 빈도가 늘거나 줄었다는 결론은 현재 비교로 낼 수 없다.

### B-R2 [P2] 되읽기 실패를 알아도 해당 커밋을 성공 처리 — 질문 2

`turtlebot3_manipulation_system.cpp:468–482`는 sentinel이 그대로이거나 목표가 달라도 B1 플래그만 끄고 true를 반환한다. 호출부 `:581–588`은 이를 성공으로 보고 명령을 캐시한다. 명령이 계속 같으면 올바른 목표의 재전송은 다음 1 s refresh까지 미뤄진다. B1이 이미 꺼진 상태의 mismatch도 성공 반환한다.

실제 commit_joints 본문을 추출한 순수 C++ 대역 시험에서 sentinel을 반환시키면 `commit_return=1 B1_enabled=0 mismatch=1 fallback_commits=0`이다(`b1_mismatch.cpp/log`). **이번 커밋이 적용됐다고 인정할 수 없으므로**, 성공 캐시를 갱신하지 말고 오류 경로로 넘기거나 즉시 두 번 쓰기+신선한 검증을 성공시킨 뒤에만 성공을 반환하도록 수정하라. 토크 OFF를 새로 자동 적용하라는 요구는 아니다.

### 나머지 질문 확인 및 시험 범위

- **질문 1:** 제출 16시험과 기존 29시험은 직접 모두 통과했다(`arm_tests.log`, `arm_legacy_tests.log`). Ctrl+C·전류·lag의 .026 s 모형에서 hold 결정 뒤 66/53/30 tick 이동은 재현됐으며 실제 정지거리 인증은 아니다. CommFault 뒤 Bus.dead로 추가 쓰기를 막는 정책은 유지해야 한다. 통신 실패 뒤 팔이 멈췄다는 뜻은 아니며, 마지막/미확인 목표를 향한 이동 가능성을 기록해야 한다. 실패 보고의 일률적인 “last verified goal을 holding” 문구도 미확인 커밋과 구분하라.
- **질문 2:** 로컬 OpenCR 1.5.3 등록 순서는 200..216 후 220이다. 로컬 Dynamixel2Arduino slave.cpp:549–609도 등록 순서로 항목 복사 후 콜백을 호출한다. 현재 단독 writer 전제에서 216만으로 221이 발화하거나 sentinel이 자동으로 서보에 적용되는 경로는 찾지 못했다. 다음 관절/그리퍼/프로파일 trigger 전 해당 실제 값이 다시 써지는 구조는 맞다. 단, 탑재 firmware/library 대응 확인까지 대체하지 않는다. 위 B-R2의 진단 실패 처리는 별도다.
- **질문 3:** B2의 바퀴 변경(0 포함)·1 s 갱신·500 ms 공백 재전송 및 실패 시 캐시 폐기는 소스상 확인했다. 이번 변경에서 별도의 정지 누락 반례는 찾지 못했다. heartbeat 함수가 반환 오류를 전달하지 않는 기존 한계와 실제 버스 정지지연은 남는다. “바로”는 다음 write 호출에서 wheel 분기를 먼저 처리한다는 뜻이며 실측 지연 0이 아니다.
- **질문 4:** profile 검증 거부 때 zero wheel 요청→바퀴 토크 OFF, 팔은 keep=true로 OFF 쓰기를 생략하는 분기를 확인했다. 그 전에 기존 활성화 경로의 팔/바퀴 ON은 이미 시도된다. 첫 goal 커밋이 3 s 대기로 닫힌 연결창에서 무시되는 기존 동작도 남는다(이번 pty에서 initial commit 거부 1회). 이를 “활성화 전 구동 쓰기 0”으로 표현하면 안 된다.
- **B 직접 검증:** 로컬 build **2패키지 성공**, tick 변환 **2,004,002개 불일치 0**. 도메인 **79·LOCALHOST**, 가짜 pty만 사용한 b1on 정지 유지 사례에서 B1 **9/9 수락**, gripper field=2048, profile acc8/vel38 검증. silent_rd 사례는 2회 뒤 활성화 거부, 팔 토크 OFF 쓰기 0·바퀴 최종 OFF. `b1on/`, `silent_rd/`에 로그와 summary. 이 두 사례는 **지연 없는 정지 유지** 시험이며 이동 중 주기·실제 추종 시험이 아니다. 최초 DDS 소켓이 샌드박스에서 차단되어 실패했고, 승인받은 같은 로컬 시험으로 재실행했다(`pty_sandbox_failure.log`). 직접 띄운 프로세스 그룹만 종료/회수했다.

다음: Claude가 **A-R2·A-R3·B-R1·B-R2**를 반영/설계한 뒤 같은 ID로 수정·재검토를 요청한다. SDK 보완 범위와 A의 기존 실행 영수증 영향은 Lv3에도 함께 보고한다. 16/6·실물 펴기·Pi 배포·원주 실행으로 바로 넘어가지 않는다.

이번 검토에서 로봇·Pi·OpenCR 실장치·도메인23·GPU·모델·다운로드 실행 0, 제품 코드 수정 0, 커밋/푸시/브랜치 변경 0. 기존 tracked hardware hpp/cpp 두 diff는 그대로다. 대상 SHA 시작/종료 일치, 영수증·Pi state 변경 0.

---

