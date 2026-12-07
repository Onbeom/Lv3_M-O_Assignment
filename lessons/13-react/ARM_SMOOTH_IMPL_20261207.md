# ARM-SMOOTH 구현 보고 (2026-12-07, 「VLA261201 1」) — Lv3 조건부 승인 A1·A2·B1·B2·B4 반영

설계: `ARM_SMOOTH_DESIGN_20261207.md`. 실물 실행 0, Pi 복사 0. 기존 v13m·overlay v2·state·추적 hpp/cpp는 바꾸지 않았다.

## A. 펴기 도구 v13n (`artifacts/pi_capture_release_v13n`, v13m 복사본)
- 바뀐 파일: `r6_capture_move.py`(0c6da73d…) 하나 + 래퍼 `unfold_v13n.sh` 새로 추가. diff `lessons/13-react/ARM_SMOOTH_A_v13m_to_v13n.diff`.
- 기본 CLI(8/3, 경유점 방식)는 v13m과 같다. 기존 29시험을 v13n 모듈에 그대로 돌려 통과했다.
- 영수증은 **초안만** 있다(`operation_approval.draft.json`). `operation_approval.json`이 없으면 도구는 실행을 거부한다. Lv3 승인 뒤에 만든다.

### A1 — 설계에서 바꾼 점: "경유점 이어 커밋" 대신 "rolling 목표"
- 실측 근거: stage-1 보고서(`pi_capture_release_v13h_stage1_reports/capture_move_20261204T152255.json`)의 쓰기 간격은 **패킷당 26 ms**였다.
  - 검증 커밋 1번(목표 4 + heartbeat 창 + 220 + sentinel 5 + 222 + 읽기 5) ≈ **0.47 s**.
  - 감시 1번(현재값 4 + 전류 4) ≈ 0.21 s.
- 그래서 설계안(남은 거리 20 tick이면 다음 55 tick 경유점 커밋)은 12/5(187 tick/s)에서 커밋이 끝나기 전에 팔이 경유점에 도착해 **여전히 선다**.
  - 모의에서 26 ms 지연을 넣고 처음 구현(고정 lead 120)을 돌렸을 때, 시간이 명목 20 s → 41 s로 늘었다.
- 구현: 같은 관절·같은 방향 run 안에서, 팔이 20 tick 이상 나아갈 때마다 **목표 = 현재 + lead**로 다시 커밋한다.
  - lead = 프로파일 속도 × 2 × (실측 커밋 + 감시 + 0.05 s) + 정지거리 + 20, 범위 **60~240 tick(≤21°)**.
  - 목표는 run의 끝을 넘지 않는다. 경로 기하(한 관절, 단조, 같은 순서)는 그대로다.
- run 끝에서는 기존 `move()`가 그대로 돈다: 도착 ±12, 정착, 처짐 보상(4 tick, 56 tick 상한, 900 mA).
- 감시(이동 중, 위반하면 그 자리 hold, 토크 유지):
  1. **명령−현재 > lead + 60**(60 ≥ 처짐 보상 상한 56) → hold (뒤로 미끄러짐·안 따라옴).
  2. **중간 멈춤**: 목표가 아직 run 끝 앞인데 1 s 동안 2 tick 미만 진행 → hold.
  3. **뒤처짐 누적**: 최근 1 s 진행이, 프로파일 속도로 갔을 거리(목표 여유가 있던 시간만 셈)의 **60 % 미만** → hold. 일정한 처짐 오프셋은 쌓이지 않으므로 잡지 않는다.
  4. 기존 감시는 그대로: 900 mA, 과속 2×(프로파일에 맞춰 자동으로 바뀜), 정지 관절 ±6, 지나침 6, 222 되읽기, Ctrl+C.
- 주의 (Lv3 판단 필요): 목표가 현재보다 최대 240 tick 앞선다. 기존 경유점 상한은 60 tick이었다.
  - 그 상한이 있던 이유는 "Drive Mode가 시간 기반이면 큰 점프가 빨라짐"이었다. v13i 실제 펴기에서 55 tick 커밋에 과속 hold가 없었으므로 속도 기반으로 보인다.
  - 다만 Drive Mode 레지스터 자체는 읽지 않았다. 시간 기반 모의(`time_based`)에서는 과속 hold로 멈춘다(시험 있음).

### A2
- `--profile 8/3|12/5`(16/6은 거부). 12/5는 unfold 전용이고, 접기는 8/3 경유점 방식 그대로다(받침 접촉).
- `--continuous`는 unfold `--operator-watch`에서만 쓸 수 있다. 영수증에도 `profiles_allowed`, `continuous:true`가 있어야 한다.
- 기록(판단에는 안 씀):
  - 배터리 전압(OpenCR 주소 42, ×100; 탑재 펌웨어 주소는 미검증): 상태 오류면 None으로 계속 가고, 통신 오류면 CommFault로 멈춘다(프로파일 쓰기 전에 읽음).
  - 관절별 최대 |전류|(run 전체·구간별), 구간 시간.
  - 기록 위치: 시작·구간 끝·done·hold 이벤트.

### A 시험 (`lessons/13-react/test_r6_capture_move_v13n.py` 14개 + 기존 29개 v13n 모듈, 모두 통과)
| 경우 | 결과 |
|---|---|
| 명목 (지연 0) | step 8/3 64.4 s → rolling 8/3 29.8 s → rolling 12/5 20.2 s; 경유점 64 → run 5 |
| **패킷 26 ms 지연** | step 8/3 122.6 s, **run 안 멈춤 58회** → rolling 8/3 41.0 s / 12/5 32.9 s, **run 안 멈춤 0회** (lead 최대 232/240) |
| **중간 멈춤**: j3 벽 3300, j2 벽 1200 | `no progress` hold, 목표=현재 |
| **뒤처짐 누적**: j3 40 %, j2 50 % | `lag accumulating` hold |
| 85 % 속도 | 통과 (오탐 없음) |
| 거꾸로 미끄러짐 | hold (lag/no progress) |
| 처짐 25 tick | run 끝 기존 보상으로 도착 |
| j3 부하 −450 mA + 정지마찰 850 mA, 26 ms 지연 | 도착 54.3 s, run 안 멈춤 0. 다만 **run 끝 처짐 보상 4회 15.2 s**가 남는 끊김 |
| 시간 기반 Drive Mode | 과속 hold |
| Ctrl+C 이동 중 | hold, 목표=현재 |
| 배터리 상태오류/0 V/통신오류 | 계속/기록만/CommFault(목표 쓰기 0) |
| 16/6·fold 12/5·fold continuous·영수증 미허용 | 모두 거부; 옛 영수증(8/3)은 step 모드만 허용 |

### 남은 끊김 원인 (이번 범위 밖, 제안만)
- run 끝 처짐 보상은 4 tick씩 진행하고, 한 번에 실제 버스로 약 3.7 s 걸린다(정지 판정 1 s + 응답 1.2 s + 정착).
- j3처럼 무거운 관절은 run 끝마다 몇 번씩 선다.
- 제안: 정지 순간 전류/K로 처짐을 추정해 한 번에 보정한다(상한 56, 900 mA 유지).
  - 새 규칙이므로 실측 12/5 보고 뒤 따로 검토를 요청한다. 이번에는 구현하지 않았다.

## B. ros2_control overlay v3 (`artifacts/r6_capture_overlay_v3`, v2 src SHA 목록 `base_v2/src_SHA256SUMS`)
- diff: `artifacts/r6_capture_overlay_v3/ARM_SMOOTH_B_v2_to_v3.diff` (385줄).
- 대상 opencr.cpp는 그대로 쓴다(Pi SHA 850187eb 고정 빌드). 새 멤버 `OpenCR::write_block`만 `src/opencr_v3_ext.cpp`에 정의했다(비가상 멤버라 클래스 배치는 그대로).
- **B1** (`single_write_joint_goal`, 기본 false; launch 인자):
  - 내용: 200~212 관절 목표 + 216 그리퍼 목표 + 220=1을 **한 패킷 21바이트**로 보낸다.
  - 216 값: 마지막으로 221과 함께 보낸 그리퍼 목표(같은 변환식). 그리퍼 목표를 모르거나 그리퍼 쓰기에 실패하면 두 번 쓰기로 돌아간다.
  - 진단 플래그 `verify_joint_goal_readback`(기본 false): 커밋마다 sentinel → 222 → 비교한다. 불일치가 1번이라도 나오면 B1을 끄고 두 번 쓰기로 바꾼다.
- **B2**: 바퀴 명령은 바뀌었을 때만 바로 보낸다(0으로 바뀌는 것도 포함). 그 밖에는 1 s마다, 활성화 직후, 실패 뒤에 보낸다.
  - 추가: write 주기가 500 ms 넘게 비면(heartbeat 끊김 → 펌웨어가 cmd_vel을 0으로 만들고 220을 무시) 바퀴·팔·그리퍼를 전부 다시 보낸다.
- **B4**: 활성화 때 순서는 다음과 같다.
  1. 진단: sentinel → 306/330 → 읽어서 기록한다.
  2. 새 heartbeat 창에서 프로파일을 쓰고, sentinel → 306/330으로 되읽는다.
  3. 다음이 아니면 1회 재시도하고, 그래도 아니면 **활성화를 거부**한다(바퀴 OFF, 팔은 keep 설정대로 토크 유지): 신선함(sentinel이 바뀜) + 0 아님 + 설정값과 같음.
- B3(heartbeat 200 ms) 보류, B5(update_rate)는 실측 뒤.

### B 시험 (가짜 OpenCR pty, 도메인 79 LOCALHOST, 실제 플러그인 .so, `test/run_v3_cases.sh`)
- 가짜 펌웨어에 넣은 것:
  - 여러 항목 쓰기는 등록 순서로 처리한다(목표 → 220).
  - 216만 써서는 움직이지 않는다(221 필요).
  - 304/328은 연결 창에서만 서보로 간다. 306/330/222는 서보 값을 되돌려 놓는다.
  - 초기 서보 프로파일은 3/8(펴기 도구가 남긴 값). 패킷 지연은 선택(26 ms).
- 결과 (요약은 `test/out_*/summary.json`):
  - b1off: 프로파일 전 acc 3 / vel 8 → 후 8 / 38 검증. 커밋 220회 중 활성화 중 1회 거부(연결 창 밖, v2와 같은 기존 동작). **정지 중 바퀴 쓰기 1회/s**(v2는 매 주기).
  - b1on + 되읽기 검증: 한 패킷 커밋 219/219 수락, 216 필드 = 2048(그리퍼 커밋값과 같음), **되읽기 불일치 0**.
  - b1fast(검증 없음): 220/220.
  - 틱 변환 동치: 플러그인 `radian_to_tick` vs 대상 opencr.cpp `convert_radian_to_tick`, 2,004,002개 값에서 **불일치 0**(`test/tick_equiv_test.sh`, Pi 빌드 스크립트 P3b에서 Pi opencr.cpp로 다시 실행).
  - B4 거부: `P3_DROP_PROFILE`(304/328 무시) → 2회 시도 후 **활성화 거부**, `P3_SILENT_RD`(306/330 무응답, sentinel 유지) → 거부. 두 경우 모두 팔 토크 OFF 쓰기 0, 바퀴 0.
  - B2 바퀴(twist): 0→.04, 회전 ±.15, 다시 0으로 바뀔 때 **바로 전송**하고(0으로 돌아가는 것도 즉시), 같은 값이면 1 s마다 1회만 보냈다.
  - 패킷 26 ms 지연 모델에서 write 주기(가짜 펌웨어 읽기 횟수/s ≈ ros2_control 주기):
    | | 팔 이동 중 | 정지 |
    |---|---|---|
    | B1 off | 약 8 Hz | 18~19 Hz |
    | B1 on | 13~14 Hz | 19~20 Hz |
    - 같은 4 s 이동에서 커밋 수: 55 → 75.
    - 설계에서 예상한 20~30 Hz보다 낮다. read_all 1번과 heartbeat가 남기 때문이다. 실측 전에는 효과 수치를 주장하지 않는다.
  - 관찰(기존 경로, v3 변경 아님): 지연 26 ms 가짜에서 1회, ping 응답이 SDK 시간 초과로 늦게 도착한 직후 on_activate 첫 heartbeat `writeTxRx`에서 SDK가 stack smashing으로 종료했다(`test/out_lat_b1off_crash1`). 재실행은 정상이었다. 실물 v2에서는 본 적 없으나, 늦은 응답 패킷을 SDK가 처리하지 못하는 위험이 있다는 점만 기록해 둔다.

## 실물 순서 (Lv3 승인 + 사용자 "로봇 사용 가능" 뒤, 명령은 사용자가 실행)
1. v13n 12/5 펴기 1회: `~/p3_capture_release_v13n/unfold_v13n.sh 12/5` (영수증 설치 뒤).
   - 결과 보고: 시간, 구간별 최대 전류, 배터리, hold 여부, run 안 멈춤(로그). 그 뒤 16/6 여부를 정한다.
2. v2로 정지 15 s 주기 측정(DRIVER_TIMING_DIAG) + 306/330 진단(v3 B4 로그로 대체 가능).
3. v3 Pi 빌드(B-C1 Codex 회신 반영 뒤): `~/p3_capture_overlay_v3`에 src·test 복사 → `pi/p0p4_overlay_build_v4.sh`.
   - launch 전 환경은 `source ~/p3_capture_overlay_v3/pi/capture_env_v3.bash` 하나만 쓴다(v13l capture_env.bash와 같이 source 금지).
   - B-C3 확인 줄(환경 파일 안에도 있음, 다르면 STOP): `ros2 pkg prefix p3_capture_hardware` → `~/p3_capture_overlay_v3/install/p3_capture_hardware`.
   - PYTHONPATH(런타임 폴더) 줄은 불필요: v3 launch는 ROS 패키지와 자기 launch 폴더의 capture_urdf만 import하고, j1 ±3° 시험(test/arm_probe.py)은 rclpy·메시지만 쓴다. v13l 기록기는 v3와 같이 쓰지 않는다.
   - B1 off로 측정한다.
   - 이어서 B1 on + `verify_joint_goal_readback:=true`로 j1 ±3°(목표 ≥20개)를 움직이고, 222 불일치 0과 주기를 확인한다.

## 추가 (Lv3 ARM-SMOOTH 회신 조건 반영, 12-07)
### A-R1 Drive Mode 확인 (필수 수정)
- 첫 run 시작(`--continuous`일 때만): 프로파일 8/3으로 바꾸고 +60 tick 목표를 커밋한다.
  - 220 직후 현재값을 1회 읽는다. 이동량이 60의 70 % 미만이어야 하고, 그 뒤 계속 늘어야 한다(3 s 안).
  - 아니면 hold한다(시간 기반 Drive Mode 의심, 계단식 8/3만 허용). 통과하면 요청 프로파일로 바꾸고 rolling으로 간다.
- lead 상한은 영수증 `lead_max_ticks`(60..240)에 묶는다. 영수증에 `continuous: true`·`drive_mode_probe: true`가 없으면 rolling을 거부한다.
- 모의 결과:
  - 속도 기반: 220 직후 이동 0/60(지연 0), 3/60(26 ms) → 통과.
  - 시간 기반 가짜: 60 tick 안에서 hold.
  - 26 ms 지연 전체 펴기: rolling 8/3 41.7 s, 12/5 35.5 s. run 안 정지는 각 1회(확인 끝 지점, .75 s / 1.59 s).
- `r6_capture_move.py` 12c688e2, 시험 `test_r6_capture_move_v13n.py` 0ff073ef(16) + 기존 29 통과. manifest 00a951a3, 영수증 초안 d26142b1.

### A-C1 hold 뒤 진행량 (26 ms, 모두 j2)
| 원인 | hold 결정 뒤 최대 진행 | 최종 위치 |
|---|---|---|
| Ctrl+C | 66 tick | hold한 현재값 (차 0), run 범위 안 |
| 지연 누적(lag) | 30 tick | 같음 |
| 전류 | 53 tick | 같음 |
- lead 240 상한에서도 실제 진행은 66 tick(≈5.8°) 이하였다.

### A-C2 영수증
- 초안 필드: `profiles_allowed [8/3, 12/5]`, `continuous true`, `drive_mode_probe true`, `lead_max_ticks 240`, operator_watch·free_retry, 900 mA.
- 이 보고를 Lv3가 확인하는 turn을 영수증 설치 승인 turn으로 기록한다. 그 전에는 `operation_approval.json`이 없어 도구가 실행을 거부한다.

### B-C1 Codex
- ToCodex `ARM-SMOOTH-CLAUDE-20261207-01`을 새 SHA로 갱신했다. 질문 5(A-R1 판정), 질문 6(SDK 시간 초과 뒤 늦은 응답 → stack smashing, v3가 위험을 늘리는지)을 추가했다.
- Codex 실행은 사용자가 한다. 회신을 반영하기 전에는 Pi 복사·빌드를 하지 않는다.

### B-C2 활성화 반복 비교 (26 ms 가짜, 같은 가짜·같은 인자, 각 20회)
| | 정상 활성화 | stack smashing 종료 | 활성화 거부 |
|---|---|---|---|
| v2 | 10 | 10 | 0 |
| v3 | 15 | 5 | 0 |
- 종료 15건 모두 같은 자리다: on_init ping 시간 초과(`Model Number 0`) → on_activate 첫 `send_heartbeat`→`write_byte`(SDK writeTxRx)에서 종료. v3가 바꾼 코드(commit_joints·B2·B4)는 그 전에 실행되지 않는다.
- v3가 v2보다 나쁘지 않다(5 ≤ 10). 차이는 우연 범위로 본다(같은 경로).
- 종료할 때 상태(15건 모두): 플러그인이 팔 토크를 쓴 적 0(시작 상태 유지, 가짜에서는 ON), 바퀴 토크 0, 바퀴 0이 아닌 명령 0. 실물에서는 펌웨어가 heartbeat 끊김 뒤 cmd_vel을 0으로 만든다.
- 실물 v2에서는 본 적이 없다. 다만 OpenCR 루프가 느릴 때(부팅 직후 등) 같은 일이 생길 수 있다.
- 제안(코드 0, Codex 질문 6 회신 뒤 결정): on_init에서 모델 번호가 0이면(ping 실패) 계속하지 말고, 포트를 비운 뒤 다시 ping하거나 초기화를 실패로 끝낸다.
- 결과 파일: `artifacts/r6_capture_overlay_v3/test/loop_v2|v3/results.jsonl`, 로그 `activation_loop.log`.

### B-C3 환경
- `pi/capture_env_v3.bash` (0c09348b): v2 대신 v3 install만 source한다. 두 패키지 prefix가 `~/p3_capture_overlay_v3/install/<pkg>`가 아니면 STOP을 출력하고 멈춘다.

### Lv3 확인 (12-07) 반영
- (1) 승인: 이 확인 turn이 v13n 영수증 설치 승인 turn이다. `artifacts/pi_capture_release_v13n/operation_approval.json` 설치(4f72540f, review_turn "Lv3 ARM-SMOOTH 조건 확인 2026-12-07", manifest 00a951a3, 초안 d26142b1 내용 그대로 + 실행 조건 한 줄). receipt_gate 확인: unfold 12/5 continuous 통과, fold 8/3 통과, fold 12/5 거부.
- (2) on_init 제안 순서: Codex 질문 6 회신 → 채택 여부 → 채택 시 v3에 넣고 같은 20회 반복 → Pi 빌드 1회(두 번 하지 않음). 실물에서 모델 번호 0·ping 시간 초과가 나오면 로그에 남긴다.
- (3) B-C3: PYTHONPATH 불필요(위 실물 순서 3단계 줄, env 파일 주석).
- 16/6은 실물 12/5 결과 보고 뒤 따로 요청한다.
