# ARM-SMOOTH Codex 수정 반영 (A-R2·A-R3·B-R1·B-R2) — 2026-12-07

근거: Codex ARM-SMOOTH-CLAUDE-20261207-01 회신(수정 후 재검토) → Lv3 재판단(STATUS 0-EJ+).
**로컬 PC만**. Pi 복사·빌드·실물 0. v13n 영수증은 정지 상태 그대로(`operation_approval.suspended_codex_20261207.json`), v13o 영수증은 초안만.

## A. v13o 펴기 도구 (`artifacts/pi_capture_release_v13o`)

| 항목 | 값 |
|---|---|
| r6_capture_move.py | eb44c5bc… (v13n 대비 diff `ARM_SMOOTH_A_v13n_to_v13o.diff`, `move()`는 v13n과 byte 동일) |
| manifest.json | 9b4b9af2… (`make_release_v13o.py`, 다른 파일 전부 v13n과 SHA 같음) |
| SHA256SUMS | 87c0e424… (`sha256sum -c` 통과, `verify_release` 통과) |
| 영수증 초안 | operation_approval.draft.json b57bf113… (`continuous_chain: true`, `goal_lead_max_ticks: 60`, drive_mode_probe·lead_max_ticks·continuous 없음) |
| 실행 wrapper | unfold_v13o.sh (계획 SHA 313c2737 그대로, `--operator-watch --continuous --profile 12/5`) |
| 시험 | 새 test_r6_capture_move_v13o 17 통과 + 기존 29 통과(v13o 모듈) |

### A-R2 (a) 이어 커밋
- 다음 목표 = 현재 위치 + 60(상한 먼저) → 구간 끝에서 자름. 남은 거리 ≤40이면 다시 커밋(한 걸음 <10이면 끝일 때만).
- **보내는 최종 벡터(계획+bias) 기준** 네 관절 모두 |목표−현재| ≤60을 두 번 확인: 220 이전 변하지 않는 관절(신선한 present ≤.3 s), 하트비트 창 안 220 직전 바뀌는 관절. 넘으면 220 안 쓰고 hold.
- 커밋 직후 1회 읽기: 커밋 양의 70 % 이상(양 ≥20) 또는 220 전후 읽기 간격에서 프로파일 속도 2배 초과(≥5 tick) → `fast_arrival` hold. **Drive Mode 인증 아님**(event에 `certifies_drive_mode=False`).
- drive_probe·lead_max_ticks 제거. 영수증 게이트는 옛 rolling 필드가 있으면 거부.
- 기존 감시(넘침 6·뒤처짐 cap+60·진행 정지 1 s·도착 ±12·전류 900 mA·Ctrl+C·배터리 기록)와 세 감시 유지.
- 뒤처짐 누적 감시는 "쉬는 동안의 처짐(rest_lag)"을 빼고 계산(처짐 있는 중력 사례 오탐 방지).

### A-R3 끝 넘김
- 이어 커밋·구간 첫 목표는 끝을 넘지 않음(assert + 시험: 이월 bias +56에서도 트리거 시 mailbox ≤ 끝).
- 각 구간 시작 시 움직이는 관절 bias 0으로 초기화(`moving_joint_bias_reset`).
- **남은 노출:** `move()`의 검토된 4 tick 보상(처짐 신호 있을 때만, 최대 56)은 끝 뒤 목표를 만들 수 있음. 부하가 그 직후 풀리면 넘침 6 tick hold까지 넘음 — 시험: 끝 2600, bias 28 → 2628에서 hold. step 모드(v13m)와 같은 노출이며 이번에 새로 생긴 것 아님.

### 효과 수치 (모형, 26 ms/packet, 계획 313c2737) — **12-08 Codex R5 정정: 현재 r6_capture_move 23b28d9e 기준**
옛 표(65.9/24.0 s, 중력 108.2 s, "절반 이하")는 eb44c5bc 기준이었다. R1(네 관절 재읽기·여유)로 수치가 바뀌었다. Claude가 `test_r6_capture_move_v13o.py`를 다시 돌려 같은 값을 확인했다(29개 통과).

| 방식 | 총 시간 | 구간 안 ≥.3 s 쉼 횟수 | 쉼 합계 |
|---|---|---|---|
| step 8/3 (v13m) | 122.6 s | 58 | 84.7 s |
| **chain 8/3** | **75.3 s** | **60** | **32.4 s** |
| chain 12/5 (진단만, 영수증 허용 아님) | 74.4 s | 59 | 39.3 s |

- chain 8/3은 step 대비 총 시간 약 38.6 % 줄고, 쉼 합계 약 61.7 % 줄지만, **쉼 횟수는 58→60으로 오히려 2 늘었다.** 커밋 주기 .891~.941 s(220 하트비트 창 대기+네 관절 읽기)가 병목이다. 12/5는 8/3보다 거의 빠르지 않다.
- 중력 사례 123.4 s(보상 14단계, 쉼 72회·76.1 s). v13n rolling 54 s보다 느리다.
- 모두 모형 결과다. 실제 촬영이나 실물 속도 측정이 아니다.
- **판단: 끊김 개선 효과 "작음"** → Lv3가 말한 (c) 제안 조건에 해당. (c)의 내용이 STATUS에 기록되지 않아 Lv3에 재확인 요청.

### 알려진 한계 (Lv3 판단 필요)
1. 감도: 26 ms에서 이어 커밋 처리량이 ≈72 tick/s로 막혀 **12/5의 40 % 속도로 느린 서보는 감지 안 됨**(끝까지 감). ≤25 % 는 hold. 0 ms에서는 ≤60 % hold.
2. 위 A-R3 보상 넘김(최대 bias).
3. 중력 시간 증가.

## B. overlay v3 (B-R1·B-R2) (`artifacts/r6_capture_overlay_v3`)

diff: `ARM_SMOOTH_B_v3_r1r2.diff`(플러그인), `ARM_SMOOTH_B_sdk_patch.diff`(원본 SDK 대비). 백업 `src_before_codex_r1r2_20261207/`.

### B-R1 on_init
- `ping_checked`(모델 번호·통신 결과·오류) 실패 또는 모델 0 → FATAL "initialisation FAILED, nothing written", ERROR 반환. pty: ping 실패·늦은 ping 모두 쓰기 0.
- **격리 SDK**: `third_party/p3_dxl_sdk`(namespace `p3dxl`, 플러그인에 정적 컴파일, `dynamixel_sdk` 의존 제거) → Pi에 설치된 SDK 버전과 무관.
  - 원본: 저장소 `vendor/dynamixel_sdk` 4.1.0(저장소 commit 5cd13081), 원본 사본 `original/`, `ORIGINAL_SHA256SUMS`(1ca2d9c4…, vendor와 SHA 일치 확인).
  - 패치(protocol2만): 수신 LENGTH가 버퍼 용량 초과/11 미만이면 clearPort·RX_CORRUPT; 명령별 기대 LENGTH와 다르면 clearPort·RX_CORRUPT. 래퍼는 RX 실패 뒤 다음 거래 전에 clear-30 ms-clear 재동기.
- Codex 반례(ASan): 원본 = late_ping_to_write·late_read_to_ping **stack-buffer-overflow**, late_write_to_read·short_write_to_ping **잘못 수락**(쓰레기 값·모델 11545). 패치 = 10/10 통과, ASan 0 (`test/sdk_len/sdk_len.log`).

### B-R2 read-back 불일치
- 불일치면 false·캐시 갱신 안 함 → B1 끄고 두 번 쓰기 커밋 + 새 read-back 1회 → 일치할 때만 성공.
- pty: 불일치 1회 → 재시도 확인·이후 두 번 쓰기; 계속 불일치 → "Can't control joints" → on_deactivate 팔 토크 ON 유지·바퀴 OFF. B1 on/off 정상 사례 불일치 0.

### 활성화 20회 반복 (B-C2, 같은 가짜 OpenCR 26 ms)
| 묶음 | stack smashing 종료 | on_init 실패(쓰기 0) | 활성화 | ping 시간 초과 run |
|---|---|---|---|---|
| v2 (수정 전) | 10 | 0 | 10 | 11 |
| v3 수정 전 | 5 | 0 | 15 | 5 |
| **v3 수정 뒤** | **0** | 14 (실패 run 쓰기 합 0) | 6 | 14 |

- 종료 0, 팔 토크 쓰기·바퀴 0이 아닌 값 0. 실패는 모두 fail-closed.
- **한계:** 가짜 OpenCR(26 ms)에서 ping 응답이 SDK ping 시간 초과보다 늦는 run이 많아(무작위, 5~14/20) 활성화율이 6/20로 떨어짐. 실물 Pi에서 모델 번호 0이 나오는지는 미확인(로그로 남김). 실물에서도 잦으면 **제한 재시도**(clear·30 ms·clear 후 재ping 최대 3회, 그래도 실패면 초기화 실패)를 제안 — 수신 길이 검사가 생겨 늦은 응답이 더는 overflow로 이어지지 않으므로 Codex의 "flush+재ping만은 불충분" 지적과 겹치지 않음. 코드 0, Lv3 판단 요청.
- 결과 `artifacts/r6_capture_overlay_v3/test/loop_v3/results.jsonl`, 로그 `activation_loop_r1r2.log`(수정 전 `loop_v3_before_r1r2/`).

## 표현 정정
- CommFault 보고에 `last_verified_goal`(read-back 확인)과 `unverified_goal`(확인 안 된 커밋)을 분리. "둘 중 어느 쪽으로 움직이는지·정지했는지 확인 안 됨"으로 적음.
- "활성화 전 구동 쓰기 0" 주장은 쓰지 않음. 대신 "on_init 실패 시 쓰기 0"(pty 쓰기 수 0)만 주장.

## 다음 (승인 순서)
Lv3 확인 → Codex 같은 ID 재검토(사용자 실행) → 새 영수증(옛 파일 이름만 바꿈·새 SHA) → Pi 빌드 1회. Pi 복사·실물 0.

## Lv3 확인(12-07) 반영
- 판정: (1) 조건 충족 (2) v13o는 **chain 8/3만**(12/5 영수증에서 제외) (3) on_init 제한 재시도 지금 안 함 — 실물 v2·v3 on_init 실패 횟수/시도 기록, 잦으면(예: 3회 중 1회 이상) 그때 요청 (4) 순서 승인.
- (c) 원안(Lv3 기록): 펴기 도구는 step 8/3 유지, 매끄러움은 B(ros2_control·JTC, overlay v3)로만. 단 펴기는 접힌 자세에서 overlay 활성화가 거부돼 B로 대체 불가 → B는 펴진 뒤 촬영·집기 궤적에만 효과. 결정: chain 8/3 채택(당시 수치 쉼 합계 84.7→24.0 s, 총 122.6→65.9 s. **12-08 현재 23b28d9e 기준 84.7→32.4 s, 122.6→75.3 s, 쉼 횟수 58→60** — 위 표). 더 매끄럽게 하려면 커밋 주기(.8 s: 창 대기+검증 읽기) 단축 = 새 규칙, 실물 8/3 chain 결과 뒤 따로 요청. 한계 ③(중력 108 s, 현재 기준 123.4 s)은 결과 보고 항목.
- 바꾼 것: 영수증 초안 profiles_allowed [8/3]만(b57bf113→**ff6cb90e**), unfold_v13o.sh 8/3만 받음, manifest **5ea50692**, SHA256SUMS 090667f2(verify_release·sha256sum 통과). r6_capture_move eb44c5bc 그대로. 시험 b4ddc660 21개(8/3 시간 기반·감도·실제 초안 영수증: 8/3 통과·12/5 거부) + 기존 29 통과.
- 8/3 감도: 26 ms에서 ≤25 % hold, 40 %·60 % 미감지(12/5와 같음), 0 ms에서는 ≤60 % hold. 시간 기반(전체·j1만)은 한 커밋(≤60) 안에 fast arrival hold.

## Codex 13:18 회신(R1·R2·R3) 반영 — Lv3 0-EM·0-EN (12-07, 로컬 PC만)

### R1 (적용 시점 cap) — v13o r6_capture_move **23b28d9e** (manifest **b7467331**, SHA256SUMS **03a80714**, 영수증 초안 ff6cb90e 그대로·manifest_sha256 null)
- 하트비트 창 안에서 220 직전 **네 관절 모두** 읽음. 여유 = ceil(v_sag×(읽은 뒤 경과+트리거 추정 .06 s))+잡음 2, v_sag **20 tick/s**(실물 정지 관절 최대 4.4 tick/s, `artifacts/vsag_logs_20261207/`). |목표−present|+여유 >60 → 220 안 씀·hold.
- 220 뒤 실제 트리거 시각으로 필요한 여유 재계산 → 가정보다 크고 넘으면 hold("cap at application not shown").
- v_sag 감시(R1-b): 이어 커밋 중 움직이지 않는 관절이 .25 s 동안 v_sag 초과로 움직이면 hold.
- 주장 문구(R1-c): **표본 기준 ≤60−여유, 적용 시점 노출 ≤60(v_sag 감시 아래 추정)**. 증명 아님.
- 체인 한 걸음 = 60 − 관측 여유 최대(최소 6).
- 시험: v13o 29 통과(Codex cap_race 2·늦은 트리거·v_sag hold·느린 drift 허용·step 모드 꺼짐, 8/3 채택 4), 기존 29 통과.

### R3 (정지 보고 문구)
- 검증된 hold(대기 목표 없음+held_at_present 사건)가 있을 때만 "hold"라고 씀. 미확인이면 "정지 확인 안 됨(검증된 hold 없음)".

### R2 (늦은 응답 → 잠금) — overlay v3 (로컬 빌드만, Pi 0)
- 실패 거래(RX_TIMEOUT/CORRUPT/FAIL, TX_FAIL/ERROR) 뒤 **버스 잠금**: 이후 ping·read·write 전부 거부, 자동 재동기 없음. **복구 = 프로세스 재시작뿐**(명령 문서에 적음). 잠금 횟수·거부 횟수 기록.
- commit_joints: read-back 실패나 잠금이면 "commit NOT accepted, no retry".
- **IMU 재보정 예외(0-EN 새 검토 항목)**:
  - (a) 펌웨어 근거(OpenCR 1.5.3 turtlebot3_ros2, turtlebot3.cpp SHA 50ecafe1, turtlebot3_sensor.cpp 8b085464, Dynamixel2Arduino 0.8.1 slave.cpp 88e9cb0d):
    - turtlebot3.cpp:158 `ADDR_IMU_RECALIBRATION = 59`, :803-806 쓰기 콜백이 `sensors.calibrationGyro()` 실행.
    - turtlebot3_sensor.cpp:53-79 `calibrationGyro()`는 완료까지 루프, **5000 ms 상한**.
    - slave.cpp:608-609 쓰기 콜백이 :626 `txStatusPacket` **전에** 실행 → status는 **없는 게 아니라 늦게(보정 뒤) 옴**. 호스트가 먼저 시간 초과 → 실물 매 활성화 "no status packet".
  - (b) 예외는 주소 59·값 1만. 다른 주소·값은 보내지 않고 거부. on_init ping 모델이 없으면 거부.
  - (c) tx-only 쓰기 → **5.5 s 대기**(펌웨어 상한 5 s보다 길게; 원래 3 s에서 늘림) → clearPort → **Model Number(주소 0, 2바이트) 읽기**가 on_init ping 모델과 같아야 통과. 실패(시간 초과·길이 다름·값 다름) → 잠금, 활성화 ERROR.
  - (d) pty 시험: 아래 표.
  - (e) diff `ARM_SMOOTH_B_v3_r2lock.diff`(잠금+예외+가짜 OpenCR), .so·소스 SHA 아래.
  - pty 결과(같은 가짜 OpenCR, 26 ms 아님 0 ms, 가짜에 `P3_IMU_CAL_MS`=보정 블로킹 뒤 status·`P3_WX_DROP_AFTER`=쓰기 status 누락 추가, F6 하트비트 검사를 패킷과 무관하게 매 루프로 수정 — 전에는 패킷이 올 때만 검사해 잠금 뒤 바퀴 0을 못 봄):

| 경우 | 결과 |
|---|---|
| 보정 1.5 s | 5.5 s 뒤 활성화, 정상 |
| 보정 5.0 s(펌웨어 상한) | 활성화, 정상 |
| 보정 7.0 s(상한 초과, status가 clear 뒤 옴) | Model Number 읽기 시간 초과 → **잠금·활성화 ERROR**, 쓰기 2개(19·59)뿐, 팔 토크 그대로 |
| 읽기 응답 누락(바퀴 4 명령 중) | 잠금 → 이후 쓰기 0 → **.4 s 뒤 펌웨어 하트비트 시간 초과로 바퀴 0**, 팔 토크 1 |
| 다른 쓰기(19) status 누락 | 잠금(다음 read 거부) → 이후 쓰기 0 → .5 s 뒤 바퀴 0, 팔 토크 1 |

  - 결과 폴더 `artifacts/r6_capture_overlay_v3/test/out_r2c_*`(cal1500·cal5000·cal7000·rxdrop3·wxdrop3).
  - SHA: libp3_capture_hardware.so 4815c669…, dynamixel_sdk_wrapper.cpp 8f0285fe…, opencr_v3_ext.cpp a132feb4…, turtlebot3_manipulation_system.cpp 926d1bc5…, diff 3a6d7bb8….
  - 실물에서 기록할 것: 활성화마다 잠금 횟수·거부 횟수·IMU 뒤 Model Number 확인 결과. 잠금 복구 = launch 종료 후 재실행(자동 재동기 없음).

## 12-08 Codex 재검토 반영 (R5)
- 위 효과 표를 현재 23b28d9e 수치로 정정했다.
- B diff 완전판 `ARM_SMOOTH_B_v3_r2lock_v2.diff`(c16a2aed): 가짜 F6 바깥 루프 검사를 넣었다. 가짜 소스는 32981feb다. 옛 3a6d7bb8은 기록으로 남긴다.
- **잠금 복구 문구 철회:** "launch 종료 후 재실행"은 복구 절차가 아니다. `ARM_SMOOTH_R4_RECOVERY_PLAN.md`(R4-P) 참조.
