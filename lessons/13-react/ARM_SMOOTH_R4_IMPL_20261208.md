# ARM-SMOOTH R4 구현 보고 (v3r4, 2026-12-08, Claude) — PC 로컬·가짜 펌웨어만

근거:
- 계획 `ARM_SMOOTH_R4_RECOVERY_PLAN.md`(316148c8)
- Lv3(「프로젝트3 검토 세션」) 조건부 승인 S1~S5
- 추가 승인: P2 −30/+30 ms, heartbeat 19 읽기 +1, v3r4 복사본 방식

Pi·영수증·launch·실물은 0이다. **시험은 가짜 펌웨어 결과다.** 실제 제동, 탑재 펌웨어 동일성, 서보 정지는 인증하지 않는다.

## 바뀐 것
- **v3는 byte 그대로 두었다**(`src_from_v3_SHA256SUMS` 대조 일치). 복사본은 `artifacts/r6_capture_overlay_v3r4/`이고 PC 빌드만 했다.
- 제품 diff `lessons/13-react/ARM_SMOOTH_R4_v3_to_v3r4.diff`, 가짜 diff `ARM_SMOOTH_R4_fake_v3_to_r4.diff`.

| 단계 | 구현 |
|---|---|
| P0 | `pi/recover_check_v3r4.sh`(읽기만): 옛 PID `/proc` 없음, 포트 사용자 없음(fuser, 없으면 Python `/proc/*/fd`), launch respawn 없음. 실패하면 launch하지 않는다. |
| P1 | wrapper `claim_exclusive`: 같은 장치에 fd를 하나 더 열어 flock(LOCK_EX\|NB) + TIOCEXCL. **S1 한계**: root는 TIOCEXCL을 무시하고, flock은 상대도 걸어야 효과가 있다(원본 SDK·드라이버는 안 건다). 그래서 "새 wrapper끼리의 중복 방지"다. 주 근거는 P0다. P0의 `/proc` 경로는 다른 사용자 fd를 root 없이 못 읽는다. |
| P2 | on_init: clearPort → 100 ms → clearPort → ping → millis 3회(100 ms 간격, 호스트 경과 −30/+30 ms, 단조 증가) → 모델 = ping 모델. 실패하면 on_init ERROR, 재시도 없음. |
| P3 | on_activate 첫 heartbeat 전: 15=0 대기(≤3 s). 100 ms마다 표본을 읽어 매번 15=0·millis 증가, \|v\|≤2가 2회 연속이어야 한다(≤3 s). 150..173에 0을 쓰고 되읽는다. |
| P4 | 토크(199), 현재(224..), 이전 목표(sentinel → 222 → 200..). 토크 1이면 \|목표−현재\|≤60, 아니면 거부. 토크 0이면 기록만 한다(뒤 단계가 목표=현재 뒤 토크 ON). |
| P5 | heartbeat(19 읽고 +1, uint8 넘침 255→0) → 15=1 확인(≤300 ms) → 토크 1이면 팔 목표=현재(220) 되읽기 → 바퀴 0 → IMU 59(기존 5.5 s) |
| S2 | IMU 뒤: 15=0 확인 → 바퀴 정지 확인 → heartbeat +1 → 15=1 → P4 다시 → 팔 hold 다시 → **새 heartbeat 1회** → 기존 단계(read_all·한계·토크·profile) |

- 마지막 "새 heartbeat 1회"는 계획에 없던 추가다. 검사들이 500 ms 넘게 걸려, 기존 단계의 목표 쓰기가 연결 창 밖에서 버려졌다. v3에서도 IMU 대기 뒤 같은 일이 있었다(out_r2_normal: 관절 커밋 1·그리퍼 커밋 1 거부). 추가 뒤 T8 커밋 4/4 수락.
- P3 바퀴 확인은 표본을 한 번 보는 방식에서, 3 s 안 반복 표본으로 바꿨다. 계획에 쓴 "100 ms 간격 2회"로는 T1에서 감속 중(τ .15 s) 거부됐다. 거부는 안전한 쪽이지만 정상 복구가 불가능했다. 허용값(3 s, 2 tick 2회)은 그대로다.
- 바퀴 속도 단위: XL430 0.229 rpm. 2 단위 = 0.458 rpm = 바퀴 반지름 33 mm에서 1.6 mm/s.
- S3 펌웨어 근거(후보 소스 50ecafe1):
  - CMD_VEL 콜백 :815–821은 연결과 무관하게 목표를 바꾼다.
  - 끊긴 동안 :612–620이 20 ms마다 목표를 0으로 만든다. 표 150..173 값은 남는다.
  - 가짜도 같은 동작으로 맞췄다.

## 가짜 펌웨어 r4 (`test/fake_opencr_pty_r4.py`, v3 가짜 32981feb 복사 + 추가)
- 20 ms 루프:
  - millis(10) 갱신
  - 연결: heartbeat 값이 **바뀌어야** 연결, 500 ms 넘으면 끊김 → 15
  - 모터 단계: 끊기면 바퀴 목표 0, 표는 유지
  - 바퀴 속도 1차 지연 → 128/132
- IMU 59 쓰기는 루프를 막는다. 그동안 millis가 멈추고, 바퀴는 목표를 유지한다.
- 시험 옵션:
  - `P3_HB_KEEPALIVE`: 옛 프로세스가 새 plugin 첫 패킷 직전까지 100 ms마다 heartbeat를 보낸다.
  - `P3_WHEEL_INIT_CM`
  - `P3_HB_LAST`: 옛 마지막 heartbeat 값
  - `P3_STALE_READ_N`: k번째 읽기 직전에 같은 길이의 옛 응답(millis −3000) 주입
  - `P3_BLOCK_AT_START_MS`
  - `P3_GOAL_OFFSET`

## 결과 (`test/r4_results.json`, P3_LAT_MS=10)
| # | 경우 | 결과 |
|---|---|---|
| T1 | 바퀴 .08 m/s 중 옛 프로세스 중단(마지막 heartbeat .07 s 전) → 새 launch | **통과.** 첫 heartbeat가 펌웨어 끊김 뒤에 나갔다. IMU 시작 때 바퀴 목표 0. 재시작 뒤 바퀴 움직임 .48 s ≤ 한도 .57 s(옛 heartbeat 나이 + .5 + .04). 활성화 성공. |
| T2 | 같은 조건, **기존 v3 순서** | **위험 재현(S4 충족).** IMU가 바퀴 목표 .08로 시작해 재시작 뒤 **5.06 s** 동안 바퀴 목표가 남았다. 가짜가 위험을 재현하므로 T1 통과가 근거가 된다. |
| T3a/b | 첫·셋째 millis 읽기 직전 옛 응답 주입 | P2가 거부(fw 차이 4692 ms / 음수). heartbeat 0, 쓰기 0. |
| T3c | 모델 읽기 직전 옛 응답(같은 내용) | **그 순간에는 옛 응답이 모델로 받아들여졌다**(구분 불가, 계획의 한계 그대로). 다음 거래가 어긋나 "Incorrect status packet" → 잠금 → on_init 실패. heartbeat 0, 쓰기 0. |
| T4 | 시작 때 루프 3 s 블로킹 | ping 시간 초과 → on_init 실패. heartbeat 0, 쓰기 0. |
| T5 | 팔 이전 목표 = 현재 + 80 tick(토크 1) | P4 거부. 220·199·heartbeat 0. |
| T6 | 실행 중 두 번째 프로세스가 포트 열기 | open EBUSY(uid 1000). 첫 프로세스는 정상 활성화. root는 시험하지 않았다(S1 한계). |
| T7 | P0: 옛 PID 살아 있음 / 포트 사용 중(fuser, /proc) / respawn / 깨끗함(fuser, /proc) | 거부 4, 통과 2. 기대와 같다. **시험 중 /proc 경로 결함을 발견해 고쳤다**(bash 루프가 느려 사용자를 놓침 → Python). |
| T8 | 정상 냉시작 | 통과. 커밋 4/4 수락. |
| T9 | IMU 5 s 뒤 연결 끊김 → 재동기화 | 끊김 → 정지 확인 → heartbeat → 팔 검사 → hold 순서를 지켰다. 활성화 성공. |
| T10a | 옛 마지막 heartbeat 255 | 새 첫 값 0(넘침)으로 연결. |
| T10b | 기존 v3, 옛 마지막 = 0 | v3 첫 heartbeat 0은 연결되지 않았다. 다음 값 1에서 연결됐다(충돌 재현). |
| T10c | v3r4, 옛 마지막 = 0 | 첫 값 1로 연결. |

- wrapper 하네스(Codex wrapper_fake_test.cpp, ASan/UBSan, v3r4 wrapper로 다시 빌드): **16/16**, sanitizer 진단 0. "새 세션이 같은 길이 옛 응답을 받아들임" 위험 재현도 그대로 통과했다(=한계 유지).
- **기존 v3 PTY 경우 회귀 14건**(v3r4 + 가짜 r4, `test/run_v3_regress_all.sh`, 결과 `test/out_rg_*`):
  - 정상: b1off·b1on+되읽기·IMU 1.5/5 s·바퀴 twist. 활성화됐고 커밋 222건 중 거부 0이다(v3는 활성화 중 1건 거부). twist 단계 6개 전송.
  - 거부: IMU 7 s(잠금·활성화 거부), profile 무시/무응답(B4 거부), ping 실패/늦음(on_init 실패·쓰기 0). v3와 같고, 팔 토크 OFF 쓰기 0이다.
  - 응답 누락: 읽기·쓰기 status 누락은 활성화 뒤 잠금이 걸리고, 이후 바퀴 목표 0이다.
  - 되읽기 불일치 1회: 활성화됐다. 주입이 P4 이전 목표 읽기에 걸렸고(7 tick ≤ 60), v3의 커밋 재시도 경로는 이번에 지나지 않았다.
  - **동작 변경 — 되읽기 항상 불일치:** v3는 활성화 뒤 "Can't control joints"로 멈췄다. v3r4는 P5 팔 hold 확인에서 **활성화 전에 거부**하고 토크는 그대로다(더 이른 거부).
- **26 ms 지연 반복(냉시작):** v3r4 **6회 중 5회 활성화**, 1회는 읽기 시간 초과 → 잠금 → 거부(`test/lat26_results.txt`). 같은 26 ms 가짜에서 기존 v3 기록은 20회 중 6회였다(14회 ping 무응답, `r6_capture_overlay_v3/test/loop_v3`). 가짜 환경의 성질이다. 실물 실패율은 모른다.

## 알려진 한계
- 26 ms 지연 가짜에서는 SDK 시간 초과(34 ms)에 걸리는 읽기가 가끔 생긴다. 그때마다 잠금·활성화 거부(안전한 쪽)였다. v3도 ping에서 같은 종류의 실패가 있었다.
  - R4는 읽기가 약 60회 늘어 이 확률이 커질 수 있다(26 ms 반복 결과는 위). 실물 활성화 실패율은 모른다.
- 같은 길이·같은 내용의 옛 응답은 그 거래에서 구분할 수 없다. 뒤 거래 어긋남으로 잠기는 것에 기댄다(T3c).
- 활성화 시간: 끊김 대기(최대 .5 s + 정지) + 검사 2회로 v3보다 약 1~2 s 늘었다.
- 실물·탑재 펌웨어 확인 0. 다음은 Lv3 확인 → Codex 같은 ID 재검토 → Pi 빌드 1회(별도 승인)다.

## 묻는 것 (Lv3)
1. 계획 밖 변경 2건 수용 여부: 기존 단계 앞 새 heartbeat 1회, P3 바퀴 정지 반복 표본(허용값은 그대로)
2. 되읽기가 항상 틀릴 때 더 일찍 거부하도록 바뀐 동작 수용 여부
3. T1~T10·회귀 결과로 "Lv3 확인"이 됐는지. 됐다면 다음은 ToCodex에 ARM-SMOOTH 같은 ID로 재검토를 요청하고, 사용자가 Codex를 실행한다.
