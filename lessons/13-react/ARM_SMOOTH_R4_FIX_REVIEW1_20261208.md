# ARM-SMOOTH R4 — Codex 재검토 1 (12-08) A~E 반영 (2026-12-08, Claude) — PC 로컬·가짜 펌웨어만

근거: ToClaude 맨 위 "ARM-SMOOTH-CLAUDE-20261207-01 — R4·R5 재검토"(R5 해결, R4 A~E 수정 후 재검토).
- 반영 전 상태는 `artifacts/r6_capture_overlay_v3r4/r4_review1_snapshot/`(Codex가 검토한 SHA)에 보관했다.
- 반영 diff:
  - 제품: `ARM_SMOOTH_R4_review1_fix.diff` 47b495b5 (plugin·hpp·P0)
  - 시험: `ARM_SMOOTH_R4_review1_test.diff` 0045b044 (가짜·요약·판정)
- **v3r4 Pi 빌드·복사·실물: 0.** 사용자 지시로, 사용자가 말할 때만 한다.
- 제품 파일 SHA:
  - turtlebot3_manipulation_system.cpp ffa24864, .hpp 636215ab
  - dynamixel_sdk_wrapper.cpp/.hpp, opencr_v3_ext.cpp, opencr.hpp는 바뀌지 않음(78103bc2/7bf977f3/eb8bfa42/478a5e2d)
  - P0 `pi/recover_check_v3r4.sh` a00f119d
- 시험 파일 SHA: 가짜 39b6220b, summarize 29ce715b, check 42cd72b1, `test/r4_results.json` 14720f92, 소스 목록 `src_SHA256SUMS` a0b1a69f

## A [P1] 199=0 → 거부
- `r4_arm_check`는 199≠1이면 쓰기 없이 거부한다.
  - 199는 모든 서보 토크의 AND이고, 읽기 실패도 0이 된다. 그래서 "전부 꺼짐"의 증거가 아니다.
  - hold는 이제 항상 한다(토크가 반드시 1이므로). 전부 꺼진 상태의 복구는 이 경로에서 하지 않는다(개별 근거와 별도 절차 필요).
- 가짜를 고쳤다:
  - 220은 연결+trigger로 받는다(펌웨어 :835–840, 토크 조건 없음).
  - `P3_TORQUE_MIX`로 서보별 토크를 준다: 199=AND, 199 쓰기는 전부에 적용, 토크 ON 서보만 목표로 간다.
- **T5b** (j3 OFF, 199=0, j1 목표 +80): 거부, commit 0, 토크 쓰기 0, heartbeat 0.
- 영향: 원본 bringup을 끝낼 때처럼 팔 토크가 꺼진 상태에서는 v3r4가 활성화를 거부한다. 전원을 다시 넣는 것은 F1(부팅 시 팔 토크 ON) 사건이다.

## B [P1] 그리퍼 검사
- 그리퍼도 함께 검사한다.
  - present 240을 읽는다.
  - sentinel 20 B(200..216, 서보별 다른 값) → 222 → goal 216을 읽는다(펌웨어 read_goal_position은 5개 모두 읽음).
  - |goal−present| ≤ **60(Lv3 판단 필요 값)**, sentinel이 남으면 거부한다.
- 그리퍼 명령(221)은 추가하지 않았다.
- 가짜 `P3_GRIPPER_GOAL_OFFSET`. **T5c** (그리퍼 목표 +1000): 거부, commit 0.
- 영향: 그리퍼가 물체를 물고 접촉 hold(목표가 현재보다 더 닫힘) 중에 재시작하면 거부된다(fail-closed).

## C [P1] claim 뒤 소유자 재검사 (P1b)
- claim 직후, 첫 버스 거래(clear·ping) 전에 `/proc/*/fd`를 다시 훑는다.
  - stat의 st_rdev가 장치와 같은 fd를 찾는다.
  - 조건: 자기 프로세스는 정확히 2개(SDK+claim), 다른 프로세스는 0개.
  - EACCES/EPERM(다른 사용자)은 가시성 한계로 세어 로그에 남긴다. 그 밖의 오류는 거부한다.
- **T11:** launch 파일 자체의 포트 검사를 통과한 뒤, plugin claim 전에 비-flock fd를 연다.
  - 결과: claim은 **성공**했다(Codex 반례 재현). P1b가 다른 소유자 1개로 거부했고, 패킷은 0이다.
- 참고: capture launch 파일에도 시작 전 포트 검사(`held by PID`)가 있다. T11 첫 시도에서 그것이 먼저 거부했고, holder를 launch 검사 뒤로 옮겨 재현했다.
- 남은 한계(그대로):
  - root와 다른 사용자의 fd는 보이지 않는다.
  - P1b 뒤에 비-flock 원본 드라이버가 여는 것은 TIOCEXCL로 막힌다(root는 예외).

## D [P2] P0 입력·도구 실패 처리
- 인자 3개 미만은 exit 2.
- PID 파일은 정확히 10진 PID 하나여야 한다. 빈 파일이나 `not-a-pid`는 거부. 기록 없음은 명시적 `-`로만 받는다.
- launch 파일이 없거나 읽을 수 없으면 거부. grep 결과는 0(발견) / 1(없음) / ≥2(검사 실패, 거부)로 구분한다.
- fuser는 `LC_ALL=C`로 돌리고, rc>1이거나 stderr에 이름·접근 문자 밖의 내용이 있으면 "검사 못 함"으로 거부한다.
- `/proc` 경로: EACCES는 가시성 한계(LIMIT 줄에 개수), 다른 오류는 거부.
- **T7 12경우가 기대대로였다.**
  - 기존 6경우
  - 새 6경우: 인자 없음 2, launch 없음 1, `not-a-pid` 1, 빈 PID 1, fuser 대역 rc 2 1, 명시 `-` 0
- 운영 명령에는 실제 launch와 포함 launch를 모두 넘겨야 한다(사용법 주석).

## E [P2] 판정기 거짓 성공
- activated 조건을 모두 만족해야 성공이다.
  - `System starting`
  - profile `verified=1`
  - spawner `Configured and activated`
  - 활성화 실패·거부 줄 0
  - `P3_R4 recovery checks passed`는 r4_passed로 따로 센다.
- T8 조건: activated, commit ≥1개, 모두 accepted, fatal 0.
- Codex 최소 실패 로그 복사본(`test/out_e_fixture`): activated false, T8 false. Codex 증거 폴더 원본은 그대로 뒀다(요약을 실수로 덮었다가 제출 요약기로 다시 만들어 되돌림, activated true 원본 결과).
- **T12:** 실제 실행에서 R4 통과 뒤 원본 활성화가 거부된 경우(관절 한계 밖). r4_passed true, activated false, T8 false.

**T1 정정**
- 지표 이름을 `wheel_goal_nonzero_s_after_first_packet`으로 바꿨다. 가짜 바퀴 **목표**가 0이 아닌 시간이지, 제동 시간이 아니다.
- 상한 = .5 − 옛 heartbeat 나이 + .04다.
- 결과: .440 s ≤ .458 s(나이 .082). 정지 판정 통과 시각은 launch 뒤 1.957 s로 따로 적는다.
- 옛 .48/.57 수치는 철회한다.
- 가짜 초기 바퀴를 [v,0]에서 직진 [v,v]로 고쳤다(T1·T2 다시 실행).

## P2 추가 시험
- **T13 millis 넘침:** 첫 패킷 150 ms 뒤 2³²→0 넘침. P2 값 −140, −37, 68(uint32 차 계산)로 통과, 활성화 정상.
- **T14 옛 응답 3개 묶음(100 ms 간격 값):** 첫 read 직전에 한꺼번에 도착시켰다. P2 1단계에서 거부.
  - SDK `txPacket`이 쓰기 전에 매번 `clearPort`를 한다(`protocol2_packet_handler.cpp:296`). 그래서 묶음 중 첫 응답만 그 거래에 섞이고 나머지는 다음 요청 때 버려진다.
  - 따라서 "일정 간격 옛 응답 3개가 3번의 요청에 하나씩 들어가는" 경우는 요청마다 늦은 응답이 새로 와야 해서 물리적으로 어렵다고 본다. 이것은 증명이 아니다. P2는 내용 검사이지 세대 증명이 아니라는 한계는 그대로다(T3c 같은 내용 응답).
- **가변 지연·갱신 위상(순수 계산, `test/p2_mc/p2_millis_mc.py`):** 20 ms 갱신 위상은 무작위, 지연은 13 ms + 균등(0,J).

| J (ms) | 0 | 5 | 10 | 20 | 30 | 50 |
|---|---|---|---|---|---|---|
| 정상 시작 거부 확률 | 0 | 0 | 0 | 1.1 % | 6.1 % | 31 % |

  - 지연 튐(J 5 + 1 % 확률 +30/+60 ms, 5 % +30 ms)이면 1.7 / 3.0 / 8.2 %.
  - Pi 실제 지연 분포는 측정하지 않았다. 자동 재시도로 완화하지 않는다(거부 뒤 수동).

## 같은 500 ms 창
- hold의 220 쓰기는 확인된 heartbeat 뒤 **400 ms 안**일 때만 보낸다(새 상수, Lv3 판단). 넘으면 쓰기 없이 거부한다.
- 로그에 "220 sent X ms, verified Y ms after heartbeat"를 남긴다.

## 결과 (가짜 펌웨어 P3_LAT_MS 10, `test/r4_results.json`)
- **20/20 통과.** T1·T2·T3a/b/c·T4·T5·T5b·T5c·T6·T7(12)·T8·T9·T10a/b/c·T11·T12·T13·T14
- T13만 가짜 39b6220b(넘침 옵션 추가본)로 다시 돌렸다. 나머지는 그 직전 가짜로 돌렸고, 차이는 환경변수를 줄 때만 동작하는 코드뿐이다.
- **기존 v3 회귀 14건**(`test/run_v3_regress_all.sh`, 반영 전 요약 `test/prev_review1/`): 판정이 모두 같다.
  - commit 거부 0, FATAL 줄 같음(cal7000·ping_fail·ping_late는 기존과 같은 거부).
  - commit 총수만 b1on_rb·cal1500·cal5000·rb_mm1에서 +1~2. 실행 시간 차이다.
- **26 ms 냉시작 6회**(`test/lat26_results.txt`): **6/6 활성화**, 각 commit 16, R4 거부 0. 반영 전 기록은 5/6이었다(1회 P3 읽기 시간 초과). 표본이 작아 확률 결론은 내지 않는다.

## 알려진 한계
- 실물·탑재 펌웨어 확인 0. 가짜는 후보 소스 50ecafe1 모형이다.
- P1/P1b: root와 다른 사용자는 보이지 않는다.
- P2: 같은 내용의 늦은 응답(T3c)은 그 거래에서 구분하지 못한다.
- 활성화가 1~2 s 늘고 읽기가 늘었다(읽기 시간 초과는 fail-closed).
- 그리퍼 60 tick과 창 400 ms는 Lv3가 판단할 새 값이다.

---
## Lv3 조건 반영 (12-08 오후): 창 시작 시각·S2 순서·T15/T16
Lv3 회신(승인, 조건 2개): ① 그리퍼 60 수용(접촉 hold 중 재시작 거부를 명령서에 적기) ② 400 ms는 **heartbeat(19) 쓰기 직전 호스트 시각**부터 세야 함.
- 반영 전 상태 `artifacts/r6_capture_overlay_v3r4/r4_window_pre/`(cpp ffa24864, 가짜 39b6220b, check 42cd72b1, summarize 29ce715b, 결과 14720f92).
- diff: 제품 `ARM_SMOOTH_R4_window_fix.diff` (d9ca09f3), 시험 `ARM_SMOOTH_R4_window_test.diff` (051ed0f5, Lv3 조건 2 반영분 포함; 1차 보고 때 9aeec141).
- 새 SHA: cpp **42240205**(hpp 636215ab 그대로, P0 a00f119d 그대로), 가짜 a9e03902, check **51f18a22**, summarize **e073474d**, run_r4_case **e2f8bd1a**, run_r4_all adf3e4df, `test/r4_results.json` **301b93e3**, `test/lat26_results.txt` bcc95af4, `src_SHA256SUMS` 0a96ce07. (1차 보고 때 check d253c72c·summarize 883e4438·결과 41f32adf)

**② 창 시작 시각** — 반영 전에는 15=1을 확인한 시각부터 셌다(구 785행). 이제:
- `r4_heartbeat_connect`가 `send_heartbeat` 바로 앞에서 `t_send`를 잡는다(cpp 784행). 확인되면 `last_heartbeat_t_ = t_send`(792행).
- `r4_arm_hold`의 400 ms 검사(757행)와 로그는 "heartbeat 송신 뒤 ms"다.
- **S2 순서 변경(새로 발견, 이유):** 송신 시각부터 세면 26 ms 지연에서 S2(heartbeat → arm_check 약 340 ms → hold)가 약 390 ms가 되어 정상 시작도 거부될 위험이 있었다(반영 전 lat26 기록: 확인 뒤 340~344 ms에 220).
  - 그래서 S2를 P4→P5와 같은 순서로 바꿨다: 끊김 → 정지 → **arm_check → heartbeat → hold**(373행).
  - 끊긴 동안 펌웨어는 220/221을 버리므로 확인한 목표가 그 사이에 바뀌지 않는다.
    - 근거(Lv3 조건 1, 후보 소스 `~/.arduino15/packages/OpenCR/hardware/OpenCR/1.5.3/libraries/turtlebot3_ros2/src/turtlebot3/turtlebot3.cpp` 50ecafe1):
      - 220 `case ADDR_GOAL_POSITION_WR_JOINT` :835–840: `get_connection_state_with_ros2_node() == true && …wr_joint == true`일 때만 `write_goal_position_joint`, 아니면 trigger만 지움.
      - 221 `case ADDR_GOAL_POSITION_WR_GRIPPER` :842–847: 같은 조건.
      - 전류 목표 쓰기도 같은 조건(:905, :912). 연결 상태는 heartbeat 변화로 :943–967에서 정하고 15에 쓴다(:933–940 getter/setter).
      - :815–821은 바퀴(CMD_VEL) 근거이고 팔 근거가 아니다(이전 표기 정정).
    - 한계: 실제 탑재 펌웨어가 이 소스와 같은지는 확인하지 않았다. 다르면 이 순서는 가짜 펌웨어 가정에 기댄다. 그 경우에도 T16처럼 되읽기 불일치로 거부되므로 안전한 쪽이다. 단, 이전 목표=present이면 차이가 보이지 않는다(움직임도 없다).
- 결과: lat26 6회 모두 220이 송신 뒤 **52~54 ms**(P5·S2 모두)에 갔다.
- 남은 한계: 확인 폴링은 300 ms이고 한 번 읽는 데 SDK 대기가 ~34 ms다. 그래서 정상 경로에서 400 ms를 넘기려면 호스트가 멈춰야 한다. 400 ms 검사는 그런 멈춤에 대한 가드다.

**새 시험(가짜만)**
- **T15** `P3_CONNECT_DELAY_MS=250`(끊긴 상태에서 연결을 250 ms 늦게) + `P3_STALL_ON_CONNECT_MS=200`(15=1 응답 직전 plugin 프로세스를 SIGSTOP 200 ms, /proc fd로 찾은 자기 시험 프로세스만).
  - 확인이 송신 뒤 499 ms → "arm hold not sent: 499 ms … refused", **220 0회**, 활성화 거부.
  - (반영 전 계산이었다면 확인 시각부터 0 ms로 보고 보냈을 경우다.)
- **T16** `P3_GOAL_OFFSET=0,20`(60 안이라 검사 통과) + `P3_DROP_220_N=1`(펌웨어가 첫 220을 창 경과로 버린 모형).
  - 되읽기 [3430,…] ≠ present [3410,…] → "hold = present not verified" 거부.
  - 기존 시험 중 이 경우를 직접 보인 것은 없었다(기존 rb_mm은 되읽기 값 주입이지 220 버림이 아니다). 그래서 T16을 추가했다.
  - 이전 목표가 present와 정확히 같으면 버려져도 되읽기는 같다. 그 경우 목표가 이미 present라 움직임은 없다.

**판정기 정정(이번 실행에서 드러남)**
- (Lv3 조건 2 반영) `ctrl-c` 표시는 **하네스 SIGINT 뒤**에 나온 것만 인정한다.
  - run_r4_case.sh가 `harness_sigint_after_s`(=RUN)를 남긴다. timeout은 launch_t0+RUN에 SIGINT를 보낸다.
  - 표시 뒤 첫 `signal_handler(signum=2)` 줄의 ROS 시각이 그 순간의 −0.3~+3 s 안일 때만 나눈다.
  - 파일·표시가 없거나 시각이 다르면 전부 fatal로 센다.
  - 판정 결과(r4_results.json)의 사례마다 `shutdown_errors`(건수·첫 줄·나눈 근거)를 남긴다.
  - check_r4의 T10b가 앞 사례 요약 변수를 쓰던 것도 고쳤다(판정식은 그대로).
- T8이 robot_state_publisher의 종료 신호 사망(exit −2)을 활성화 오류로 세어 실패했다. 이 줄은 run_r4_case의 `timeout -s INT` 뒤 `user interrupted with ctrl-c` **다음**에 나온다.
- 그래서 그 표시 **앞** 줄만 `fatal`로 센다. 뒤 줄은 `shutdown_errors`로 따로 남긴다. 표시가 없으면 전부 센다(fail-closed).
- 이번에 shutdown_errors가 있던 사례: t8_cold 1, t8_cold_v3 1, t3a 2.
- T9 기대 순서를 새 S2 순서로 바꿨다(시험 정의 변경).
- 실수 기록: 재요약 중 v3 회귀 `out_rg_*` 요약을 r4 요약기로 덮었다가 `summarize_v3.py`로 다시 만들었다. 원본 로그(fw.jsonl·launch.log)는 손대지 않았다.

**결과**
- `run_after_window.sh`: **R4 22/22 통과**(T15·T16 포함, 마지막 판정은 위 판정기 정정 뒤 같은 로그로 다시 계산).
- 26 ms 냉시작 **6/6 활성화**(commit 16).
- v3 회귀 14건은 v3 overlay(변경 없음)라 다시 돌리지 않았다.

**명령서에 넣을 운영 한계(Lv3 지시, v3r4 명령서 작성 때)**
1. 그리퍼가 물체를 쥔 채 목표가 present보다 더 닫힌 쪽(>60 tick)에 남으면 재시작이 거부된다. G3 방식(접촉 시 goal=present hold)이면 생기지 않는다.
2. A 때문에 팔 토크 OFF(원본 bringup 종료 뒤 등)이면 v3r4 활성화가 거부된다. 복구는 별도 절차(재부팅 = F1 부팅 팔 토크 ON 사건)를 미리 적는다.
3. 첫 Pi 실행에서 P2 가변 지연 거부 등 실패 횟수와 원인 줄을 기록한다. 자동 재시도는 없다.

**Lv3 조건 1·2 반영 뒤 재실행(12-08 14시대, `test/run_after_window2.log`)**
- 같은 빌드(cpp 42240205)로 R4 22사례 + 26 ms 6회를 처음부터 다시 돌렸다. 이때 C4 학습(GPU, CPU 1코어)이 함께 돌고 있었다(24코어, 부하 ~1.5).
- **22/22 통과.** 모든 사례가 "harness SIGINT +0.001~0.008 s"로 나뉘었다(T7은 launch 없음).
- shutdown_errors가 남은 사례: T5 1건(robot_state_publisher exit −2), 판정 결과에 첫 줄을 남김.
- 26 ms 6/6 활성화(commit 16·16·16·15·16·16), 220은 송신 뒤 P5 53~55 ms, S2 53~59 ms.
