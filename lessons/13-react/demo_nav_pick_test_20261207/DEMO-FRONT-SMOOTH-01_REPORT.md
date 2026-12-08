# DEMO-FRONT-SMOOTH-01 반영 보고 (12-08, 「Demo_owner_contract.py 중간 시연」 → 「Lv3 검토」)

Lv3 회신(조건부 승인)과 정정 회신((a) = S1~S4 + F 통과 뒤)을 반영했다. 실물 구동은 0회이고, Pi에는 파일만 설치했다.

## 새 SHA (PC 원본 = Pi 설치본, 앞 12자리)
| 파일 | SHA | 비고 |
|---|---|---|
| pi/smooth_arm_move.py | f353f831059e | S1~S4, `--mode sequential`(기본)/`overlap`, 기본 vel 12·acc 4, 허용 범위 vel 4..16·acc 2..6 |
| pi/drive_mode_evidence.py | 098a73c5340d | S2 근거 표 생성(읽기만) |
| pi/make_demo_launch.py | 2b431c3f38b5 | L1·L2 |
| pi/search_spin.py | 3c8d6068be0c | T1·T2·5·6·(d) |
| pi/install_to_pi.sh | a64d4daa2acf | 근거 표 생성 단계 추가 |
| pi/unfold_only.sh / unfold_only_capture.sh | ac9c8bb750e0 / d20a1dc36b37 | 변경 없음(기본값을 smooth 쪽에서 바꿈) |
| front_smooth_fcl.py | a4e08fd2b5c0 | F 계산 |
| llm_pick_item_test.py | 19854ba04ece | 변경 없음 |

Pi에서 생성된 파일:
- `drive_mode_evidence.json` b4436c6e…
- `demo_bringup/capture_urdf.py` 6981380c…
- `demo_bringup/capture_robot.launch.py` d121beb2…(overlay v2t 원본 그대로 복사)
- `pi_pick_demo.launch.py` b59543a9…

## S (smooth_arm_move)
- **S1** 처짐 보정(≤30 tick, 1회) 뒤 관절 하나라도 |목표−현재| > 12 tick이면 hold하고 status stopped, 종료 2.
  - 가짜 OpenCR 시험에서 마지막 관절 j1을 25 tick 모자라게 막음(고착 기준 30 미만이라 고착 검사에 안 걸림) → `end error [-25,0,0,0] ticks > 12` hold 확인.
  - 이미 있던 고착 시험(j2를 45 tick 모자라게 막음)은 그대로 hold.
- **S2** 커밋 전에 `~/p3_demo_search/drive_mode_evidence.json`에서 관절 1~4가 모두 `velocity_based`인지 확인하고, 아니면 장치를 열기 전에 중단한다.
  - 판정 규칙: 표본 ≥10, 실행 ≥5회, profile 8/3, 최대 속도 ≤ 2×125 tick/s, breakaway 순간 이동 ≤60 tick.
  - v13m 계열 실물 보고서 33개(breakaway가 있는 것) 결과:

| 관절 | 표본 | 실행 | 속도 tick/s (최소/중앙/최대) | 최대 순간 이동 |
|---|---|---|---|---|
| 1 | 120 | 12 | 34 / 89 / 102 | 24 |
| 2 | 234 | 13 | 26 / 103 / 115 | 27 |
| 3 | 93 | 19 | 34 / 115 / 137 | 32 |
| 4 | 173 | 15 | 39 / 132 / 141 | 33 |

  - 시간 기반 모드였다면 vel 8 = 8 ms이므로 55 tick 경유점을 사실상 즉시 이동해야 한다. 네 관절 모두 기대 속도(125) 근처였다 → 속도 기반으로 판정.
- **S3** 장치를 열기 전에 사람이 배터리 전압을 입력하고, 12.0 V 미만이면 중단한다. 입력값은 보고서 `battery_v_operator`에 기록한다.
- **S4** stopped면 `reports/SMOOTH_STOPPED.lock`을 쓰고, 이 잠금이 있으면 실행을 거부한다(재시도 금지). 출력 문구에 "Lv3 판단 뒤 사람이 삭제, 수동 대체는 unfold_only_v13m.sh만"을 넣었다.
- 그 밖에:
  - 기본 vel 12·acc 4, 기본 mode는 sequential(앞 관절이 12 tick 안에 도착하면 즉시 다음, dwell 0).
  - overlap(75%)은 아래 F를 통과했으므로 Lv3 확인 뒤 `--mode overlap`으로만 쓴다.
  - 가짜 OpenCR에서 front까지 걸린 시간: sequential 8.3 s, overlap 6.9 s.

## F (PC 모형, `artifacts/demo_front_smooth_fcl_v1/result.json` aaa9ea29…, 로그 `artifacts/demo_front_smooth_fcl_v1.log`)
- 검사 방법:
  - 서보 사다리꼴 시간 모형(vel 12 = 187.6 tick/s, acc 4 = 976 tick/s²)으로 smooth_arm_move의 커밋 시점(overlap 75%/40 tick, sequential ≤12 tick)을 재현했다.
  - 동시 자세를 관절 변화 ≤3°마다 표본으로 잡았다.
  - 판정기는 C5 `capture_move_plan_v2.check_pose`·`evaluate`를 그대로 썼다: 라이다 75/83/91 mm, 받침 쌍은 떨어지기만, 라이다 시작 접촉은 L3-15의 3쌍만 허용, 그 밖은 ≥10 mm, 새 접촉 0, 끝 자세 ≥10 mm.
- 결과: 10건 모두 통과했다. 정지 자세 front의 최소 거리는 17.9 mm(link4~wrist_bracket), capture는 14.0 mm(base_scan~link3, 75 mm).

| 경우 | 시간 s | 경로 최소(접촉 해제 뒤) m | 끝 최소 m | 정적 전류 mA |
|---|---|---|---|---|
| fold_0812→front overlap75 / sequential | 7.08 / 8.48 | .0155 / .0158 | .0179 | 463 |
| fold_0812→capture overlap75 / sequential | 7.15 / 8.55 | .0137 | .0140 | 463 |
| fold_0EQ→front overlap75 / sequential | 14.31 / 16.94 | .0137 | .0179 | 535 |
| fold_0EQ→capture overlap75 / sequential | 10.35 / 12.31 | .0140 | .0140 | 535 |
| capture→front / front→capture (j1만) | 4.82 | .0137 | .0179 / .0140 | 410 |

- j1 회전 구간(.659→0, →1.333, 그리고 1.333↔0)이 모두 포함되어 있다.
- fold_0EQ 시작 때 맞닿아 있는 쌍: 받침 쌍 + base_scan~link5(L3-15 승인 쌍). 관절 1이 움직이기 전에 모두 10 mm 이상으로 떨어졌다.
- 한계:
  - 서보 추종 오차·처짐(P 서보)과 끝 보정(≤30 tick)은 모형에 넣지 않았다.
  - ±tick 섭동 조합은 계산하지 않았다.
  - F 실행 시 기록된 smooth_arm_move SHA는 eea3b61d…(S 반영 전)다. 경로를 정하는 `phases_from`·`to_tick`·`TARGETS`는 S 반영본과 같다(S 변경은 감시·종료·입력만).

## L (make_demo_launch)
- **L1**
  - 덮어쓰기 블록에 실제 한계 목록, 새 `LIMITS_SHA256` = **3856c7fc987d071f5f38b7d2de5c65abcaa6f604f54a1291f10d84db4f846b8b**, `ENVELOPE_ID = 'demo_pick_wide'`를 넣었다.
  - `limits_sha()`도 다시 정의해 실제 목록으로 계산하고, assert로 확인한다. 옛 기본 인자를 이용하던 우회는 없앴다.
  - 기록은 `demo_bringup/limits_record.json`. 촬영 envelope SHA는 어디에도 주장하지 않는다.
  - Pi에서 확인: `limits_sha()==LIMITS_SHA256` True, `raw_limits(실제 offsets)` 통과.
- **L2**
  - 한계 상자 = LIM_R6(URDF) ∪ front±.15 ∪ B±.15(front↔B 전이는 j1만 다르므로 포함됨). j1 위쪽은 모터 raw < π가 되도록 제한했다.
  - 논리값: j1 [−2.8274, 2.3753], j2 [−1.7907, 1.12], j3 [−.9425, 1.2598], j4 [−1.3, .35]
  - `require_arm_inside_limits='true'`는 유지했다(override에서 CAPTURE_PARAMS를 바꾸지 않음).
  - 이 상자에 대해 확인한 것(raw_inside):
    - 상자 안: front, B, 집기 IK 자세, B 출발 전이 [1.333, −.273, 0, 0]
    - 상자 밖(켤 때 거부): 접힘 fold_0812(j3 1.39), fold_0EQ(j3 1.69)
  - enforce false는 시연 한정이다.

## T·5·6·(d) (search_spin)
- **T1** `arm_xy()`에서 TF 프레임(end_effector_link, link5, camera_link, link4, link3)이 하나라도 없으면 Abort한다. link3를 추가했다.
- **T2** 시작할 때 `ARM_IK_LIM`이 r6가 아니거나 `arm_ik.LIM is not LIM_R6`면 종료 2.
- **5**
  - 회전 여유 기본값을 .05로 바꿨다. 팔 점 반지름은 camera_link .06, 나머지 .04.
  - 회전할 때마다 ".132 m 아래 물체는 라이다가 못 봄 — 눈으로 확인" 문구를 출력한다.
- **6** 
  - arm_to의 dur는 3×max|Δq| 이상이 되도록 늘린다(Δq/dur×.15 ≤ .05).
  - effort를 못 받으면 dur ≥3 s.
  - 각 팔 동작마다 joint_states 주기 중앙값과 최대 전류를 `reports/pick_*.json`에 남긴다.
- **(d)**
  - `--item`이 있고 standing이며 꼭대기 ≥ .118인 물품만 집는다. 아니면 종료 7.
  - `--bin`은 실행하지 않는다(종료 7).
  - 그리퍼 G3:
    - 목표 간격 = 폭 − 10 mm. 사용자 실측 선형 매핑(관절 .019 = 72.5 mm, −.010 = 17 mm)을 쓴다.
    - 위치가 .4 s 정체되면 접촉으로 보고 그 위치로 hold.
    - 성공 = 접촉 ∧ 간격 ∈ [폭−6, 폭+2] mm.
    - 위에서 잡는 높이의 폭: 콜라 52.5 → 목표 42.5, 포켓볼 뚜껑 23 → 닫힘 한계 17, 초코에몽 37 → 27.
  - arm_to 중 팔 effort(overlay v2t = XM430 present current mA)가 900을 넘으면 hold 후 Abort.
  - 첫 회는 `--keep` 없이 실행한다(기본).
- **못 한 것(보고)**
  - 배터리 전압은 OpenCR sensor state에만 있고 broadcaster가 없어 토픽이 없다. 그래서 실행 중 11.5 V 정지는 불가하고, 출력과 기록에 명시한다.
  - 그리퍼 전류도 state가 없어서 접촉은 위치 정체로만 판단한다.
- `--move` 후진: Pi `pi_exec_cont.py` SHA df5e4ec782aaa7b8…가 PC와 같다. rear 섹터(180°±20°) BLOCK .30 m를 확인했다.

## 기타
- Pi `unfold_only.sh` 뜻 변경을 다음 4개 명령서에 정정했다: ORBIT_V2T_COMMANDS, ORBIT_SIMPLE, ORBIT_MULTI_V1_COMMANDS, CRUSHED_CAPTURE_COMMANDS.
  - 촬영 펴기 명령 → `unfold_only_v13m.sh`로 바꾸고, 맨 위에 정정 문구를 넣었다.
  - 옛 검토 요청서·STATUS 이력은 원문을 유지했다.
- `TRACKED_CHANGES.md`에 무엇·어떻게·왜·되돌림을 기록했다.
- 시험:
  - pyflakes 경고 0(.py 7개).
  - 가짜 OpenCR 4경우: front·capture 도달, j2 고착 hold, 마지막 관절 25 tick 모자람 → S1 hold.
  - L 가짜 HOME 생성 시험, Pi 설치본 import·SHA 확인.
  - ROS 통합 모의는 하지 않았다.

## 확인 요청
1. (a)·(e)·(c)·(b)를 순서대로 허용하는지.
2. 첫 회를 `--mode sequential`로 할지, F를 통과했으니 overlap으로 할지.
3. 배터리 실행 중 감시가 없는 상태에서 (d)를 허용하는지.

## Lv3 확인 (12-08) — 조건부 승인
- F 기록 보충: F 실행 때 기록된 smooth_arm_move는 eea3b61d…이다. 경로를 정하는 함수(`phases_from`·`to_tick`·`TARGETS`)는 f353f831…과 같고, S 반영에서는 감시 부분만 바뀌었다. 그래서 F 결과는 f353f831에도 유효하다(Lv3 대조 확인).
- 순서와 조건은 `DEMO_TONIGHT_COMMANDS.md` §E에 정리했다:
  - 순서 (a)→(e)→(b)→(c)→(d)
  - 첫 회는 sequential, vel 12. overlap은 2회째부터(≤700 mA, 끝 오차 ≤12 tick)이고, vel 16은 불허
  - (d) 1회는 직전 전압 ≥12.0 V, 앞 단계 hold 0, 받침 대기가 조건

## 실물 1회째 (a) 정지와 수정 (12-08 11:20) — Lv3 판단 요청
**실물 결과(사용자 터미널 출력, 보고서 `~/p3_demo_search/reports/smooth_front_20261208T112027.json` — Pi 연결이 끊겨 PC로 가져오지 못함)**
- 시작값은 present [3411,709,3497,2553], held goal [3411,709,3497,2554]였다. F가 다룬 접힘 2종과 다른 시작값이다.
- 단계 [(3,3365),(4,1540),(3,3178),(2,1886),(1,2541)] 중 단계 1에서 j3가 3497 → **3383에서 멈췄다(목표보다 18 tick 모자람)**.
- sequential은 ≤12 tick이 되어야 다음 단계로 넘어가는데, 모자람이 30 이하라 고착 감시에도 걸리지 않았다. 그 상태로 전체 시간 제한(약 42 s)까지 기다리다 `did not arrive in time`으로 hold했다.
- 끝 present는 [3411,709,3383,2558]이다. 사용자 보고로는 팔이 다 펴지지 않은 채 토크 ON hold였다. 잠금이 생겼고, 2회째 실행은 잠금 때문에 거부됐다(정상).
- 원인: 중력 처짐(P 서보 정상상태 오차)이다. v13m은 경유점마다 보상했고, 새 도구는 끝에서 1회만 보정했다.

**수정 (smooth_arm_move 11d4aa3d2227, 이전 f353f831)**
1. 순차 처짐 처리:
   - 단계 관절이 13~30 tick 모자란 채 0.3 s 정체하면, 그 관절 목표에 모자란 만큼(≤30) 더 주고 곧바로 다음 단계로 간다(`phase_sag_bias` 기록).
   - 30을 넘는 정체는 그대로 고착 hold다.
   - 단계별 시간 제한(사다리꼴 시간×2+3 s)을 넣었다. 넘으면 hold하고 모자람을 표시한다.
2. **기존 결함 수정:** 같은 관절의 앞 단계(j3 80° 선행)가 새 목표로 대체된 뒤에도 고착 감시에 남아 있었다. 그래서 j3 80° 선행이 있는 시작값에서는 반드시 오판 hold가 났다(가짜 시험에서 187 tick 오판). 이번 실물은 그 전에 멈춰서 드러나지 않았다. 이제 대체된 단계는 감시에서 뺀다.
3. **배터리(사용자 12-08 결정: 사람이 전압을 잴 방법이 없음 → 입력 없앰):**
   - 대신 OpenCR 제어표 42(battery_voltage int32 0.01 V, `opencr_control_table.hpp`)를 읽기만 한다. v13m 파일은 바꾸지 않고, 이 프로세스의 READ allowlist에만 42/4를 추가했다.
   - 시작 <12.0 V면 아무것도 쓰지 않고 `refused`(잠금 없음). 이동 중 0.5 s마다 읽어 <11.5 V면 hold.
   - 값이 6~20 V 밖이면 '읽기 불가'로 기록하고 계속한다.
   - 실물에서 이 주소 값이 맞는지는 아직 확인하지 않았다. 첫 실행 `battery` 기록으로 확인한다.
   - (d) 직전 전압은 (b) 전 마지막 펴기 보고서의 OpenCR 값으로 대신한다. launch 중에는 포트를 쓸 수 없어 읽지 못한다.

**시험**
- 가짜 OpenCR(`tests/test_smooth_fake_opencr.py`, 로그 `.log`): 9/9 통과.
  - 오늘 시작값 + 처짐(j3 18, j2 10, j4 8, j1 4): front·capture sequential, overlap 모두 reached, 끝 오차 ≤8.
  - 배터리 11.8 → refused(쓰기 0).
  - 이동 중 11.4 → hold.
  - 읽기 불가(0) → reached.
  - j3 처짐 45 → 고착 hold.
  - j2 고착 → hold.
  - j1 25 모자람 → S1 끝 오차 hold.
- **F v2** (`artifacts/demo_front_smooth_fcl_v2/result.json` 4ca2a0985e06, front_smooth_fcl efd9859af4b3):
  - 시작값 3종(fold_1208 오늘, fold_0EQ, fold_0812) × front/capture × overlap/sequential × 처짐 0/30 tick = 24건, 모두 통과(라이다 75/83/91).
  - 경로 최소 13.7 mm, 끝 최소 14.0 mm, 정적 전류 최대 535 mA.
  - 처짐 30 모형: 단계마다 30 tick 모자란 채 다음 관절을 시작하고(바이어스 효과는 무시해 보수적), 끝에서 4관절을 동시에 목표로 보정한다.

**Pi 설치:** 아직 안 함(PC에서 Pi 연결 안 됨). Pi가 켜지면 사용자가 `bash pi/install_to_pi.sh`를 실행한다(P3_PI로 주소 지정).

**요청**
1. 잠금 `SMOOTH_STOPPED.lock`을 사람이 지우는 것을 허용하는지.
2. 수정본으로 (a)를 다시 실행하는 것(sequential, vel 12, acc 4, 현재 처진 자세에서 시작)을 허용하는지. 시작값은 held goal −60 tick 검사를 통과해야만 움직인다.
3. 배터리를 사람 입력 대신 OpenCR 42 읽기로 바꾼 것을 S3 대체로 인정하는지.

## Lv3 회신 반영 (12-08, (a) 재실행 조건부 승인)
- 배터리 시작 검사를 fail-closed로 바꿨다. 값이 3S 범위 9.0~13.0 V 밖이거나(읽기 불가 포함) 12.0 V 미만이면 refused다(쓰기 0, 잠금 없음). 이동 중 범위 밖 값은 `battery_unreadable_during_move`로 기록하고 계속한다.
- 결과 보고용 기록을 추가했다:
  - `phase_sag_bias`에 그 순간의 전류(mA)
  - `done`에 peak_current_ma
  - 끝에 `요약:` 줄(battery_raw, sag_bias(관절, 모자람, 최대 mA), peak, 끝 오차)
- **smooth_arm_move 새 SHA 153c8a73c5e7.** 경로 함수는 바뀌지 않아 F v2가 그대로 유효하다.
- 가짜 OpenCR `tests/test_smooth_fake_opencr.py` 11/11 통과. 추가 경우:
  - raw 0 → refused
  - 13.5 V → refused
  - 이동 중 0 → 계속, reached
- Pi 설치는 아직 못 했다(연결 안 됨). 실행 순서는 `DEMO_TONIGHT_COMMANDS.md` §E 맨 위에 적었다. 1회째 보고서는 Pi에 연결되면 가져와 SHA를 기록한다.

## 실물 2회째 (a) 정지와 수정 (12-08 13:30) — Lv3 판단 요청
**순서 이행:** 설치 → Pi SHA 153c8a73 확인 → 잠금 삭제 → (a) 1회.
- 1회째 보고서는 **Pi에서도 0 바이트**였다(`artifacts/demo_smooth_runs/`, e3b0c442 = 빈 파일).
  - Pi 부팅 시각이 13:28:46이다. 11:20 실행 뒤 전원이 꺼지거나 재부팅되면서, SD에 기록이 반영되기 전에 끊긴 것으로 보인다.
  - Pi 디스크는 97%(남은 공간 453 MB).
- 2회째 보고서: `artifacts/demo_smooth_runs/smooth_front_20261208T133003.json` 52315b40.

**2회째 결과**
- battery raw **1206**(12.06 V). 0-EQ 실측 12.37 V와 같은 범위라 주소 42가 맞다는 근거다.
- 시작값 present [3417,708,3533,2510]. 재부팅 뒤 F1 토크 ON 처짐으로 1회째 끝(3383)보다 더 접혀 있었다.
- 단계 1(j3 3533 → 3365) 커밋 1.1 s 뒤, j3 **−1323 mA > 900**으로 hold했다. present [3417,710,3486,2506].
  - 1.1 s 동안 47 tick 이동, 약 43 tick/s(계획 187의 1/4).
- 지금 팔은 그 자세로 토크 ON hold 중이고 잠금이 있다.

**원인 판단**
- v13m 실물 보고서(Pi `p3_capture_release_v13m/reports`)를 보면, 깊은 접힘(j3 >3480)에서 j3가 잘 안 움직였다.
  - 0924 실행: 3566에서 출발해 bias −4~−24를 쓰며 18 s 걸려 3511까지 풀렸고, 그 동안 전류는 380~444 mA였다.
  - 1207 19:56 실행: 3538에서 bias −20, 약 16 s, 300~409 mA.
  - 그 뒤로는 55 tick 경유점마다 약 28 tick/0.23 s로 정상 이동했다.
- 새 도구는 j3 목표를 168 tick 앞에 한 번에 줬다. 서보 내부 목표(속도 프로파일)는 187 tick/s로 앞서 가는데 관절은 약 43 tick/s만 따라가서, 위치 오차가 약 150 tick까지 커졌고 그만큼 전류가 1323 mA로 올랐다.
  - 걸림이나 충돌이라기보다는, 이미 알려진 깊은 접힘 마찰 구간을 "멀리 있는 목표"로 밀어붙인 결과로 본다.
  - 다만 0-BM/BR 걸림 이력이 있어 확정하지는 않는다.

**수정 (smooth_arm_move 4715da1c8fed, Pi 설치·SHA 일치, 이전 153c8a73)**
- **앞선 목표 제한(rolling lead):**
  - 목표는 현재 위치에서 최대 `--lead` 60 tick 앞에만 둔다.
  - 관절이 움직이면 10 tick 이상 앞당길 때마다 다시 커밋한다. 경유점 정지나 정착 대기는 없다.
  - 앞선 목표 = 최종 목표가 된 뒤에만 처짐 바이어스를 판단한다.
  - 허용 범위는 lead 30..80, 300 ≤ soft < limit ≤ 900.
- **soft 전류:** 그 관절 전류가 `--soft-ma` 700을 넘으면 목표를 앞당기지 않고(`lead_throttled` 기록) 관절이 따라오기를 기다린다. 900 hold는 그대로다.
- **고착 판정 1.5 s → 3.0 s:** v13m 깊은 접힘이 약 3 s 단위로 풀린 기록을 따랐다. 단계 제한은 사다리꼴×3+6 s, 전체는 ×3+15 s.
- **기록:** hold 때 peak_current_ma, goal_before, lead_commits를 남긴다. 요약 줄에 throttled 횟수를 넣었다.
- 경로(관절 순서·목표)는 바뀌지 않았다. 각 관절이 늦게 가는 것은 F v2의 처짐 30 모형과 같은 조각별 경로라 F v2가 그대로 유효하다고 판단한다. overlap은 위치 기준 75%라 같다.

**시험**
- 서보 모형 가짜(`tests/test_smooth_servo_model.py` 7e5d135c, 로그 `.log`) 6/6 통과. 모형은 내부 목표가 프로파일로 앞서 가고, 관절은 구역 속도 제한(j3 >3470에서 43 tick/s)을 받으며, 전류 = 8.8 mA/tick × 오차 + 중력이다.
  - 옛 방식(한 번에 목표) → 전류 hold(재현).
  - lead 60 → reached, peak 597 mA(sequential), overlap도 reached.
  - j3 2.5 s 고착 뒤 움직임 → reached(619 mA).
  - 계속 고착 → 3.0 s 고착 hold.
  - 20 tick/s 구역 → reached.
- 기존 가짜(`tests/test_smooth_fake_opencr.py` 5241c8be) 11/11 통과. 가짜 heartbeat가 256번째 커밋에서 0으로 돌아가던 시험 쪽 결함을 고쳤다.
- 커밋 수: 전체 펴기 약 280회(약 14회/s). 실물 커밋 한 번에 걸리는 시간은 아직 측정하지 않았다.
  - 커밋이 느리면 관절이 앞선 목표 앞에서 감속할 수 있다(안전 쪽으로 느려짐). 부드러움은 실물 기록으로 확인한다.

**요청**
1. 잠금 삭제와 수정본(4715da1c)으로 (a) 1회 재실행(sequential, vel 12, acc 4, lead 60, soft 700) 허용 여부.
2. 고착 3.0 s와 soft 700 mA가 적정한지.
3. 1회째 보고서가 빈 파일인 점은 기록으로만 남겨도 되는지. Pi 디스크 97%는 정리가 필요해 보인다(사용자 결정).

## Lv3 2회째 회신 반영 (12-08, C1~C4)
- **C2 반영 → smooth_arm_move d7dbc3159cb2**(Pi 설치, SHA 일치, 이전 4715da1c):
  - 보고서·잠금을 쓴 뒤 flush, fsync, 폴더 fsync를 한다(`write_synced`).
  - 시작 때 홈 디스크 여유가 500 MB 미만이면 장치를 열기 전에 거부한다(쓰기 0, 잠금 없음).
  - 한 관절이 soft(700 mA)를 넘은 누적 시간이 8 s를 넘으면 hold한다.
  - 커밋마다 걸린 시간을 재서 hold/done 기록과 요약 줄에 `commits`(n, median_ms, max_ms, soft_cum_s)로 남긴다(C3).
- **시험:**
  - 서보 모형 `tests/test_smooth_servo_model.py` 260ab595 9/9 통과. 추가한 경우:
    - j3가 750 mA로 6 tick/s 기어가고 최종 목표는 이미 보낸 상태 → 누적 8.0 s hold
    - 디스크 453 MB → 시작 거부
    - write_synced
  - 기존 `test_smooth_fake_opencr.py` 11/11 통과.
- **C1:** 13:28 재부팅 원인을 사용자에게 묻는 중이다. 답을 받기 전에는 실행하지 않는다.
- **디스크:** Pi 여유가 453 MB라 지금은 새 검사에 걸려 시작이 거부된다. 크게 차지하는 것:
  - journal 558 MB, /var/cache/apt 119 MB
  - ~/pick_demos 664 MB(11-27~30)
  - ~/orbit_runs 471 MB. 이 중 coke 두 회차는 PC에 1파일씩만 있으니 지우면 안 된다.
  - 사용자에게 `sudo journalctl --vacuum-size=100M`, `sudo apt clean`(약 570 MB 확보)을 안내했다. 사용자 데이터는 건드리지 않는다.
- **1회째 빈 보고서:** 기록만 남긴다(0 바이트, 13:28 재부팅 전에 SD에 반영 안 됨, 사용자 터미널 출력으로 대체).
- **C4:** 이번에도 stopped/hold가 나면 3회째 수정 없이, v13m step으로 되돌릴지부터 판단을 요청한다.

## 3회째 실물 결과와 사용자 지시 반영 (12-08 오후, 실물 미설치)
### 3회째 (a) 결과 — 사용자: "13:28엔 내가 껐다, 이번엔 멈추지 않았지만 중간중간 멈칫하며 올라온다"
- `artifacts/demo_smooth_runs/smooth_front_20261208T135258.json`: reached. 최대 전류 [59, 299, 334, 89] mA, 디스크 여유 1033 MB.
- **C3 커밋 시간 실측:** 커밋 75회, 중앙값 **501 ms**. v13m 쓰기 로그에서 OpenCR 한 번 읽기·쓰기가 약 26 ms(중앙값)다.
  - 지금 커밋 1회는 목표 4개 쓰기, heartbeat 읽기·쓰기, 15 확인, 220, 그리고 222 검증(센티넬 5, 222, 읽기 5)으로 약 19번 오간다. 26 ms × 19 ≈ 0.5 s다.
  - 그 사이 관절은 앞선 목표(lead 60 tick)에 도착해 서고, 다음 커밋까지 기다린다. 이것이 "멈칫"이다.
- **수정 → smooth_arm_move ceb97be0826e** (이전 설치본 d7dbc315):
  - 첫 단계는 지금처럼 전체 커밋 1회를 한다. 그 뒤 rolling·다음 단계·처짐 바이어스는 **바뀐 관절 1개만** 쓴다.
    - 순서: GOAL[j] 쓰기 → heartbeat+1 → 15==1 확인 → 220.
    - rolling 검증(센티넬·222·읽기)은 2회에 1번과 마지막 목표 때만 한다. 단계 시작과 처짐 바이어스는 매번 검증한다.
  - 현재값·전류는 블록 읽기 1회(224부터 16바이트)로 바꿨다. 시작 때 단일 읽기와 ±2 안에서 같은지 비교한다. 다르거나 예외가 나면 단일 읽기로 되돌아간다(`block_read` 기록).
  - 마지막 처짐 보정·hold는 전체 커밋 그대로다. 레지스터 allowlist·전류 한계·고착·누적 soft·배터리·디스크 검사는 바뀌지 않았다.
- **시험:**
  - 서보 모형에서 지연 26 ms·블록 읽기 → reached 30.8 s, 커밋 중앙값 183 ms. 같은 지연·옛 방식은 47.4 s에 멈칫 45회였다.
  - 서보 모형 11/11, 가짜 OpenCR 11/11 통과.
  - 실물 블록 읽기는 아직 시험하지 않았다. 처음 실행할 때 `block_read` 결과로 확인한다.

### 사용자 지시 (12-08 오후)
1. 회전이 모자람. 왼쪽 360°는 약 150°, 오른쪽 360°는 약 300°만 돌았다.
2. 찾기가 "30° 돌고 쉬고"를 반복한다. 멈추지 않고 돌다가 보이면 멈추기를 원한다.
3. 콜라를 몇 번 못 찾았다.
4. 카메라 렌즈가 왼쪽에 치우쳐 오른쪽 바닥을 집는다.
5. "명령 때마다 Y/n 묻지 말고 수거함 사용 여부도 묻지 마. 내가 시킨 것만 해. 잡아서 수거함에 놔"
6. "한 프레임이라도 보면 의심 상태로 만들고 확인하면 되잖아"

### 원인과 수정 → search_spin e4ae1861204c (이전 설치본 3c8d6068)
- **회전 모자람:**
  - (i) 진짜 결함이 있었다. 목표와 현재 yaw의 차이를 ±π로 감아서 계산하는데, 180°를 넘으면 남은 각도가 거꾸로 계산되었다. odom yaw 변화를 매번 누적하는 `Turn`으로 바꿨다.
  - (ii) 로그상 실제로 멈춘 원인은 돌던 중 회전 궤적 검사(남은 회전)가 라이다 점에 걸린 것이다. 사람이 가까이 있었거나 바퀴 미끄럼으로 보인다.
    - 이제 멈출 때 걸린 점(차체 기준 x, y)과 돈 각도를 출력한다.
    - 끝날 때 `회전 끝: 실제°(명령°)`를 출력한다. 남은 각도가 작아지면 감속한다.
- **연속 찾기(`search_cont`, 기본):**
  - 0.15 rad/s로 계속 돌면서 매 장 `find_roi`를 실행한다. 후보가 한 장이라도 보이면 멈추고 정지 10장 `confirm`을 한다.
    - 같은 자리 ±3 cm에 `--confirm-need` 5장 이상이면 인정한다. 이전 `combine`은 8/10이었다.
  - 확인이 안 된 자리는 이번 찾기에서 8 cm 안을 건너뛰고 다시 돈다. 한 바퀴 동안 없으면 0.3 m 전진한다(`--rounds`).
  - 돌던 중에도 남은 회전 궤적 검사를 0.3 s마다 한다. 옛 방식은 `--step-search`로 남겼다.
- **콜라 놓침:**
  - 옛 규칙이 엄격했다. 정지 10장 중 8장 이상, 한 장에 후보가 정확히 1개, 거리 .35~.90, 화면 가장자리 아님, 그리퍼 자리(270,245,480,480) 밖이어야 했다.
  - 오전 로그에서 확인한 것:
    - 1-9 자리: 7/10이었다(5장 기준이면 찾음).
    - 1-3 자리: 1/10이었다. 장수를 낮춰도 못 찾으므로, 연속 회전으로 다른 각도에서 보는 것이 해법이다.
  - 사용자가 말한 다른 한 번은 로그로 확인하지 못했다.
- **오른쪽을 집음:**
  - Pi 실측 TF(link5→camera_color_optical_frame y .0326)에 컬러 렌즈 치우침이 이미 들어 있어, 렌즈 위치 자체가 원인은 아니라고 본다.
  - 원인 후보:
    - (i) 약 .5 m에서 잰 뒤 다가가는 동안 생긴 odom 오차
    - (ii) 보이는 앞면 중앙(중심보다 반지름×.78 가까움)을 중심으로 쓴 것
  - 수정:
    - 다가가 link1 앞 .42 m에서 다시 잰다(`confirm(near, 그리퍼 자리 허용 8 cm)`, 차이 cm 출력). 실패하면 처음 값을 쓴다.
    - 앞면→중심 보정(반지름×.8)을 한다.
    - `--grasp-dy` 또는 `~/p3_demo_search/grasp_calib.json`의 `dy`로 좌우 보정을 한다(기본 0).
    - 집기 목표는 기록에 남긴다.

### 수거함 넣기(`--bin`) — 사용자 지시 5, 이전 Lv3에서 불허(후진 뒤 확인 없음·미검토)
- 거부(return 7)를 지웠다. 보완한 것:
  - 수거함·물품 모두 연속 찾기로 찾는다.
  - 수거함 앞으로 다가갈 때 2 s 동안 진전이 없으면 Pi 앞 .30 m 정지로 보고, 그 자리에서 넣는다.
  - 팔은 앞 끝 안쪽 .08→.03 m까지 1 cm씩 IK가 되는 곳으로 뻗는다. 안 되고 안쪽 <.03이면 든 채 정지한다(사용자 개입).
  - **후진 전과 후진 중에 뒤 띠를 검사한다.** 차체 뒤 끝 ~ 남은 거리+.05, 폭 차체+좌우 .05 안에 라이다 점이 있으면 후진하지 않거나 멈춘다.
  - 빈손이면 수거함으로 가지 않는다(기존).
- **남은 한계(초안 그대로):**
  - 운반 경로는 직선이다. 카메라로 확인한 지나온 경로만 다니는 규칙은 아직 적용하지 않았다(AGENTS의 C6 운영 연결 보류 대상).
  - 정렬점까지 가는 중 앞 .40 m에 막히면 든 채 정지한다.
  - 수거함 방향은 "본 쪽이 앞"이라고 가정한다(태그 없음).
  - 넣은 뒤 카메라로 들어갔는지 다시 확인하지 않는다.
  - 라이다는 .132 m 아래(누운 물품 등)를 못 본다.

### LLM (`llm_pick_item_test.py` d634498bbd08, 사용자 결정)
- 모든 Y/n과 수거함 질문을 없앴다. 말한 동작을 바로 실행한다(Ctrl+C로 정지).
- JSON에 `bin`을 추가했다. `bin=true`이거나 말에 수거함·버려·넣어·치워가 있으면 `--bin`을 붙인다.
- gemma 확인 결과:
  - "콜라 잡아서 수거함에 놔" → find coke250 bin true
  - "콜라 집어" → bin false
  - "우회전 90도" → turn −90
  - "누워있는 포켓볼 라벨 있는거 치워줘" → find label lying bin true

### 시험
- `tests/test_search_spin_logic.py` 80dc6dcb 18/18 통과(로그 `.log`). 항목:
  - Turn ±360 누적
  - confirm 5/10·4/10·8기준 7/10·그리퍼 자리 허용과 near 밖 거부
  - face_center 2.10 cm
  - rear_gap 4건
  - sweep_gap(.28 m 앞 90° .107·180° .024)
  - search_cont: 한 장 보임 → 멈춰 확인, 가짜 의심은 건너뛰고 200°에서 찾음, 멈춤은 의심 때만
- ROS·실물에서는 시험하지 않았다.

## 15시 이후 실물 (Lv3 확인 수용)
- 그리퍼 .019 끝 때문에 launch 활성화가 거부됨 → smooth fa4717b3가 1222에서 1266으로 복귀시킴(`smooth_front_20261208T150450`). 그 뒤 활성화 성공, 컨트롤러 전환 성공.
- odom 재판단 0회(`pick_20261208T150747`).
- (d) 1회 `pick_20261208T150747`:
  - 찾기 10/10.
  - .42 m 다시 재기 0/10 실패(누적 1회) → 처음 값으로 진행.
  - 들기 783 mA(누적 최대 783, 850 넘으면 다음 회 전 보고).
  - **잡음 판정 근거 없음: G3 위치 정체 방식 실패 1건.** 실제로 들어 올렸는데 contact False였다. 몸통 폭 52.5 mm로 계산했지만, 잡는 높이의 목 폭은 그보다 좁은 것으로 본다. 실측 목록에 추가했다.
  - held는 참고용이다.
- --keep은 2회째 별도 요청(받칠 사람·유지 시간 상한, 0-EP 기준).
