# DEMO-FRONT-SMOOTH-01 검토 요청 (12-08, 「Demo_owner_contract.py 중간 시연」 세션 → 「Lv3 검토」)

## 배경
- 12-07 밤 중간 보고 시연 뒤 사용자 지시로 만든 **시연용 초안**. 사용자 12-08 지시:
  1. 과제에서는 팔이 정면을 봐야 한다. 기존 `unfold_only.sh`(촬영 B 왼쪽)는 `unfold_only_capture`로 두고, `unfold_only`는 정면 자세로 바꾼다.
  2. 두 펴기 모두 더 빨리 준비되고, 관절이 이동한 뒤 멈칫하는 시간이 없어야 하며, 부드럽게 움직여야 한다.
  3. "우회전 90도" 같은 회전·직진을 실제로 할 수 있어야 한다. 지금은 LLM이 말로만 대답한다.
  4. 0.28 m 안에 물체가 있어도 제자리 회전에 부딪힐 것이 없으면 돌 수 있어야 한다.
  5. 실물 실행 전에 「Lv3 검토」의 검토를 받는다.
- 12-08 오전 실물 로그 (터미널):
  - 콜라: 처음 3번 본 화면에는 없었고, 90° 돈 뒤 찾음. 이어서 접근이 link1 앞 .335 m에서 멈춤 → 그 자리 높이 −.055에서 R6 IK 실패(누운 물품은 약 .32 m까지만 닿음) → 팔은 움직이지 않음.
    - 멈춘 원인 추정: Pi `pi_exec_cont`는 앞 라이다가 .30 m 미만이면 전진을 막는다. idle 로그에도 front=.28이 찍혀 있었다. 접근 코드는 앞 .25 m에서 멈추게 되어 있어 Pi에 막힌 걸 몰랐고, 40 s 시간 초과로 끝난 것으로 보임.
  - "90도 우회전"을 말했더니 LLM이 콜라를 다시 골라 찾기를 시작함. 높이 23 cm 덩어리(콜라 아님)를 찾은 뒤, `scan_min .28 < .40`이라 회전을 거부함.
  - ros2_control write가 매 주기 약 130 ms(overrun, 50 Hz 목표, v2t 응답 대기 150 ms 영향으로 보임). launch 중 JTC 팔 명령은 실제로 약 6.5 Hz로 갱신됨. **이번 변경에서 손대지 않음.**

## 변경 (PC 원본 `lessons/13-react/demo_nav_pick_test_20261207/`, Pi에 설치함 — 파일만, 구동 0)
| 파일 | SHA256 앞 12 | 내용 |
|---|---|---|
| `pi/smooth_arm_move.py` | eea3b61d1a5d | 새 펴기 도구. OpenCR 직접 제어(bringup 꺼진 상태, `idle_robot`·serial users·flock, reviewed SDK). 쓰는 레지스터는 v13m `Bus` allowlist 그대로이고 토크·바퀴·그리퍼 커밋은 쓰지 않음. 상세는 아래. |
| `pi/unfold_only.sh` | ac9c8bb750e0 | `smooth_arm_move.py --to front`. Pi `~/p3_capture_runtime_v13l/unfold_only.sh`를 이것으로 교체. 원본은 `unfold_only_v13m.sh`로 보관(내용 확인함). |
| `pi/unfold_only_capture.sh` | d20a1dc36b37 | `--to capture` (B 왼쪽) |
| `pi/make_demo_launch.py` | 468b508148fc | Pi에서 `pi_pick_demo.launch.py`·`demo_bringup/`·`start_pick_demo.sh` 생성. 원본은 읽기만 함. |
| `pi/search_spin.py` | 702c2f9c9c68 | 회전 검사 교체, 물품 높이 거름, 정면/B 시작, 접근 막힘 감지, `--turn`/`--move` |
| `llm_pick_item_test.py` | 19854ba04ece | LLM JSON에 `action`(find/turn/move/none)·`deg`·`m` 추가. 모든 동작은 실행 전 Y/n 확인. |

### 1) 정면 자세 = 촬영 B와 같은 팔 모양, j1만 0
- front 논리값 `[0, -.27303, 1.10982, -.80752]`. B `[1.333, …]`의 j2~j4(B FCL·409 mA 실측 있음)를 그대로 쓴다.
- PC FK(`r6.urdf`, 논리각) 결과:
  - 카메라 높이 .277 m. 화면 아래 끝이 바닥에 닿는 곳은 차체 앞 .21 m, 화면 중앙은 .49 m, 위쪽은 수평선 너머.
  - 손끝(ee)은 base x .118, z .211로, 라이다 평면(.132)보다 위.
- 이 자세의 FCL(차체·라이다·Pi 카메라 마운트와의 거리)은 **새로 검사하지 않음**. B와 모양은 같고 j1만 정면이다.
- 펴기 경로는 v13m과 같은 관절 순서다. 다만 j1이 접힘 .659 → 0(정면)으로 회전하는데, 이 j1 회전 구간은 **검사하지 않았다**. 이때 팔은 B 모양으로 들린 상태이고, 팔꿈치 z는 약 .31이다.

### 2) 멈칫 없는 펴기 (`smooth_arm_move.py`)
- 순서: (j3가 80°보다 접혀 있으면 j3→80°) → j4 → j3 → j2 → j1. v13m `path_from_present`와 같은 순서다.
- 관절마다 목표를 **한 번만 커밋**한다. 가속·감속은 서보 프로파일(vel 16 ≈ 22°/s, acc 4)이 한다. v13m은 vel 8, acc 3.
  - 속도 기반 모드 근거: v13m 실물 로그에서 vel 8일 때 breakaway 20 tick/.234 s였다. 시간 기반이었다면 55 tick 경유점이 즉시 점프했을 것이다.
- 앞 관절이 75% 갔거나 40 tick 남으면 다음 관절 목표를 바로 커밋한다. 경유점·정착 대기·dwell·4 tick 보상은 모두 없앴다.
- 처짐 보정은 마지막에 1회만 한다. 8 tick 넘게 모자란 관절만, 최대 30 tick.
- 그 자리 hold(현재값을 목표로 커밋, 토크 유지) 후 종료 2가 되는 조건:
  - 전류 > 900 mA
  - 움직일 관절이 목표까지 30 tick 넘게 남았는데 1.5 s 동안 2 tick 미만으로 변함
  - 속도가 예상의 2.5배 초과(시간 기반 모드 대비)
  - 통신 오류(이 경우 쓰기 중단)
  - Ctrl+C
- 시작 검사:
  - debug 0, 연결 1, 토크 AND 1, heartbeat 연결 플래그 0
  - held goal과 present 차이 ≤ 60 tick
  - 이미 목표 자세면 아무 커밋도 하지 않음
- **영수증·state 잠금·운영자 토큰 없음**(시연 지시). 보고서는 `~/p3_demo_search/reports/smooth_*.json`.
- 가짜 OpenCR 모형 시험:
  - 접힘[2969,966,3361,1553]에서 front·capture 모두 약 5.3 s, 커밋 4회에 목표 도달.
  - j2 고착을 넣으면 2.1 s 만에 hold.
  - 실물 기준 시간은 j2 920 tick ÷ 250 tick/s 등으로 계산해 약 6 s 예상.

### 3) 집기용 launch (`make_demo_launch.py`)
- overlay v2t의 `capture_robot.launch.py`·`capture_urdf.py`를 `~/p3_demo_search/demo_bringup/`에 복사하고, `capture_urdf.py` 끝에 덮어쓰기 블록을 붙인다.
  - `LIM_CAPTURE`를 모터 raw ±2.9 rad를 논리각으로 환산한 값으로 넓힌다.
  - `require_arm_inside_limits='false'`(정면 자세에서 켤 수 있게). `keep_arm_torque_on_deactivate='true'`는 그대로.
  - `ENVELOPE_ID 'demo_pick_wide'`. SHA 상수는 그대로 둔다. `limits_sha()`의 기본 인자가 원래 목록에 묶여 있어 SHA 검사는 통과하고, `raw_limits`는 넓은 값을 쓴다.
- `pi_pick_demo.launch.py`: `enforce_command_limits=false`, bringup include를 위 복사본으로 바꿈.
- 로컬 가짜 HOME에서 시험: front·B·집기 IK 자세 모두 `raw_inside` True, 컴파일 통과.
- 실물에서 이 launch를 켠 적은 없다. 12-07에 켠 것은 B 자세·enforce false판이다.

### 4) `search_spin.py`
- 제자리 회전 검사:
  - 예전 방식은 "라이다 최소거리 ≥ .40".
  - 새 방식은 waffle 바닥 사각형(x −.205~.077, y ±.155)과 팔 점(end_effector·link5·camera_link·link4, 반지름 .04)을 0→목표각까지 3° 간격으로 돌려 본다. 라이다 점과의 최소 거리가 ≥ .03 m일 때만 돈다.
  - 처음부터 사각형 안에 있는 점은 자기 몸으로 보고 뺀다. 돌면서도 남은 각도로 계속 검사한다.
  - 합성 시험: 앞 .28 m 물체 → ±90° 허용(최소 .083 m), 180° 거부(.002 m). 앞 .20 m 물체 → 90° 거부.
- 물품 높이 거름(`--item --orientation`):
  - 이 물품 꼭대기 높이 ±.035만 후보로 둔다. 조각을 합친 뒤에도 한 번 더 확인한다.
  - 기준 높이: 콜라 세움 .133, 포켓볼 세움 .170, 초코에몽 세움 .118, 누움 .045~.053.
- 집기:
  - 정면에서 시작하면 바로 IK 자세로 간다. PC 계산상 정면→pre 관절 직선 보간에서 손은 목표 높이 이상, link1 앞 .219 이상(범퍼 앞)이다.
  - B에서 시작하면 예전처럼 두 단계로 간다.
  - 복귀는 시작 자세로 한다.
- 접근:
  - 2 s 동안 다가가지 못하면 "Pi 안전 정지로 보임"이라고 출력하고, 그 자리에서 IK를 시도한다.
  - IK 실패 시 도달 한계를 출력한다. R6 기준 서 있는 물품은 약 .37 m, 누운 물품은 약 .32 m까지 닿는다.
- 새 단독 동작:
  - `--turn DEG`: 위 회전 검사를 거친다.
  - `--move M`: 앞 라이다 ≥ M+.30일 때만 전진한다. 후진은 Pi 뒤쪽 안전 검사에 맡긴다. 거리는 −1.0~1.5 m.
- gemma 판정 확인:
  - "우회전 90도" → turn −90, "좌회전" → 90, "뒤로 돌아" → 180, "앞으로 20cm" → move .2, "콜라 집어" → find coke250
  - "초코에몽 누워있는거 잡아"(초코/말차 애매) → none(되물음)

## 판단 요청
1. **실물 실행 승인 범위.** 사용자가 직접 실행한다.
   - (a) `unfold_only.sh`로 접힘 → 정면 펴기 1회
   - (b) `start_pick_demo.sh`(넓은 한계·켤 때 범위 검사 끔)
   - (c) 대화 → `--turn`/`--move`
   - (d) 찾기·집기 1회
   - (e) `unfold_only_capture.sh`
   - 각각 허용인지, 조건이 있는지.
2. 정면 자세는 B 모양 + j1=0이다. 이것과 j1 회전 구간을 FCL 미검사로 실물에서 해도 되는지, 아니면 FCL(라이다 75/83/91 mm 포함)을 먼저 해야 하는지.
3. vel 16·acc 4, 겹침 75%를 실물 첫 회에 써도 되는지, 첫 회는 vel 12로 할지.
4. 영수증·state 잠금 없이 직접 OpenCR을 쓰는 펴기를 시연에 허용할지. v13m은 보관본 `unfold_only_v13m.sh`로 그대로 쓸 수 있다.
5. 제자리 회전 검사의 여유 .03 m와 바닥 사각형 값, 그리고 팔 점 반지름 .04가 적정한지.
6. launch 중 JTC 팔 명령이 약 6.5 Hz로 갱신되는 문제(ros2_control write 130 ms)를 집기 실물 전에 해결해야 하는지.

실물 구동은 아직 0회다. 회신 전에는 사용자에게 실행하지 말라고 안내했다.
