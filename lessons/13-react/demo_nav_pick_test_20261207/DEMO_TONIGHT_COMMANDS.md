# 중간 보고 시연 명령 (12-07 20시, Claude 작성)

실물 집기는 이번 시연에 없다(이유: 접힌 팔→집기 자세 경로·overlay 없음, 오늘 팔 낙하 원인 미확인).
시연 A = 한 바퀴 전체(모의), 시연 B = 실물 로봇(LLM 대상 선택 → 카메라 depth로 물품 찾기 → 실물 주행).

## A. 한 바퀴 전체: 텍스트 → 실제 gemma 계획 → 실제 Nav2 → 탐색 → 접근 → 집기 시도 (모의 차체, RViz)
터미널 PC-1:
```bash
cd ~/waffle-mpx-lyrical && source tools/lyrical_env.bash && PYTHONDONTWRITEBYTECODE=1 python3 -B lessons/13-react/demo_nav_pick_test_20261207/run_interactive_simulation_test.py --view --text '입구를 확인한 뒤 먼 쪽까지 탐색해서 초코에몽을 찾아 Nav2로 이동하고 집기를 시도해'
```
약 1분. 화면 표시: SIMULATION, 물품 위치·집기 ACK는 합성. 결과는 출력된 runs/interactive_* 폴더의 mission_result.json.

## B. 실물: LLM이 대상 고르기 → 실물 로봇이 그 물품을 카메라로 찾아 주행
터미널 PC-2 (대화형, 기억 유지. 물품이 정해지면 물어본 뒤 ssh로 Pi에서 --dry → 실제 원주를 바로 실행. Pi 터미널 2 불필요. 끝내기 q):
```bash
cd ~/waffle-mpx-lyrical && python3 lessons/13-react/demo_nav_pick_test_20261207/llm_pick_item_test.py
```
그 뒤는 오늘 쓰던 `lessons/13-react/ORBIT_V2T_COMMANDS.md` 1~5단계 그대로(펴기 → 감시 → launch → 출력된 명령 `--dry` → `--dry` 빼고 실제 1회).

## C. 실물 집기 (12-07 20:5x 추가, 실물 미시험)
Pi 터미널 1: 펴기(B) → **집기용 launch**(촬영 launch 대신, 팔 명령 범위 제한만 끔. 켤 때 팔이 B여야 함)
```bash
bash ~/p3_capture_runtime_v13l/unfold_only.sh
bash ~/p3_demo_search/start_pick_demo.sh
```
PC 터미널 1: 대화 → 물품 정해지면 엔터 → Pi `~/p3_demo_search/search_spin.py --pick`
(찾기 → 정면 회전 → 물품이 link1 앞 .30 m까지 odom 접근 → 팔 B에서 팔뚝 펴기 → 정면 → 열기 → 물품 위 → 내리기 → 닫기 → 들기 3초 → 내려놓기 → B 복귀).
```bash
cd ~/waffle-mpx-lyrical && python3 lessons/13-react/demo_nav_pick_test_20261207/llm_pick_item_test.py
```
팔 명령은 /arm_controller/joint_trajectory 직접(pi_arm_exec R6 gate 우회). 관절 오차 >.15~.25 rad면 그 자리 hold·중단. Ctrl+C는 바퀴만 즉시 정지, 진행 중 팔 동작은 그 목표까지 감.

## D. 다시 돌리는 순서 (12-08 정리, 실물 미검증 초안)
0. 배터리 충전 확인, 로봇을 빈 평지에, 팔은 접힘 그대로. Pi 켜기.
1. Pi 켠 뒤 처음 1번만, 또는 search_spin.py를 고친 뒤.
**PC 터미널에서 실행한다(Pi 아님).** 이 스크립트가 ssh·scp로 Pi에 복사까지 한다. 따로 복사 명령은 없다.
Pi 주소는 부팅마다 바뀔 수 있다. 먼저 이름으로 시도한다:
```bash
P3_PI=pa23@pa23.local bash ~/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207/pi/install_to_pi.sh
```
"Could not resolve hostname"이 나오면 Pi 화면에서 `hostname -I`로 주소를 보고, 그 주소로 바꿔 다시 실행한다(예: `P3_PI=pa23@10.2.150.147`).
끝에 `Pi 설치 완료: pi_pick_demo.launch.py search_spin.py start_pick_demo.sh`가 나오면 성공이다.
2. Pi 터미널 1 (`ssh pa23@pa23.local`, 안 되면 위에서 확인한 주소): 펴기(B) → 성공 확인 뒤 집기용 launch (켜 둔 채로 둠)
```bash
bash ~/p3_capture_runtime_v13l/unfold_only.sh
```
```bash
bash ~/p3_demo_search/start_pick_demo.sh
```
3. PC 터미널 1 (`P3_PI`는 1번에서 된 주소와 같게): 대화 → 물품 정해지면 "수거함에 넣기까지?" y(수거함)/엔터(집기만) → "실행할까요?" 엔터 → ssh로 Pi에서 자동 실행
```bash
cd ~/waffle-mpx-lyrical && P3_PI=pa23@pa23.local python3 lessons/13-react/demo_nav_pick_test_20261207/llm_pick_item_test.py
```
4. 멈추기: PC 터미널 Ctrl+C(바퀴 즉시 정지, 팔은 진행 중 목표까지 감). 끝내기: 대화 q → Pi 터미널 1 Ctrl+C(팔 토크 꺼짐 → 팔 받치고).

## E. 12-08 정면 자세판 (Lv3 「DEMO-FRONT-SMOOTH-01」 조건부 승인, 사용자가 실행)
순서는 **(a) → (e) → (b) → (c) → (d)**. 앞 단계가 reached/정상이고 보고서를 확인한 뒤에만 다음 단계로 간다.
stopped/hold/Abort가 한 번이라도 나면 그 자리에서 멈추고, 보고서를 Lv3에 보낸 뒤 판단을 받는다.
`~/p3_demo_search/reports/SMOOTH_STOPPED.lock`은 Lv3 판단 뒤에 사람이 지운다.

- **12-08 16시 판(Lv3 2회째 승인, Pi 설치·SHA 확인 끝): search `0c3122e99246`, make_demo_launch `1af8c30e01de`**
  - 집기는 들어 올린 채 멈춘다.
    - 그 터미널에서 엔터를 치면 그 자리에 내려놓는다.
    - 60 s(팔 전류를 못 받으면 20 s)가 지나거나 팔 전류가 850 mA를 넘으면 자동으로 내려놓는다.
    - 들고 있는 동안 팔 아래를 받친다.
    - "드라이버 응답 없음"이 크게 뜨면 내려놓지 않고 끝난다. 그때는 팔을 받치고 launch를 확인한다.
  - 사진: launch를 켤 때마다 `~/p3_demo_search/photos/launch_<시각>`/에 `<물품><동작>_YYMMDDHHMM`(.jpg·_depth.png·.json)으로 저장한다.
  - launch를 끈 뒤 PC에서 `bash ~/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207/pi/pull_photos.sh`를 실행한다. 내용이 같은지 확인한 폴더만 Pi에서 지운다.
  - 수거함(--bin)은 계속 보류다(수거함 자세 오차 ≤±1 cm 근거가 생기면 재개).
- **12-08 15시 반 수정판(Lv3 승인, Pi 설치·SHA 확인 끝): smooth `fa4717b31b7a`, search `f70b2e5c780d`**
  - launch를 켰는데 바퀴가 안 움직이고 "subscriber is inactive"가 나오면, 그리퍼가 열림 한계 .019 끝이라 활성화가 거부된 것이다.
    1. launch를 끈다.
    2. `bash ~/p3_capture_runtime_v13l/unfold_only.sh`를 1회 실행한다. 그리퍼만 .018로 조금 닫히고, 정면이면 팔은 커밋 0이다.
    3. `bash ~/p3_demo_search/start_pick_demo.sh`
  - 이제 집기의 열기·놓기는 .018까지만 한다.
  - odom 끊김 판정은 0.3 s 더 받아 본 뒤에 한다.
- **12-08 15시 판(Lv3 3회째 후속 승인 1·2·4, --bin 보류) — Pi 설치·SHA 확인 끝:**
  - Pi SHA: `smooth_arm_move.py` 앞자리 `ceb97be0826e`, `search_spin.py` 앞자리 `210740da34ce`
  - 바뀐 점:
    - 펴기는 관절 하나씩 보내 멈칫이 줄어야 한다.
    - 찾기는 계속 돌다가 보이면 멈춰 확인한다(10장 중 5장).
    - 회전 누적 결함을 고쳤다. 멈추면 걸린 점을 출력한다.
    - 집기 전에 .42 m에서 한 번 더 잰다.
    - 대화는 Y/n 없이 바로 실행한다(Ctrl+C로 정지).
  - **수거함(--bin)은 아직 보류다.** 대화에서 "수거함에 놔"라고 하면 Pi가 종료 7로 거부한다.
  - 순서:
    1. (a) Pi: `bash ~/p3_capture_runtime_v13l/unfold_only.sh` → 끝 `요약:` 줄과 멈칫이 남았는지(눈) 알려 준다. 보고서의 `block_read`·`commits`는 Claude가 가져와 본다.
    2. (b) Pi: `bash ~/p3_demo_search/start_pick_demo.sh`
    3. (c)(d) PC: `cd ~/waffle-mpx-lyrical && python3 lessons/13-react/demo_nav_pick_test_20261207/llm_pick_item_test.py` → "왼쪽으로 360도 돌아", "세워진 콜라 집어"
  - 좌우로 빗나가면 몇 cm인지 알려 준다. Claude가 `~/p3_demo_search/grasp_calib.json`에 `{"dy": ...}`를 쓴다(+는 왼쪽).
- **12-08 (a) 1회째 정지 뒤 재실행 순서(Lv3 조건부 승인):**
  1. PC: `bash ~/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207/pi/install_to_pi.sh` (주소가 바뀌었으면 앞에 `P3_PI=pa23@<IP>`)
  2. Pi: `sha256sum ~/p3_demo_search/smooth_arm_move.py` → 앞자리 `153c8a73c5e7`인지 확인
  3. PC: 실패 보고서 가져오기 `mkdir -p ~/waffle-mpx-lyrical/artifacts/demo_smooth_runs && scp pa23@pa23.local:p3_demo_search/reports/smooth_front_20261208T112027.json ~/waffle-mpx-lyrical/artifacts/demo_smooth_runs/`
  4. Pi: `rm ~/p3_demo_search/reports/SMOOTH_STOPPED.lock`
  5. Pi: `bash ~/p3_capture_runtime_v13l/unfold_only.sh` 1회(sequential, vel 12). 또 멈추면 그대로 두고 보고.
  - 끝에 나오는 `요약:` 줄(battery_raw, sag_bias, peak_current, end_err)을 알려 준다.
- (a) 정면 펴기(Pi, launch 꺼진 상태): `bash ~/p3_capture_runtime_v13l/unfold_only.sh`
  - 기본값이 sequential·vel 12·acc 4다. 배터리 전압은 묻지 않고 OpenCR에서 직접 읽는다(12-08 사용자 결정).
    - 시작할 때 값이 9.0~13.0 V 밖(읽기 불가)이거나 12.0 V 미만이면 아무것도 움직이지 않고 거부한다(잠금 없음).
    - 움직이는 중에는 0.5 s마다 읽어서 11.5 V 미만이면 그 자리에서 멈춘다.
  - 2회째부터 `--mode overlap` 허용. 조건: 1회째가 reached이고 최대 전류 ≤700 mA, 끝 오차 ≤12 tick.
  - vel 16은 불허(별도 요청 필요).
- (e) 촬영 B 펴기·전환: `bash ~/p3_capture_runtime_v13l/unfold_only_capture.sh`
  - 정면 ↔ B 전환은 j1만 움직인다.
  - 다시 정면으로 돌아갈 때는 (a) 명령을 쓴다.
- 예전 v13m 펴기(수동 대체): `bash ~/p3_capture_runtime_v13l/unfold_only_v13m.sh`
- (b) 집기용 launch(Pi): `bash ~/p3_demo_search/start_pick_demo.sh`
  - 정면·B 자세에서만 켜진다. 접힌 자세에서는 거부된다.
  - Ctrl+C를 누르면 바퀴는 OFF, 팔 토크는 유지된다.
- (c)·(d)는 (b)가 켜진 상태에서만 한다. 대화(PC): `cd ~/waffle-mpx-lyrical && python3 lessons/13-react/demo_nav_pick_test_20261207/llm_pick_item_test.py`
  - (c) "우회전 90도", "앞으로 30cm" → Y를 치면 Pi에서 그 동작만 한다. 회전할 때 .132 m 아래 물체는 눈으로 확인한다.
  - (d) 세운 물품 집기 1회(예: "세워진 콜라 집어"). 조건:
    - 전압은 (b) 전 마지막 펴기 보고서의 OpenCR 값(≥12.0 V)으로 대신한다. launch 중에는 읽을 수 없다.
    - (a)~(c) 동안 hold와 OpenCR 통신 오류가 0이어야 한다.
    - 사람이 팔 아래를 받칠 준비를 하고 Ctrl+C를 대기한다.
    - 첫 회는 `--keep` 없이 한다.
    - (d) 실행 중 전압 감시는 없다(launch가 OpenCR 포트를 씀).
    - 2회째는 1회째 결과를 보고한 뒤 Lv3가 판단한다.
- 결과 보고에 넣을 것:
  - 보고서 경로: `~/p3_demo_search/reports/smooth_*.json`, `pick_*.json`
  - 최대 전류, 끝 오차, write 주기, OpenCR 전압(시작·최저)
  - (d)의 "잡음" 판정은 위치 정체만으로 한 것이라 근거가 약하다는 점
