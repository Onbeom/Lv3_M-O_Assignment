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

## E. 12-08 정면 자세판 (Lv3 「DEMO-FRONT-SMOOTH-01」 회신 전 실행 금지)
- Pi 설치(PC): `bash ~/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207/pi/install_to_pi.sh` (12-08 설치함)
- 펴기(Pi, launch 꺼진 상태):
  - 정면(과제용): `bash ~/p3_capture_runtime_v13l/unfold_only.sh`
  - 촬영 B(원주용): `bash ~/p3_capture_runtime_v13l/unfold_only_capture.sh`
  - 예전 v13m 펴기: `bash ~/p3_capture_runtime_v13l/unfold_only_v13m.sh`
  - 첫 회를 느리게 하려면 끝에 `--vel 12`를 붙인다.
- 같은 도구로 정면 ↔ B 전환도 된다(이때는 j1만 움직임). launch는 먼저 꺼야 한다.
- 집기용 launch(Pi): `bash ~/p3_demo_search/start_pick_demo.sh`. 정면·B 어느 자세에서도 켜진다. Ctrl+C면 바퀴 OFF, 팔 토크는 유지.
- 대화(PC): `cd ~/waffle-mpx-lyrical && python3 lessons/13-react/demo_nav_pick_test_20261207/llm_pick_item_test.py`
  - "우회전 90도", "앞으로 30cm"는 Y를 치면 Pi에서 그 동작만 한다.
  - "콜라 집어"는 찾기 → 접근 → 집기 순서로 진행한다.
