# 실물 원주 촬영 계획·명령 (2026-12-04, Claude) — L3-11까지 반영, 단계 1 승인·단계 2 영수증 대기

## 준비 상태 요약 (사용자에게 "모두 준비됨"을 알리기 전 확인표)

| 단계 | 상태 |
|---|---|
| 1. 전원·verify | 준비됨 |
| 2. v13c 묶음 복사 | **Pi 복사 대상은 v13c 하나뿐**(`artifacts/pi_capture_release_v13c`, 영수증 설치·bound, Lv3 L3-11 승인). v13·v13b는 철회(`artifacts/pi_capture_release_v13*.WITHDRAWN.md`, Pi 복사 금지). Pi 복사는 "로봇 사용 가능" 뒤. **`pi_capture.launch.py`는 Pi overlay 빌드(P0~P4) 전에는 쓸 수 없음** |
| 3. 접힘 → 촬영 자세 (`r6_capture_move.py --kind unfold`) / 세션 끝 접기 (`--kind fold`) | 단계 1 영수증(unfold1/fold1, ≤900mA) v13c에 설치, Lv3 L3-11 승인. 실행은 overlay P4 보고·v13c 복사 뒤 |
| 4~5. 카메라·원주 (bringup 필요) | 촬영용 격리 overlay `artifacts/r6_capture_overlay_v1` 로컬 빌드·pty 시험 완료. Pi 빌드(P0~P4)는 L3-04 (ii) 조건부 승인, "로봇 사용 가능" 뒤. **원주 실행은 단계 1 결과 보고 뒤 단계 2 영수증 필요(아직 없음)** |
| 4. `make_capture_profile.py` (측정 measure / 생성 build) | C1~C3 반영, L3-07 승인, v13c에 포함. 실행은 단계 2 영수증 뒤 |
| 6. QC | 준비됨 (key_view 검사 포함) |


로봇은 지금 쓸 수 없다. 사용자가 "로봇 사용 가능"이라고 알려 주면 아래 순서로 진행한다.
**[준비됨]** 명령은 지금 파일로 존재한다. **[제작 중]** 명령은 로봇 없이 만들고 시험 중이며, Lv3 승인 뒤에 확정한다.
각 단계는 성공을 확인한 뒤 다음 단계로 간다. 한꺼번에 붙여 넣지 않는다.

## 촬영 구성 (사용자 결정 12-04)

- 대상 **5종 × 세움/눕힘 = 10회** (사용자 확정 12-04). `--product` / `--item` 이름:
  | 실물 | --product | --item | 실측(사용자) |
  |---|---|---|---|
  | 코카콜라 오리지널 250ml 캔 | can | `coke250` | 높이 13.3 cm, 지름 5.25 cm, 원기둥 |
  | 포켓몬 몬스터볼 소다맛 220ml, 비닐 라벨 있음 | pet | `pokeball_soda220_label` | 높이 17.0 cm(뚜껑 포함, 위 포켓볼 장식 제외), 폭 5.28 cm, 5각 기둥, 뚜껑 지름 2.3 cm |
  | 같은 병, 라벨 벗긴 반투명 | pet | `pokeball_soda220_nolabel` | 같음 |
  | 남양 초코에몽 190ml (초코) | pack | `chocoemong190_choco` | 11.8 × 5.0 × 3.7 cm 직육면체 |
  | 남양 말차에몽 190ml (녹차/말차) | pack | `chocoemong190_matcha` | 같음 |
- 저장 방식(사용자가 Claude 추천에 맡김): **5 Hz 연속 저장 + 12°마다 대표 시점 30장 표시.** 움직이는 동안 0.2초마다 RGB(PNG)·깊이(mm PNG)·관절·TF·ROI를 저장한다(기존 동작, 바퀴당 약 400~600장). 원주 진행각이 12° 경계를 지날 때 처음 저장된 프레임에 `key_view: 0~29`를 붙인다(`--key-views 30`, 제작 중). 이유: 실물 기반 합성(외관·형상 복원)에는 촘촘한 시점이 유리하다. 사람 주석과 QC는 대표 30장으로 가볍게 한다. 용량은 회차당 약 0.4~0.5 GB, 10회에 약 5 GB로 예상되며 Pi 여유 공간은 시작 전에 확인한다.
- 미로 밖 평지에서 한 번에 제품 하나만 둔다. 시작할 때 실제 depth 거리를 유지하고(반경 0.8m 고정 아님), 속도는 0.04 m/s · 0.15 rad/s 이하.
- 대상은 무작위로 찌그러질 수 있다. 이 실물 원주 자료를 바탕으로 외관·찌그러짐을 반영한 합성 자료를 만들고, VLM 대상 판단과 VLA 집기 학습에 쓴다. 같은 회차의 프레임과 파생 합성은 한 split에 둔다.

## 1. 전원 투입과 상태 확인 [준비됨]

⚠ 후보 펌웨어 기준으로 **전원을 켜면 팔 5개 모터가 자동으로 토크 ON**이 된다(F1). 지금은 접힌 받침 자세 그대로 굳는 것이 정상이다. 켤 때 손을 떼고 지켜보고, 이상하게 움직이면 전원 스위치를 끈다.

```bash
# Pi 터미널 (ssh pa23@pa23.local)
df -h ~
source ~/waffle-mpx-lyrical/install/setup.bash
cd ~/p3_capture_release_v12_20261203
python3 -B r6_pose_operator.py verify
```

- `df -h ~`로 Pi 여유 공간을 확인한다. 10회 촬영에 약 5 GB와 여유분이 필요하다.
- **따로 snapshot을 하지 않는다.** 3단계 `r6_capture_move.py execute`가 시작할 때 현재 관절·토크·goal을 직접 1회 읽는다. 계획(read6 기준)과 2°(23 tick) 넘게 다르면 아무것도 쓰지 않고 멈춘다. 그때만 snapshot 1회 → PC에서 다시 계획한다.
- 토크 플래그 1은 5개 모터 AND, 즉 "모두 ON"이라는 뜻이다. 0은 "모두 ON은 아님 또는 통신 실패"다. 0이면 이동 도구는 시작하지 않는다.
- release(토크 OFF)는 하지 않는다. 접힌 자세에서 토크 ON을 유지한다.

## 2. 새 실행 묶음 v13c 복사 [PC 로컬 완료, 영수증 설치·bound]

v13 = v12 + 촬영 전용 관절 범위 + `r6_capture_move.py` + 5종·대표 30시점 원주 기록. 새 폴더에만 복사한다(홈·기존 폴더 덮어쓰기 없음).

```bash
# PC
cd ~/waffle-mpx-lyrical
ssh pa23@pa23.local 'test ! -e ~/p3_capture_release_v13c && mkdir ~/p3_capture_release_v13c'
scp artifacts/pi_capture_release_v13c/* pa23@pa23.local:~/p3_capture_release_v13c/
# Pi
cd ~/p3_capture_release_v13c && python3 -B r6_pose_operator.py verify
test ! -e ~/p3_capture_release_v13c/reports/capture_move_state.json && echo 'state 없음(정상)'
```

## 3. 접힌 자세 → 촬영 자세 (모터로 이동) [구현·가짜 펌웨어 시험 완료 / 실행은 Lv3 승인 후]

`r6_capture_move.py`가 하는 일(FW_GOAL_SYNC_AUDIT B안 v2):
- 직렬 포트를 혼자 쓴다. bringup·다른 OpenCR 프로그램이 떠 있으면 시작하지 않는다. 끝나면 포트를 닫고 종료하며, 팔은 토크 ON hold로 남는다.
- **sentinel 신선도 확인:** mailbox에 표식값을 쓴다. 220/221과 heartbeat는 쓰지 않는다. 그다음 222로 servo의 실제 goal을 읽어 |goal−present| ≤ 3 tick을 확인한다.
- **profile 먼저:** heartbeat를 바꾼 직후 500 ms 창 안에서 profile 속도·가속을 작은 값으로 쓰고, RD 트리거로 읽어 0이 아님을 확인한다. **profile이 0이면 중단한다.**
- **커밋마다 확인:** heartbeat 창 안에서 goal 커밋(220) → 222로 반영 여부를 다시 읽는다 → present가 목표 쪽으로 가는지 감시한다.
- **전류 감시:** 받침에서 떼면 중력 부하가 바뀌므로 present current(264~272)를 감시한다. 임계값을 넘으면 그 자리에서 hold한다(토크 유지, 자동 재시도 없음).
- **경유점:** 접힘(read6) → read3 근처 촬영 자세. q3 우선(받침 접촉을 푸는 방향), 그다음 q2, 마지막 q4. 모든 경유점과 1° 이하 보간점이 LIM_CAPTURE와 FCL(비인접 접촉 0) 검사를 통과해야 한다. plan은 "q3만 줄이는 구간이 link2~link4/5 접촉을 푸는지"를 FCL 보간으로 보여 준다. 실패하면 순서를 바꾸는 규칙(q2 먼저 → 다시 q3)을 적용한 결과를 함께 출력한다.
- 목표와 실제 tick 차이가 허용값을 넘거나, 통신이 불명확하면 그 자리에서 hold하고 멈춘다. 자동 재시도는 하지 않는다.

**계획(PC, 완료):** `capture_move_plan.py`가 read6 실측에서 촬영 자세(read3)까지 관절 하나씩 계획했다. 1° 표본마다 FCL(바닥 z=0 포함)을 검사하고, URDF 질량으로 **정적 중력 토크·예상 전류**(Kt 1.5 N·m/A, 질량 ×1.2, +100 mA, 상한 540 mA)를 계산한다.
- **펼치기** `artifacts/capture_limits_v1/move_plan_unfold_read6.json` SHA `46ce37a825f1a66ddf6cbec2f3eb19c493203400bf3a2b11c0a898267c0e32f3`
  - 순서: q3 95°→60°(받침에서 떼기) → q2 −121°→−47° → q3 60°→−19° → q4 39°→95° → q1. 경유점 51개.
  - 새 접촉 0, 최종 여유 18 mm, 바닥 ≥ 95 mm, 최대 예상 전류 536 mA(joint3, q2를 드는 중). 상한 540과의 여유가 작다.
  - q3를 먼저 다 펴는 순서는 joint2 891 mA로 탈락했다. q2 우선은 손목-라이다 접촉으로 탈락했다.
- **접기** `move_plan_fold_read6.json` SHA `f2e3c47295bbbbd4726d6bf995f5403e4e379cc7ba73ed1386992e54084a0ea8`. 같은 자세 열을 정확히 거꾸로 따라간다(마지막에 받침 접촉으로 다시 내려앉음). 펼치기 계획이 이 SHA를 기록하며, 접기 계획이 없으면 펼치기도 실행할 수 없다.
- 촬영 범위 LIM_CAPTURE = read3 ±10° ∩ 원래 OM-X. 모서리·변 641자세와 **내부 2.5° 격자 6,561자세** 모두 접촉 0, 최소 17.95 mm.

**실행(Pi, Lv3 승인 + v13 승인 영수증 `capture-move` 뒤에만):**
```bash
cd ~/p3_capture_release_v13c
readlink -f /dev/opencr; readlink -f /dev/ttyACM0      # 같은 장치여야 함(도구도 확인)
python3 -B r6_capture_move.py inspect --kind unfold --plan move_plan_unfold_read6.json --plan-sha256 46ce37a825f1a66ddf6cbec2f3eb19c493203400bf3a2b11c0a898267c0e32f3
python3 -B r6_capture_move.py execute --kind unfold --plan move_plan_unfold_read6.json --plan-sha256 46ce37a825f1a66ddf6cbec2f3eb19c493203400bf3a2b11c0a898267c0e32f3
# 세션 끝(전원 끄기 전 반드시)
python3 -B r6_capture_move.py execute --kind fold --plan move_plan_fold_read6.json --plan-sha256 f2e3c47295bbbbd4726d6bf995f5403e4e379cc7ba73ed1386992e54084a0ea8
```
- 시작 검사: debug 0, 매니퓰레이터 연결 1, 팔 토크 AND 1, ROS 연결 0, 계획 시작 ±23 tick, sentinel 222로 |goal−present| ≤ 3. 하나라도 어긋나면 위치 쓰기 없이 멈춘다.
- profile 속도 8 / 가속 3을 heartbeat 창 안에서 쓰고 sentinel+RD로 확인한 뒤에만 커밋한다. 커밋마다 관절 하나만 바꾸고, 연결 플래그 15=1을 확인한 뒤 220을 쓰고, sentinel+222로 반영을 확인한다.
- 감시(넘으면 현재 위치 hold 1회 후 정지):
  - 전류 900 mA, 그리고 C1: 구간 예상 전류(계획 `expected_current_ma`, 양 끝 중 큰 값) + 250 mA 초과
  - 움직이지 않는 관절 12 tick, 도착 12 tick, 시간 초과
  - present가 1 s 동안 2 tick 미만으로 변함(mailbox 신선도, F4)
  - 속도가 예상(~11°/s)의 2배 초과. Drive Mode(EEPROM 10)를 읽을 수 없어 넣은 검사다. 시간 기반 모드였다면 첫 경유점 ≤ 60 tick(약 5°)이 실제 안전 한계다.
- 통신 오류면 더 쓰지 않는다. 자동 재시도는 없다. 149/199/150~170/221/305/329에는 쓰지 않는다.
- ⚠ **중간에 멈추면 전원 OFF·토크 OFF(release)를 하지 않는다.** 팔은 받침을 떠나 토크로 버티고 있다. 그 자리에서 snapshot 1회 → PC에서 그 자세 기준으로 재계획 → Lv3 재검토 순서로 복구한다(도구도 같은 안내를 출력한다).
- 시험: `test_r6_capture_move.py` 14개(C1 포함)(가짜 펌웨어: 펼치기→접기 왕복, present 정지, 과속, 커밋 누락, 전류, 통신 오류 등). 실제 탑재본 동일성은 미확인이다.

## 4~5단계 bringup·인계 순서 — 촬영 overlay 필요 (`artifacts/r6_capture_overlay_v1/RESULT.md`)

정정: Pi 설치 yaml은 `enforce_command_limits: false`라 원본 bringup도 촬영 자세에서 arm_controller를 유지한다(앞선 mock은 설정이 달랐음, `ros2_control_mock_v1/RESULT.md` §8). 그러나 **원본 bringup을 끄면 팔 토크 OFF(199=0)** 가 실제 플러그인 경로에서 재현되었다. 그래서 촬영에는 원본 bringup(`pi_all.launch.py`)을 쓰지 않고 촬영 overlay만 쓴다.

순서(각 단계 성공 확인 후 다음):
1. `r6_capture_move execute --kind unfold` 성공 종료(팔 토크 ON hold, 포트 닫힘).
2. 포트 비었는지: `fuser -v $(readlink -f /dev/opencr)` 출력 없음. (capture launch도 같은 확인을 하고 점유 시 거부)
3. `ros2 launch ~/p3_capture_release_v13c/pi_capture.launch.py orbit_profile_file:=… orbit_profile_sha256:=… arm_motion_enabled:=true calibration_confirmed:=true`
   - 플러그인이 현재 팔 위치가 LIM_CAPTURE raw 밖이면 활성화를 거부한다(팔 토크는 그대로).
   - ros2_control 한계 강제 ON(LIM_CAPTURE raw), 로그에 `P3_CAPTURE_PLUGIN so=… keep_arm_torque_on_deactivate=true` 확인.
   - 그리퍼 현재값이 [−0.01, 0.019] m 밖이면 플러그인이 활성화를 거부한다("Refuse activation: gripper_left_joint"). 그때는 멈추고 보고한다(그리퍼를 임의로 움직이지 않음).
   - 촬영 중 팔 상태가 LIM_CAPTURE를 벗어나면 arm_controller만 꺼지고(바퀴·하드웨어 유지, 팔 토크 유지, 마지막 정상 goal 유지) PC 원주는 `joint_limit`/arm 무응답으로 정지한다.
4. 카메라 확인·원주 촬영(4·5단계).
5. Ctrl+C 한 번 → 바퀴 토크 OFF, **팔 토크 ON 유지**(로그 "arm torque kept ON"). 프로세스가 모두 끝났는지 확인.
6. 포트 비었는지 다시 확인 → `r6_capture_move execute --kind fold`(시작 검사 15=0, 199=1, goal≈present 통과해야 함).
- 비정상 종료(SIGKILL 등)는 정상 절차가 아니다. heartbeat가 끊겨도 후보 펌웨어상 팔은 goal·토크를 유지하지만(F6) 실물 미확인.
- **Pi 격리 빌드(Lv3 L3-04 (ii) 조건부 승인, 사용자가 "로봇 사용 가능"이라고 한 뒤에만 — Pi 접근 = OpenCR 부팅 = 팔 토크 ON 사건 F1, 전원은 §1 주의 절차):**
  1. 새 폴더만: `D=~/p3_capture_overlay_v1; test ! -e $D && mkdir $D` (~/.bashrc·기존 install/source·~/waffle-mpx-lyrical·홈 설정 변경 금지, overlay source는 서브셸에서만)
  2. 읽기 확인: `sha256sum ~/waffle-mpx-lyrical/turtlebot3_manipulation_hardware/src/opencr.cpp` = 850187eb…, Pi 헤더 4개(opencr.hpp, opencr_control_table.hpp, opencr_definitions.hpp, dynamixel_sdk_wrapper.hpp) SHA = 사본의 원본(PC 헤더, `artifacts/r6_capture_overlay_v1/pc_original_headers.sha256`, `sha256sum -c`로 비교) — 하나라도 다르면 중단·보고. `systemctl --user list-units --type=service --state=running`, `systemctl list-units --type=service --state=running | grep -i -E "modem|opencr|tty|serial"`로 OpenCR을 쓰는 서비스 없음 확인.
  3. 빌드: `(source /opt/ros/lyrical/setup.bash; source ~/waffle-mpx-lyrical/install/setup.bash; source ~/p3_r6_frames_v3_20261203/install/setup.bash; cd $D && colcon build --base-paths src --cmake-args -DP3_OPENCR_CPP=$HOME/waffle-mpx-lyrical/turtlebot3_manipulation_hardware/src/opencr.cpp -DP3_OPENCR_SHA256=850187eb73bcc061398a6e89df7c9bf890a68cad7276ff1835d029ac71df0a60 2>&1 | tee build.log)`
  4. 정적 확인만: `ldd`, `nm -DC`(클래스 심볼), pluginlib xml, 서브셸에서 `ros2 pkg prefix p3_capture_hardware`, `capture_urdf`로 URDF 생성만 해 limiter 범위·SHA 23ee66c7 확인. **ros2 launch·노드·직렬 포트·ros2_control 로드 금지.**
  5. 빌드 로그·생성물 SHA·Pi 파일 SHA를 PC `artifacts/`로 가져와 보존. 실물 launch·토크·이동·원주는 별도 승인.

## 4. 카메라·시야 확인·촬영 프로파일 [준비됨: 미리보기 / 프로파일 도구 Lv3 검토 중]

`R6_CAMERA_PREVIEW.md`의 Pi 카메라·relay·PC rqt 3개 명령으로 화면을 확인한다. 제품을 화면 중앙에 두고 ROI(x,y,w,h)를 정한다.
그다음 읽기 전용 점검:

```bash
python3 ~/p3_capture_release_v13c/orbit_capture_ros.py   # inspect: 바퀴·팔 명령 0
```

이 결과(실제 K/TF, 촬영 자세 관절값, 스캔의 자기 차체 구간)로 `make_capture_profile.py`가 실측값만으로 촬영 프로파일을 만든다. 실측 없이 verified 플래그를 채우지 않는다.

**촬영 프로파일 만들기 (`make_capture_profile.py`, Lv3 L3-06 조건부 승인 · C1~C3 반영):**
프로파일이 아직 없으므로 첫 bringup은 팔 명령을 끈 측정용으로 띄운다(팔·바퀴 명령 없음, orbit_ready=false가 정상).
```bash
# Pi: 측정용 bringup (3단계 unfold 성공·포트 비었는지 확인 뒤)
ros2 launch ~/p3_capture_release_v13c/pi_capture.launch.py orbit_profile_file:=none orbit_profile_sha256:=none arm_motion_enabled:=false calibration_confirmed:=false
# Pi 다른 터미널: 로봇·팔 정지, 제품 1개만, 제품 주변 약 1.5 m 비움, 로봇 0.5 m 안 비움. 구독만 함(발행 0).
python3 ~/p3_capture_release_v13c/make_capture_profile.py measure --out ~/p3_capture_measure_$(date +%H%M%S) --roi <x,y,w,h>
# PC: 측정 폴더 가져와 생성(메시·URDF가 있는 PC에서 계산). 하나라도 실패하면 프로파일을 쓰지 않고 evidence에 이유를 남긴다.
scp -r pa23@pa23.local:~/p3_capture_measure_<시각> ~/p3_capture_measure/
python3 lessons/13-react/make_capture_profile.py build ~/p3_capture_measure/p3_capture_measure_<시각> \
  --urdf artifacts/pi_capture_release_v13c/r6.urdf --poses arm_poses.json --out ~/p3_capture_measure/capture_profile.json
scp ~/p3_capture_measure/capture_profile.json pa23@pa23.local:~/p3_capture_release_v13c/
```
측정용 bringup 조건(Lv3 L3-06 C3):
- `arm_motion_enabled:=false`로 띄우고, `/arm_status`의 `orbit_ready`가 false인지 확인한다(`ros2 topic echo --once /arm_status`).
- 측정 중 바퀴 명령은 0이다(measure는 발행 0, 결과의 `actuator_publications=0` 확인).
- launch 직후 IMU 재보정 3초 동안 로봇과 대상을 움직이지 않는다(두 launch 모두).
- 두 launch 사이에 `fuser -v $(readlink -f /dev/opencr)` 출력이 없는지 확인한다.
- 두 번째 launch 뒤 첫 원주 시작 전에 `orbit_capture_ros.py --execute`가 현재 관절 4개를 프로파일 측정 자세와 비교한다. 하나라도 0.01 rad 넘게 다르면 아무 명령도 보내지 않고 멈춘다("re-measure profile"). 그때는 다시 측정한다. 플러그인 범위 검사와는 별도다.
그다음 측정용 bringup을 Ctrl+C 1회(팔 토크 유지)로 끄고, 포트 비었는지 확인한 뒤 위 3번 launch를 `orbit_profile_file:=~/p3_capture_release_v13c/capture_profile.json orbit_profile_sha256:=<build 출력 SHA> arm_motion_enabled:=true calibration_confirmed:=true`로 다시 띄운다.

6개 확인 항목(모두 통과해야 프로파일 생성): ① Pi `/arm_status` 영점 = 저장 `arm_poses.json`(영점 변경 없음) ② RSP TF = URDF FK(raw−영점), 2 mm/0.3° ③ 깊이 바닥면을 TF로 옮기면 기울기 ≤2°, 높이 ≤15 mm(카메라 높이·pitch·roll만 확인, yaw/x/y는 바닥으로 못 봄) ④ 계약 전체(joint1 ±0.15 rad × 허용오차 모서리 × 그리퍼)의 URDF 충돌형상 최대 수평 반경 + 케이블 여유 3 cm, 움직이는 부품 바닥 위 ≥3 cm ⑤ 정지 스캔에서 반경 안 안정 반사만 자기 구간으로 지정, 깜빡이는 근접 반사·range_min 이하 반사·마스크 뒤 남는 근접점이 있으면 거부 ⑥ ROI 대상 위치가 프레임 사이 1 cm 안, 대상 거리 ≥ 반경+3 cm, 대상 주변 (거리+반경+15 cm) 안에 다른 스캔 반사 없음.
한계: 자기 구간은 joint1 한 값에서 측정한다. 원주 중 yaw에 따라 새 자기 반사가 생기면 가려지지 않은 근접 장애물로 보고 원주가 **멈춘다**(안전 쪽). 장면 확인은 측정 시점 것이며, 회차마다는 실행 중 swept_clear·대상 연속성 검사가 맡는다.
- 이 정지(`swept_body_or_arm_obstacle`)가 자주 나면 마스크를 넓히지 않는다. 다음 해결책은 joint1 2~3점에서 측정하는 것이며, Lv3 재검토 대상이다(L3-06).
- 원주 중 실제 팔 위치 j2~j4가 촬영 자세에서 0.03 rad(팔 끝 약 10 mm, 케이블 여유 3 cm 안) 넘게 벗어나면 원주가 `arm_present_drift`로 멈춘다(L3-06 C1, 바퀴 진동·부하 대비).
- 카메라 외부 파라미터는 높이·pitch·roll만 확인된다. 프로파일과 각 회차 `session.json`에 `camera_tf_scope='height_pitch_roll_only'`, `camera_yaw_xy_verified=false`가 기록된다. 3D 복원·합성 단계는 이 값을 확인된 외부 파라미터로 쓰면 안 된다(L3-06 C2).
- PC가 아닌 곳(메시·URDF 없음)에서 build를 부르면 아무 파일도 쓰지 않고 거부한다.
v13 파일 목록에 `make_capture_profile.py`, `camera_mesh_audit.py`, `capture_limits.py`가 필요하다(measure 실행용).

## 5. 원주 촬영 10회 [기록기 구현 완료: --item/--key-views, 시험 6개]

```bash
# 예: 1회차. ROI·item 이름은 실제 값으로 바꾼다.
python3 ~/p3_capture_release_v13c/orbit_capture_ros.py --execute \
  --profile ~/p3_capture_release_v13c/capture_profile.json --urdf ~/p3_capture_release_v13c/r6.urdf \
  --roi 280,180,90,140 --product can --item coke250 --orientation standing --key-views 30 --seconds 1200
```

`--item`은 위 표의 5개 이름을 쓴다(`--execute`에 필수).
5종 × standing/lying을 차례로 진행한다. Ctrl+C는 그 회차를 취소·정지하며 자동 재개하지 않는다. 회차마다 `~/product_orbit_captures/<class>/<item>/<orientation>/<run_id>/`에 저장된다.

## 6. 회차별 QC (PC)

```bash
scp -r pa23@pa23.local:~/product_orbit_captures ~/p3_orbit_raw/
python3 lessons/13-react/capture_session_qc.py ~/p3_orbit_raw/product_orbit_captures
```

대표 30시점 커버리지(빠짐·중복·순서 오류는 실패), RGB-depth 동기, 누락, 흔들림을 확인한다. 실패 회차는 지우지 않고 사유와 함께 남긴다.


## 단계 1 상태 잠금 (r6_capture_move, Lv3 L3-09)
- 장치를 열기 전에 영수증의 `capture_move` 블록과 대조한다: `--kind`의 계획 SHA, `--current-limit-ma` ≤ 900, profile 8/3, 부팅당 예산(unfold 1, fold 1). 하나라도 다르면 장치를 열지 않는다.
- `~/p3_capture_release_v13c/reports/capture_move_state.json`에 시도를 먼저 기록하고(원자적 쓰기) 끝나면 결과를 기록한다.
- unfold는 기록이 없거나 마지막이 fold `folded_on_support`일 때만, fold는 마지막이 unfold `capture_pose_reached`일 때만 허용한다.
- 정지(hold)·결과 없음은 모든 kind를 잠그고, 재부팅해도 풀리지 않는다. 새 재검토 영수증으로만 풀린다. **state 파일을 고치거나 지우지 않는다.**
- **운영 메모(L3-11):** Pi에 v13c를 처음 복사할 때 `reports/capture_move_state.json`이 없어야 한다(새 폴더 `test ! -e`, 복사 뒤 다시 확인). 이 state 파일은 손으로 고치거나 지우거나 다른 폴더로 옮기지 않는다. 잠금은 새 재검토 영수증(새 SHA, 실제 팔 상태에 맞는 `initial_state`)으로만 푼다. 단계 1 영수증의 initial_state는 folded + 펼치기 계획 시작 tick [2546,692,3536,2510]이다.
- (v13c, F1) 새 영수증의 epoch는 영수증 `capture_move.initial_state`(folded / capture_pose / stopped_recovery + start_ticks)에서 시작하고, 이전 epoch 마지막 기록과 맞아야 한다. 단계 2 영수증은 팔이 촬영 자세면 capture_pose, 정지 뒤 복구 영수증은 stopped_recovery와 복구 계획 start_ticks를 쓴다.
- 시작 자세 불일치(`start_mismatch=true`)로 거부된 기록이 있을 때만 그 부팅에 snapshot 1회를 허용한다(영수증 조건·절차로 적용). 재계획한 계획은 새 SHA라 재검토가 필요하다.
