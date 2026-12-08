# 원래 저장소 파일(추적 파일) 수정 기록

이 저장소는 원래 저장소 주인 것이다. 사용자 허락(2026-12-01): 추적 파일을 고쳐도 되지만, **무엇을·어떻게·왜** 고쳤는지를 여기에 남긴다.
커밋·푸시는 하지 않는다. 되돌리기: `git checkout -- <파일>`(또는 `git apply -R <패치>`).

---

## 2026-12-01 · Pi 바퀴·팔 드라이버의 write() 줄이기 (odom 약 3~5 Hz → 목표 12~17 Hz)

> **되돌리기(먼저 읽기):** PC `git checkout -- turtlebot3_manipulation_hardware/include/turtlebot3_manipulation_hardware/turtlebot3_manipulation_system.hpp turtlebot3_manipulation_hardware/src/turtlebot3_manipulation_system.cpp` · Pi `cd ~/waffle-mpx-lyrical && git checkout -- <같은 두 파일> && colcon build --packages-select turtlebot3_manipulation_hardware` 후 bringup 다시 시작.
> **실물 드라이버 수정이라 첫 시험 때 팔을 손으로 받칠 준비를 하고, 바닥 가까운 자세에서 시작한다.**
> 검토(12-01): 조건부 승인 — 아래 '시험 순서'와 '즉시 되돌릴 기준'을 지킬 것.

**고친 파일**
- `turtlebot3_manipulation_hardware/include/turtlebot3_manipulation_hardware/turtlebot3_manipulation_system.hpp` (+11줄: `<chrono>`, 멤버 5개)
- `turtlebot3_manipulation_hardware/src/turtlebot3_manipulation_system.cpp` (`write()` 다시 씀, `on_activate()`에 1줄)
- 같은 내용 패치: `lessons/13-react/pi_driver_write_reduce.patch`
- `opencr.cpp`는 안 건드림(Pi의 오른쪽 바퀴 부호 교정과 겹치지 않음).

**왜**
- 실물에서 controller_manager의 write 단계가 약 156 ms 걸려 `/odom`이 약 3~5 Hz로만 나옴. 위치 추정(Cartographer·AMCL)과 Nav2가 느린 odom을 받음.
- 원인(코드 분석, 로봇 측정은 아직):
  - `write()`가 매 주기 OpenCR과 **응답을 기다리는 왕복을 6번** 함: heartbeat 1, 바퀴 1, 팔 목표+실행 2, 그리퍼 목표+실행 2. 값이 그대로여도 매번 보냄.
  - OpenCR 펌웨어는 루프 한 바퀴에 패킷 1개만 처리하고, 그 루프가 모터 상태 읽기 때문에 약 26 ms → 왕복 1번 ≈ 26 ms, 6번 ≈ 156 ms.

**어떻게**
- heartbeat: 매 주기 → **100 ms마다**만. 펌웨어 heartbeat 제한은 500 ms(`HEARTBEAT_TIMEOUT_MS`)라 여유 5배.
- 바퀴: **매 주기 그대로**. heartbeat가 끊기면 펌웨어가 바퀴를 0으로 만들기 때문에 바꾸지 않음.
- 팔(관절 4개)·그리퍼: **값이 바뀌었을 때(1e-6 넘게) + 1초마다 한 번**만 보냄. 1초마다 다시 보내는 이유: 펌웨어는 연결이 끊긴 동안 받은 팔 목표를 무시하므로, 그런 목표가 영영 안 가는 일을 막음.
- 활성화 뒤 첫 `write()`는 heartbeat·팔·그리퍼를 모두 보냄(`sent_once_`).
- 기대: **팔이 멈춰 있을 때(주행 중) 효과가 가장 큼** — 왕복 약 2.2번(읽기 1 + 바퀴 1 + 가끔 heartbeat) ≈ 57 ms → 약 17 Hz.
  **팔 궤적이 움직이는 동안엔 관절 목표가 매 주기 바뀌어 여전히 보냄** → 아끼는 건 heartbeat·그리퍼 정도(약 6 → 5번, 큰 차이 없음).

**Pi에 적용(사용자가 직접)**
```bash
# PC에서 (Pi 저장소 위치가 ~/waffle-mpx-lyrical라고 가정, 다르면 바꿈)
scp ~/waffle-mpx-lyrical/lessons/13-react/pi_driver_write_reduce.patch pa23@pa23.local:~/
# Pi에서
cd ~/waffle-mpx-lyrical && git apply --check ~/pi_driver_write_reduce.patch && git apply ~/pi_driver_write_reduce.patch   # --check가 실패하면 적용하지 말 것
colcon build --packages-select turtlebot3_manipulation_hardware && source install/setup.bash
# bringup(pi_all.launch.py) 다시 시작
```
되돌리기(Pi): `git apply -R ~/pi_driver_write_reduce.patch` 후 같은 빌드.

**시험 순서(로봇, 팔 받칠 준비)** — 측정은 '팔 정지+주행'과 '팔 움직임' 두 경우로 나눠 기록
1. bringup 로그의 overrun·write 시간 경고 빈도, `ros2 topic hz /odom`·`/joint_states`(고치기 전 약 3~5 Hz).
2. 바퀴: `/robot_task` twist로 정상 주행, 명령을 끊으면 멈추는지.
3. 팔: home → ready → jog, 그리퍼 열기·닫기가 모두 따라오는지.
4. hover 자세로 5분 유지(11/27 '약 70 s 뒤 팔 낙하'와 같은 조건)에서 낙하·'no status packet' 없는지.

**즉시 되돌릴 기준** — 하나라도 보이면 위 '되돌리기'
- 로그에 `There is no status packet` 또는 `Can't control joints`가 1회라도.
- 팔이나 그리퍼가 명령을 안 따름.
- 바퀴가 명령 없이 멈추거나, 명령을 끊었는데 계속 감.
- 왕복 1번이 정말 약 26 ms인지 직접 재기(bringup 끈 상태, heartbeat 쓰기라 안전):
  ```bash
  source ~/waffle-mpx-lyrical/install/setup.bash; python3 - <<'EOF'
  import time; from dynamixel_sdk import PortHandler, PacketHandler
  p=PortHandler('/dev/opencr'); p.openPort(); p.setBaudRate(1000000); h=PacketHandler(2.0)
  for n,f in [('w1B',lambda i:h.write1ByteTxRx(p,200,19,i%256)),('r344',lambda i:h.readTxRx(p,200,0,344))]:
      ts=[]
      for i in range(30): t=time.monotonic(); f(i); ts.append((time.monotonic()-t)*1e3)
      ts.sort(); print(n,'median %.1f max %.1f ms'%(ts[15],ts[-1]))
  EOF
  ```
  중앙값 20~30 ms면 분석이 맞음. 1~3 ms면 원인이 다른 데 있음(Pi USB·CPU, `dmesg | grep -i acm`).

**실물 시험 결과(2026-12-01, 사용자, Pi에 패치 적용·빌드)** — 유지(되돌리지 않음)
- `/odom` 5.4 Hz(간격 최대 0.31 s) → **13.7 Hz**(최대 0.19 s), `/joint_states` 5.4 → **13.7 Hz**(팔 정지 상태, 기대 12~17 Hz 안).
- 바퀴: `/robot_task` twist vx 0.05 2초 → 이동 후 명령이 끝나자 바로 정지(속도·거리는 안 잼).
- 팔: ready·jog(joint1 +10°)·open·close 모두 따라옴. 그 뒤 자세(PC에서 읽음) = ready + joint1 10°(논리 j2~4 오차 ≤0.03 rad), 그리퍼 닫힘.
- 5분 유지: 시간을 못 잼(사용자: 오래 둠, 낙하 없음). PC 감시 중 Pi가 꺼짐(전원) → '된 것으로 치고 문제 생기면 그때 수정'(사용자).
- 팔 움직이는 동안(ready↔home 3회 왕복): `/odom` 약 13.5 Hz 유지(사용자) — 예상(5~8 Hz)보다 좋음. 왕복 시간 직접 재기는 Hz 결과로 분석이 확인돼 생략.
- Pi 로그: 실행마다 launch.log 38행에 `[DynamixelSDKWrapper] [TxRxResult] There is no status packet!` 1회(09:28·09:41·09:59·09:59 실행, pi_all_*.log 58행). 위치가 매번 같아 시작 단계로 보임 — on_activate의 `imu_recalibration()`(OpenCR이 IMU 보정 중 응답 안 함) 추정, 이 패치는 write()만 바꿔 시작 단계와 무관. **확인됨(사용자):** 바로 앞 줄이 `Wait for IMU re-calibration`, 패치 전 11-30 실행 23개 중 23개에도 같은 오류 → 원래 있던 시작 단계 오류, 패치와 무관(되돌릴 기준 아님).
- 5분 유지(`arm_hold_watch.py`, ready+jog 자세): 메시지 4,121개 13.7 Hz, 최대 간격 0.33 s, 관절 최대 변화 0.0031 rad → 정상(처짐·끊김 없음). **실물 시험 순서 1~4 모두 통과.**
- 아직 안 본 것(그 전 목록): bringup 로그의 overrun·'no status packet' 여부, 왕복 시간 직접 재기. 확인용: 5분 유지 감시 `python3 lessons/13-react/arm_hold_watch.py`(PC, 처짐 >0.05 rad·끊김 >1 s면 '문제'), Pi 로그 `grep -nE "no status packet|Can't control|overrun" ~/.ros/log/latest/launch.log`.

**더 할 수 있는 것(아직 안 함)**
- 팔 목표와 그리퍼 목표·실행 바이트를 한 번에 쓰기(주소 200~221, 22 B): 팔이 움직일 때 왕복 4번 → 1번. `opencr.cpp` 수정 필요.
- 펌웨어 루프 줄이기(20 ms마다 하는 토크 읽기 7번 줄이기, 모터 Return Delay 0): 왕복 1번이 몇 ms로 → 40~50 Hz 가능하지만 펌웨어 다시 빌드·플래시가 필요해 위험이 큼.
- `hardware_controller_manager.yaml`의 `update_rate` 50을 실제 속도(15~20)에 맞추기: 처리량은 안 늘고 오버런 경고만 줄어듦.

## 12-08 Pi 실행 폴더 `~/p3_capture_runtime_v13l/unfold_only.sh` 뜻 변경 (Lv3 DEMO-FRONT-SMOOTH-01, 저장소 추적 파일 아님)
- **무엇:** Pi `unfold_only.sh`가 v13m 촬영 B 펴기에서 **정면 자세 펴기**(`~/p3_demo_search/smooth_arm_move.py --to front`)로 바뀜. `unfold_only_capture.sh`(같은 도구 `--to capture`) 새로 추가.
- **어떻게:** PC `lessons/13-react/demo_nav_pick_test_20261207/pi/install_to_pi.sh`가 원본을 처음 한 번 `unfold_only_v13m.sh`로 보관(`cp -p`, 내용 검사)한 뒤 새 파일로 교체.
- **왜:** 사용자 12-08 지시(과제 때 팔은 정면, 촬영용은 capture로 분리, 멈칫 없는 펴기).
- **문서 정정:** ORBIT_V2T_COMMANDS / ORBIT_SIMPLE / ORBIT_MULTI_V1_COMMANDS / CRUSHED_CAPTURE_COMMANDS의 촬영 펴기 명령을 `unfold_only_v13m.sh`로 바꾸고 맨 위에 정정 문구를 넣음. 옛 검토 요청서·STATUS 이력은 원문 유지.
- **되돌림:** Pi에서 `cp -p ~/p3_capture_runtime_v13l/unfold_only_v13m.sh ~/p3_capture_runtime_v13l/unfold_only.sh && rm ~/p3_capture_runtime_v13l/unfold_only_capture.sh`, 위 문서 4개는 `unfold_only_v13m.sh`→`unfold_only.sh` 되돌리고 정정 문구 삭제.

## 12-08 `turtlebot3_manipulation_bringup/launch/robot.launch.py` 손목 D435 컬러 640×360 (Lv3 CAMERA-640x360-01 C1(a))
- **무엇:** 49행 `rgb_camera.color_profile` `'640,480,30'` → `'640,360,30'`. depth·infra profile은 640,480,30 그대로다(Lv3: 팀원 값이 숫자로 확인되기 전까지 유지).
  - `align_depth.enable=true`라 정렬 depth는 컬러 크기(640×360)를 따른다.
- **어떻게:** 한 줄 문자열 치환. diff는 `lessons/13-react/CAMERA_640x360_C1a.diff`.
- **왜:** 사용자 12-08 결정(팀원이 640×360을 써서 통일). 640×360은 1080p 전체를 1/3로 줄인 것으로 세로 화각이 같고 가로가 더 넓다. 예측 K는 fx 454.39 / cy 183.86, 실측 0.
- **영향:**
  - 시연(make_demo_launch, v2t 복사본)과 overlay v3r4 launch, CRUSHED 촬영(v2t)은 **바꾸지 않았다**. 이 파일을 쓰는 원본 bringup·pi_all 경로만 바뀐다. Pi 설치본은 Pi에서 빌드할 때 반영된다.
  - `checked_setup`(r6_launch_guard)은 선언 인자만 검사하고 파일 해시는 보지 않는다.
  - K2′ 깊이 게이트는 실물 640×360 depth를 확인하기 전까지 not_ready.
- **되돌림:** 49행 `'640,360,30'` → `'640,480,30'`(`git checkout`은 다른 원래 변경을 지우지 않게 이 줄만).
