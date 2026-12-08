# 단순 원주 촬영 `orbit_simple.py` (2026-12-07, 「VLA261201 1」 새로 작성)

> **12-08 정정(Lv3 DEMO-FRONT-SMOOTH-01):** Pi `~/p3_capture_runtime_v13l/unfold_only.sh`는 이제 **정면 자세(과제용)** 펴기다. 촬영 B 펴기는 원래 도구 보관본 `unfold_only_v13m.sh`(아래 명령, 검토된 v13m) 또는 시연용 `unfold_only_capture.sh`(새 부드러운 펴기, Lv3 조건부)를 쓴다.

## 왜 새로 만들었나
이전 녹화기(`orbit_capture_ros.py` 외, v13l)는 팔 joint1을 매 주기 따라 돌리는 Pi 프로토콜(probe·lease·ack)과
프레임마다 수십 가지 정지 조건(0.2 s 신선도, K·SHA·offsets 일치, 시작 자세 0.01 rad, 색 히스토그램 등)을 걸어
작은 지연·센서 빠짐에도 멈췄다(probe timeout, depth_sync_missing, nonmonotonic time, gaze_joint_limit 등).
대상은 움직이지 않으므로 **팔은 촬영 자세로 고정하고 차체만 odom으로 원을 돌면** 카메라가 대상을 계속 본다.

## 무엇을 그대로 쓰나 (다른 AI가 만든 것)
- 팔 펴기: `~/p3_capture_runtime_v13l/unfold_only_v13m.sh`(v13m `r6_capture_move.py`, 감시 모드)
- 토크 유지 촬영 launch: `~/p3_capture_runtime_v13l/start_capture.sh`(overlay, 정지·종료 때 팔 토크 유지)
- 새 녹화기는 팔에 명령을 보내지 않는다. 바퀴는 `/robot_task` twist(Pi lease 0.6 s)만.

## 동작
센서 대기 → ROI 깊이 10회 중앙값으로 대상 위치(odom 고정) → 대상이 정옆(±90°)이 되게 제자리 회전 →
전진 0.04 m/s + 회전 보정(거리·방위)으로 한 바퀴(반경 0.5 m면 약 80 s) → 정지 → 저장 마무리.
- 대상 위치: ROI 깊이 점을 odom으로 옮겨 **바닥보다 2 cm 넘게 높은 점만** 물품으로 봄(ROI에 바닥이 섞여도 됨),
  보이는 면→중심축 보정(`--obj-radius` .025 × 2/π).
- 시작 전 확인(어기면 시작 거부): 거리 [0.35,0.90] m, 측정 흩어짐 ≤3 cm, 정렬 뒤 화면 예상 위치가 가장자리 40 px 안,
  **원주 띠(대상 기준 [r0−.21, hypot(.205, r0+.16)+.05] — 차체 반폭 .16·바깥 뒤 모서리 .205 + 여유 .05) 안에 스캔 5장 중 3장 이상 나온 라이다 점이 1개라도 있으면 거부**
  (지름 2 cm 봉은 빔 1~2개만 맞으므로 점 개수가 아니라 연속성으로 봄; 라이다 높이 약 13 cm보다 낮은 물체는 못 봄 →
  작업자가 대상 둘레 r0+.35 안을 눈으로 확인하고 원주 내내 Ctrl+C 준비, summary `ring_check='lidar+operator'`).
- Pi 전방 규칙(±20°, 0.22 m 이하 무시, <0.30 정지, <0.70 감속 — 전진만 줄이고 회전은 그대로)을 스크립트가 미리 계산해
  회전도 같은 비율로 줄임(안 하면 원이 말림).
- 멈춤: Ctrl+C / 한 바퀴 끝 / odom·라이다 0.5 s 끊김 / 팔 관절이 시작보다 0.05 rad 넘게 변함(처짐·토크 상실) /
  거리 오차 0.10 m 초과 / 앞 0.32 m 또는 원주 앞 60° 띠(현재 거리 d 중심) 안에 연속 2장 나온 점이 10 s 넘게 안 비킴
  (그동안 멈춰 기다림, 띠가 완전히 비어야 다시 감) / **joint_states가 0.5 s(10 Hz 미만이면 1.0 s) 넘게 안 옴**(드라이버 죽음·USB 재연결).
- Ctrl+C: ROS 기본 신호 처리를 끄고(SignalHandlerOptions.NO) 직접 처리 → 정지 5회 송신·저장 마무리·summary.json을 반드시 남김.
- 팔–대상 여유(Lv3 C5, `orbit_simple_arm_clearance.py` → `artifacts/orbit_simple_v1/c5_arm_target_clearance.json`):
  B 자세 명목 메시, 가장 높은 포켓볼(h .170, 반지름 .03), 제자리 회전 중 대상이 아무 각에 있다고 본 보수값 —
  r0 .35에서 최소 9.1 cm(.30에서 4.7 cm). 높이 .170 아래 팔 부분은 차체 중심 11 cm 안뿐 → `--r-min` .35 유지.
- 영상·깊이 짝이 안 맞는 프레임은 건너뜀(정지 안 함). 저장은 별도 스레드, 밀리면 그 프레임 버림.
- 결과 `~/orbit_runs/<item>_<orientation>_<시각>/`: `rgb/NNNNNN.png`, `depth/NNNNNN.png`(16비트 mm),
  `frames.jsonl`(시각·odom·거리·방위·원주각·관절·카메라→odom 4×4), `camera_info.json`, `summary.json`.
- 시험: `python3 -m unittest test_orbit_simple` 14개 통과(Lv3 C2·C3 띠 기하·가는 봉 연속성 포함). 처음 11개(차동 구동 모형: 왼/오른쪽, 시작 방위 어긋남, 0.35/0.8 m, 바퀴 미끄럼 15%,
  Pi 감속 규칙, 정렬 뒤 화면 위치(B 자세 FK), 원주 띠 장애물).
- **ROS 모의 시험**(PC, 도메인 78, CycloneDDS): `bash run_orbit_mock.sh <출력폴더> ["normal sag wall block blockforce"]`
  — `orbit_simple_mock.py`가 Pi twist 규칙(lease·램프·전방 감속)·odom·TF·라이다·D435 컬러/깊이(바닥+원기둥 광선추적, 깊이 14% 누락)를 흉내.
  12-07 결과: normal 한 바퀴 360°·저장 ~450장·대상 추정 오차 8 mm·모든 원주 프레임에 대상 전체가 화면 안 /
  sag 팔 처짐에 arm_moved 정지 / wall 감속(0.3)하며 완주 / block 시작 거부 / blockforce 띠 장애물 대기 후 10 s에 정지.
  모의로 잡은 실제 결함: 주 루프가 ROS 콜백을 안 돌려 0.5 s 만에 sensor_stale 정지(수정), ROI 깊이 중앙값이 바닥을 대상으로 잡음(높이 거름으로 수정),
  옆 벽을 못 봄(원주 띠 검사 추가).
  주의: PC 셸에서 RMW가 FastDDS로 잡히면 640×480 영상이 안 옴 → 러너는 CycloneDDS로 고정. Pi도 CycloneDDS인지 확인.
  **실물 시험은 아직 없음 → 처음엔 `--dry`.**

## 실행 (Pi, 터미널 3개)
> **12-07 주의:** 명령은 한 줄씩 따로 실행하고, 앞 단계 성공(`capture_pose_reached` 등)을 눈으로 확인한 뒤 다음 줄을 실행한다. `||`·`;`·`&&`로 묶지 않는다(`unfold_only.sh || start_capture.sh`는 펴기 실패 때 launch가 자동 실행됐다). SSH가 끊기면 실행 중인 도구가 SIGHUP으로 멈출 수 있으니 Pi에서는 `tmux` 안에서 실행한다. 끊기면 팔은 마지막으로 보낸 목표(최대 한 경유점, ≤55 tick)까지 가서 그 자리를 유지한다(펌웨어는 SSH와 무관). 그러므로 전원·토크를 끄지 말고 다시 접속해 보고서를 확인한다.
PC에서 Pi로 복사(한 번):
```bash
scp ~/waffle-mpx-lyrical/lessons/13-react/orbit_simple.py ~/waffle-mpx-lyrical/lessons/13-react/orbit_simple_ctl.py pa23@pa23.local:~/p3_capture_runtime_v13l/
```
터미널 1 (Pi): 팔 펴기(이미 펴져 있으면 생략)
```bash
bash ~/p3_capture_runtime_v13l/unfold_only_v13m.sh
```
터미널 1 (Pi): 펴기가 끝나면 촬영 launch
```bash
bash ~/p3_capture_runtime_v13l/start_capture.sh
```
터미널 2 (Pi): 먼저 안 움직이고 대상 위치만 확인
```bash
source ~/p3_capture_runtime_v13l/capture_env.bash && cd ~/p3_capture_runtime_v13l && python3 orbit_simple.py --item coke250 --orientation standing --roi 129,73,92,201 --dry
```
`--dry` 출력에서 볼 것: 대상 거리·흩어짐, `정렬 뒤 화면 예상 위치`(가운데 근처면 좋음), `원주 띠 … 비어 있음`.
괜찮으면 실제 원주(차체가 지나갈 띠를 눈으로도 비우고 지켜봄, 이상하면 Ctrl+C):
```bash
python3 orbit_simple.py --item coke250 --orientation standing --roi 129,73,92,201
```
ROI는 컬러 영상 픽셀 `x,y,w,h`, 대상만 덮게(기존 ROI 확인 방법: PC 뷰어). 대상이 오른쪽이면 자동으로 시계 방향.

## 한계·주의
- 촬영 자세(B, joint1 약 76°)가 대상이 정옆일 때 화면에 들어오게 정해진 자세다. 화면 정중앙은 아닐 수 있다.
- 시작 때 제자리 회전: 뒤 모서리 반경 0.26 m → 대상은 0.35 m 넘게 떨어져 있어야 함(`--r-min`).
- 팔 펴기 단계 자체의 문제(배터리 강하 때 토크 상실, j3 걸림)는 이 스크립트가 해결하지 않는다 → 배터리 충분할 때.
- 이전 녹화기의 저장 형식·검증 분할(6×6° 묶음)과는 다르다. 학습 쪽에서 쓰려면 변환 필요.
- frames.jsonl `target_uv`는 대상 중심축(잰 높이)을 투영한 대략 위치(모의에서 보이는 물품 중심과 약 40 px 차이) — 자르기 기준으로 쓰려면 여유를 둘 것.
- odom만 쓰므로 바퀴 미끄럼만큼 원 중심이 밀린다(모의 15% 잡음에서 반경 오차 <4 cm). 거리 오차 0.10 m 넘으면 정지.
