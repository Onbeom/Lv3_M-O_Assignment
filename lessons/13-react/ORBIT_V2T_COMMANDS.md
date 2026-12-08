# 원주 촬영 명령(새 드라이버 v2t, 12-07) — Lv3 ORBIT-V2T 조건부 승인, 각 1회

> **12-08 정정(Lv3 DEMO-FRONT-SMOOTH-01):** Pi `~/p3_capture_runtime_v13l/unfold_only.sh`는 이제 **정면 자세(과제용)** 펴기다. 촬영 B 펴기는 원래 도구 보관본 `unfold_only_v13m.sh`(아래 명령, 검토된 v13m) 또는 시연용 `unfold_only_capture.sh`(새 부드러운 펴기, Lv3 조건부)를 쓴다.
앞 단계가 성공하지 않으면 멈춘다. 같은 명령을 다시 실행하지 않는다. 펴기 성공부터 접기까지 10분 안.
이상(경보·비활성)이면: 움직이는 중이면 터미널 2에서 Ctrl+C → 팔을 아래에서 받치고 → 전원 끄기.

1. 펴기 (터미널 1 = Pi, 팔 아래 푹신한 받침). `capture_pose_reached`가 나와야 다음.
```bash
bash ~/p3_capture_runtime_v13l/unfold_only_v13m.sh
```
2. 감시 (새 터미널 = PC)
```bash
cd ~/waffle-mpx-lyrical/lessons/13-react && source ../../tools/lyrical_env.bash && ROS_DOMAIN_ID=23 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$HOME/.config/cyclonedds/cyclonedds_rx.xml python3 arm_watch.py
```
3. 촬영 launch (터미널 1 = Pi). 60초 안에 감시 화면에 "정상"이 나와야 함.
```bash
bash ~/p3_capture_runtime_v13l/start_capture_v2t.sh
```
4. 정지 시험 20초 (터미널 2 = Pi) → 기준 확인 뒤 `--still 60`으로 한 번 더
```bash
source ~/p3_capture_runtime_v13l/capture_env_v2t.bash && cd ~/p3_capture_runtime_v13l && ROS_LOG_DIR=/dev/shm/ros_log python3 orbit_simple_v2.py --item chocoemong190_choco --orientation standing --obj-radius 0.02 --still 20
```
5. 받침을 치운 뒤 같은 명령에서 `--still 20` 대신 `--dry` → 통과하면 `--dry`도 빼고 실제 원주 1회(남은 시간 4분 이상, 옆에서 Ctrl+C 준비)
6. 끝: 터미널 1 launch를 Ctrl+C 한 번 → 팔을 아래에서 받치고 전원 끄기(사진은 /dev/shm에 있으므로 끄기 전에 PC로 복사, 10분을 넘기면 팔부터).

기준(Lv3): 제어 루프 <300 ms(200 ms 넘은 횟수 기록), odom·joint_states <.30 s, 라이다 <.40 s, 관절 ≤.01 rad. "Can't control"·"feedback lost"·"no status packet" 1건이면 실패. `--no-ring-check` 금지.
주의: `capture_env_v2t.bash`는 CAPTURE_RUNTIME_DIR을 쓰므로 `cd` 뒤 실행 폴더가 v13l이어야 한다(orbit_simple_v2는 자기 폴더의 모듈을 씀).
