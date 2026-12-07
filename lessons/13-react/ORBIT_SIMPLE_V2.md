# 원주 촬영 v2 `orbit_simple_v2.py` (2026-12-07)

원본 `orbit_simple.py`(743caa58)는 그대로 두었다. v2는 실물 기록 3회에서 나온 결함 4개만 고쳤다.

## 실물 기록(12-07, `artifacts/orbit_real_v1/`)
| 실행 | 결과 | 원인 |
|---|---|---|
| 14:10 coke250 이름 | 192 s, 원주 0°, 저장 650 | 제자리 맞춤 4.1° 남기고 회전 .057 rad/s에서 바퀴가 안 돎 → 라이다 .51 s 끊김으로 종료 |
| 14:14 coke250 이름 | 31 s, 원주 0°, 저장 116 | 같은 멈춤(3.6° 남음) → 제어 루프 .93 s 멈춤(사진 저장 1.2 s 멈춤과 겹침)으로 종료 |
| 14:31 초코에몽 세움 | 114.4°, 저장 110 | 사진 저장 6.8 s 멈춤과 겹쳐 제어 루프 4.27 s 멈춤 → sensor_stale로 종료 |

- 제어 루프 멈춤은 읽기·쓰기(모터 통신) 시간이 아니었다. SD 카드(97% 사용) 쓰기 멈춤과 시각이 겹친다.
  "로그 파일 쓰기가 막혀 루프가 멈췄다"는 유력한 설명이지만 직접 증명하지는 않았다. 촬영이 끝난 14:32:50에도 3.85 s 멈춤이 한 번 더 있었고 그 원인은 모른다.
- 14:31 실행에서 물품의 화면 위치가 260 → 110 px로 밀렸다. odom 방위는 90°를 유지했지만 카메라로 잰 방위는 92° → 104°.
  이대로면 SD 문제가 없어도 약 150~170°에서 물품이 화면 밖으로 나간다.
- TF로 잰 바닥이 약 4.1° 기울어 있다. 바닥 평면 기준으로 다시 재면 물품 높이 .117~.123 m(실제 .118). 전에 나온 잰 높이 .049 m는 이 기울기 때문이다.

## 제어 루프가 4.27 s 멈춘 동안 바퀴(Lv3 질문 1)
- 멈춤 구간은 약 1796621537.13~541.40(루프 로그에서 역산). 정지 명령(pi_exec STOP)은 537.72라서 멈춘 루프를 거쳐 모터로 갈 수 없었다.
- 라이다는 이 루프와 별개다. 뒤쪽 거리: 536.73 → 1.28, 537.77 → 1.36, 538.81 → 1.37, 541.40 → 1.37, 543.46 → 1.37 m.
  늦어도 538.8에는 서 있었다. 루프가 멈춘 뒤 간 거리는 속도 .04 m/s로 약 2~7 cm(537.13부터 늦어도 538.81까지). 멈춤 전후 거리 차 1.28 → 1.37은 멈추기 전 이동을 포함한다.
- 후보 펌웨어는 heartbeat가 500 ms 끊기면 바퀴 명령을 0으로 한다(`FW_GOAL_SYNC_AUDIT.md` F6, 팔은 토크·목표 유지). 관측과 맞지만, 실제 탑재 펌웨어가 그 소스와 같은지는 확인하지 않았다.
- 결론: 이런 멈춤 중에는 Ctrl+C도 모터로 바로 못 간다. 이번에는 펌웨어 쪽에서 선 것으로 보인다.
- 멈춤 동안의 사진·odom은 없다(마지막 사진 534.48).

## 로그도 SD에서 떼기 + 정지 부하 시험(Lv3 질문 2)
- `ros2_control_node`가 로그 파일을 SD에 열어 두고 있음을 확인(`/proc/<pid>/fd` → `~/.ros/log/ros2_control_node_*.log`).
- launch를 `ROS_LOG_DIR=/dev/shm/ros_log`로 다시 켜면 로그가 메모리로 간다. overlay는 종료 때 팔 토크를 유지한다.
- `orbit_simple_v2.py --still 120`: **바퀴·팔 명령 0**, 원주와 같은 저장·찾기 부하를 120 s 걸고 가장 긴 수신 간격을 잰다(모의에서 /robot_task 발행 0 확인).
- 통과 기준: 제어 루프 최대 < 300 ms, odom·joint_states 간격 < .30 s, 라이다 간격 < .40 s. 하나라도 넘으면 원주를 하지 않는다.

## 고친 것
1. ROI 자동(`--roi auto`, 기본): 바닥에서 솟은 물품 크기(높이 3~20 cm, 너비 2.5~24 cm, 거리 .35~.90 m) 덩어리가 **정확히 1개**일 때만 시작.
   0개·2개 이상이면 본 것을 출력하고 거부. `orbit_auto_roi.py`. 실물 110장 전부에서 하나로 찾음.
2. 대상 위치 보정: 약 1초마다 깊이로 다시 재서 한 번에 최대 3 cm 옮김. 10 cm 넘게 다르면 다른 물체로 보고 안 씀. 10초 동안 못 재면 정지.
3. 저장은 `/dev/shm`(메모리). 시작 전에 공간 확인. **전원을 끄면 사라지므로 끝나면 바로 PC로 복사.**
4. 제자리 맞춤: 8° 안이면 출발, 최소 .12 rad/s, 20초 제한.

팔 명령 0, 바퀴는 `/robot_task` twist만. 띠 검사·정지 조건·속도(.04 m/s)는 원본과 같다.

## 시험
```bash
python3 -m unittest test_orbit_simple test_orbit_simple_v2
```
```bash
bash run_orbit_mock_v2.sh /tmp/orbit_mock_v2
```

## 실행 — 지금은 정지 시험(A)만. **실제 원주는 B 승인 전 금지**
터미널 1 (Pi): launch를 Ctrl+C 한 번으로 끝내고(다 끝날 때까지 기다림, 전원·토크 유지) 1회만 다시 켬
```bash
ROS_LOG_DIR=/dev/shm/ros_log bash ~/p3_capture_runtime_v13l/start_capture.sh
```
터미널 2 (Pi): 안 움직이는 확인
```bash
source ~/p3_capture_runtime_v13l/capture_env.bash && cd ~/p3_capture_runtime_v13l && ROS_LOG_DIR=/dev/shm/ros_log python3 orbit_simple_v2.py --item chocoemong190_choco --orientation standing --obj-radius 0.02 --dry
```
터미널 2 (Pi): 정지 부하 시험(바퀴·팔 명령 0)
```bash
source ~/p3_capture_runtime_v13l/capture_env.bash && cd ~/p3_capture_runtime_v13l && ROS_LOG_DIR=/dev/shm/ros_log python3 orbit_simple_v2.py --item chocoemong190_choco --orientation standing --obj-radius 0.02 --still 120
```
Lv3 주의: launch를 다시 켤 때마다 팔이 조금씩 처질 수 있다(추정). 재시작은 1회만, 전후 joint1~4 차이 .02 rad 안이어야 함.

## 한계
- 자동 찾기는 품목을 구분하지 않는다. `--item`·`--orientation`은 사람이 맞게 넣는다.
- 세운 물품 110장(한 장소·한 품목)으로만 실물 확인. 누운 물품·투명 병·콜라는 실물 깊이로 아직 확인 안 함.
- 저장 사진의 `cam_to_odom`에는 4° 기울기와 odom 어긋남이 들어 있다. 치수·자세 정답으로 쓰지 않는다.
