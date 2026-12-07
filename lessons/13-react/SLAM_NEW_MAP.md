# 새 맵 자율 SLAM 한 번에 돌리기 (실물)

새 맵 이름을 `NEW`라고 한다(예: `p3_map`). 결과: `~/NEW.pgm · .yaml · .pbstream · _raw.npz`.
새 세션에는 "새 맵 `NEW`로 SLAM 끝났다(또는 하자)"만 주면 된다. 진행 기록은 `.claude/STATUS.md` 0-A0절.

## 0. 시작 전 확인

- 받침대·수거함을 맵에 놓은 상태에서 SLAM한다. 단, 받침대(7 cm)와 수거함 앞턱(2.5 cm)은 라이다에 안 보인다 → 나중에 지도에 직접 그려 넣는다.
- 로봇은 시작 구역에, 주변 0.5 m가 빈 곳에 둔다. 팔은 home(접은 자세).
- **팔이나 몸에 뭔가 달았으면(그리퍼 카메라 등) 몸 마스크를 다시 만든다** → 3절.

## 1. Pi (터미널 1개)

한 번만 해 두면 아래 '환경'·'Wi-Fi 절전 끄기' 줄은 생략 가능: `~/.bashrc`에 환경 줄 추가 + `wifi-powersave-off.service`(STATUS 0-A0 참고).
확인: `echo $ROS_DOMAIN_ID`가 23, `iw dev wlan0 get power_save`가 off.

```bash
source ~/waffle-mpx-lyrical/install/setup.bash && export ROS_DOMAIN_ID=23 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET && unset ROS_LOCALHOST_ONLY
```
```bash
sudo iw dev wlan0 set power_save off      # 재부팅마다 다시(안 하면 /scan이 몰려 와 SLAM이 흔들림)
```
```bash
date                                      # PC 시각과 몇 초 안인지. 크게 틀리면 sudo date -s "YYYY-MM-DD HH:MM:SS"
```
```bash
ros2 launch ~/pi_all.launch.py 2>&1 | tee ~/pi_all_$(date +%m%d_%H%M).log
```
시작 때 `There is no status packet` 1회는 IMU 보정 중 원래 나오는 것(무시). 그 뒤에 또 나오면 멈추고 확인.

## 2. PC — 환경과 점검 (터미널 A)

```bash
cd ~/waffle-mpx-lyrical/lessons/13-react && source ../../tools/lyrical_env.bash && export ROS_DOMAIN_ID=23
```
```bash
ros2 node list | grep -iE 'carto|amcl|map_server'      # 아무것도 안 나와야 함(옛 Cartographer·Nav2가 남아 있으면 끄기)
```
```bash
ros2 topic hz /scan                                     # 약 10 Hz, 몇 초 보고 Ctrl+C
```
```bash
ros2 topic hz /odom                                     # 약 13~14 Hz(드라이버 패치 후)
```
```bash
ros2 topic info /robot_task                             # Subscription count 1 이상(pi_exec_cont)
```

## 3. 몸 마스크 확인 (터미널 A, 로봇 정지·주변 0.5 m 비움)

```bash
python3 self_mask.py check ~/self_mask.json             # '합격(0%)'이면 그대로 씀
```
불합격이거나 팔·몸에 뭔가 달았으면 새로 만든다:
```bash
python3 self_mask.py capture --out ~/self_mask.json
```
```bash
ros2 topic pub --once /robot_task std_msgs/msg/String "{data: '{\"action\":\"left\",\"value\":90,\"then\":\"stop\"}'}"
```
```bash
python3 self_mask.py capture --out ~/self_mask_b.json && python3 self_mask.py compare ~/self_mask.json ~/self_mask_b.json
```
compare가 '합격'이어야 함. 시작 자리가 구석이라 capture가 '덜 비움'으로 거부되면, 트인 곳에서 만들고 시작 구역으로 옮겨도 된다(마스크는 몸만 담음).

## 4. Cartographer + rviz (터미널 B, C)

```bash
cd ~/waffle-mpx-lyrical/lessons/13-react && source ../../tools/lyrical_env.bash && export ROS_DOMAIN_ID=23
ros2 launch turtlebot3_manipulation_cartographer cartographer.launch.py start_rviz:=false   # rviz는 아래 우리 설정으로
```
```bash
cd ~/waffle-mpx-lyrical/lessons/13-react && source ../../tools/lyrical_env.bash && export ROS_DOMAIN_ID=23
rviz2 -d lidar_explore.rviz      # 노랑=목표, 하늘색=경로(주황=좁은 길), 빨강=프런티어, 초록=경유점
```

## 5. 자율 SLAM (터미널 A)

먼저 안 움직이고 목표·경로 선택만 확인(10~20초 보고 Ctrl+C):
```bash
python3 lidar_explore.py --dry --self-mask ~/self_mask.json --map-out ~/NEW_dry
```
실제 실행(사람이 옆에서 지켜봄):
```bash
python3 lidar_explore.py --self-mask ~/self_mask.json --map-out ~/NEW
```
- 실행 중 키: `p`+Enter 일시정지/재개, `r` 지금 복귀 시작, `q` 끝내고 저장, `s` 지금 스냅샷. Ctrl+C = 정지+스냅샷.
- 첫 줄 근처에 `몸 마스크 …: ±60° 안 최대 무시거리 0.120 m, 좁은 길 하한 0.152 m → 좁은 길 near_stop 0.23` 가 나와야 함.
- 순서: 제자리 한 바퀴 → 프런티어 탐색 → '프런티어 없음' 3번 → 확인 회전 → 다시 확인 → 경유점 되짚어 시작점 복귀 → 지도 저장.
- 걸리면(멈춤·같은 자리 흔들림) `p`로 세우고 rviz 보고 판단. 위험하면 Ctrl+C(Pi도 0.6 s 안에 멈춤).

## 6. 끝난 뒤

```bash
ls -l ~/NEW.*  ~/NEW_raw.npz
```
```bash
python3 request_log.py latest        # 지표: near_stops·oscillations·blocks·spin_skips·turn_*·no_motion·slam_jumps
```
rviz나 이미지 뷰어로 `~/NEW.pgm`을 보고 빠진 곳(미탐색)이 있으면 이어 그리기:
```bash
# Cartographer(터미널 B) 먼저 끄고
ros2 launch carto_continue.launch.py state:=$HOME/NEW.pbstream
```
```bash
python3 carto_start_traj.py --npz ~/NEW_raw.npz      # 로봇이 끝난 자리 그대로일 때(옮겼으면 --pose x y yaw)
```
```bash
python3 lidar_explore.py --self-mask ~/self_mask.json --map-out ~/NEW2
```

## 7. 끄기

1. PC: lidar_explore·rviz·Cartographer 끄기(Ctrl+C).
2. 팔 home: `ros2 topic pub --once /arm_task std_msgs/msg/String "{data: '{\"action\":\"home\"}'}"`
3. Pi: 팔 받치고 Ctrl+C → `sudo shutdown -h now`.
