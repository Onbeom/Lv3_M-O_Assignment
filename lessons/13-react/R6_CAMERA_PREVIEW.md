# 토크 OFF 상태에서 손목 카메라 미리보기

Lv3 승인 01a23b26-3e88-75d3-9738-5e3c7c74c8f2. 카메라 단독/압축relay/PC viewer만. 로봇bringup·controller·팔실행기·토크ON·원주 제외. 팔·차체지지/기존OFF상태 유지. 이미 카메라나 구형launch가 있으면 중복시작하지 않는다. 세 명령은 각기 별도 터미널 foreground 실행, 종료는 해당창 Ctrl+C만.

Pi 터미널2:
```bash
export ROS_DOMAIN_ID=23 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export ROS_STATIC_PEERS="${SSH_CONNECTION%% *}"
unset ROS_LOCALHOST_ONLY
ros2 launch realsense2_camera rs_launch.py camera_namespace:=/ camera_name:=camera enable_color:=true enable_depth:=false enable_infra:=false enable_infra1:=false enable_infra2:=false enable_gyro:=false enable_accel:=false publish_tf:=false initial_reset:=false rgb_camera.color_profile:=640,480,30
```

Pi 터미널1(현재 pa23 SSH 안인지 프롬프트 확인):
```bash
source ~/waffle-mpx-lyrical/install/setup.bash
export ROS_DOMAIN_ID=23 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export ROS_STATIC_PEERS="${SSH_CONNECTION%% *}"
unset ROS_LOCALHOST_ONLY
cd ~/p3_capture_release_v12_20261203
python3 -B pi_cam_relay.py --ros-args -r /camera/color/jpeg:=/camera/color/image_raw/compressed
```

PC 터미널3:
```bash
cd ~/waffle-mpx-lyrical
source tools/lyrical_env.bash
export ROS_DOMAIN_ID=23
unset ROS_LOCALHOST_ONLY
ros2 run rqt_image_view rqt_image_view
```

화면 상단에서 /camera/color/image_raw/compressed 또는 /camera/color/image_raw (compressed)를 선택한다. 화면이 실제로 갱신되는지 확인한 뒤 배치. 제품은 화면 중앙 근처, 바닥과 제품 전체가 보이고 팔/그리퍼가 시야를 크게 가리지 않게, 케이블당김/바닥접촉 없이 팔을 계속 지지하며 조정한다. 정확한 각도는 아직 지정하지 않는다. 화면만으로 R6한계/전체스윕 검증 완료가 아니다.

배치 후 Pi 터미널1 relay만 Ctrl+C하고 아래 snapshot1회(기승인), 팔지지 계속:
```bash
python3 -B r6_pose_operator.py snapshot
```
실패 재시도금지. 결과 회수 후 launch/토크ON 별도검토. release 반복금지. 카메라 미리보기는 촬영 데이터 저장/원주 실행이 아니다.
