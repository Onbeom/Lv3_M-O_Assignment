> 2026-12-04 정정: 현재 사용자는 v13k를 실행 중입니다. 카메라 launch 앞에 `PYTHONPATH="$HOME/p3_capture_release_v13k${PYTHONPATH:+:$PYTHONPATH}"`를 붙여야 합니다. 아래 v13j 과거 명령을 혼용하지 마세요. ROI의 X,Y,W,H는 실행할 값이 아닙니다. PC 뷰어를 재실행하고 두 모서리를 클릭하면 실제 숫자가 든 측정 명령이 출력됩니다. 그 명령은 Pi의 현재 릴리스 폴더(v13k)에서 실행하세요. 측정 성공·measure.json 존재를 확인한 뒤에만 복사/build를 이어갑니다.

# 원주 촬영 명령 v13i (12-04, 팔 B 자세·토크 ON 상태에서 시작)

터미널 1 = PC, 터미널 2 = Pi(빈 셸), 터미널 3 = Pi(촬영 실행용).
카메라는 촬영 실행(launch)이 직접 띄운다. 따로 rs_launch를 띄우지 않는다.

Pi 셸 공통 환경(터미널 2·3에서 한 번씩):
```bash
source /opt/ros/lyrical/setup.bash && source ~/waffle-mpx-lyrical/install/setup.bash && source ~/p3_r6_frames_v3_20261203/install/setup.bash && source ~/p3_capture_overlay_v2/install/setup.bash && export ROS_DOMAIN_ID=23 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_STATIC_PEERS="${SSH_CONNECTION%% *}" PYTHONPATH=$HOME/p3_capture_release_v13j:$PYTHONPATH && unset ROS_LOCALHOST_ONLY
```

1. 터미널 3: `fuser -v $(readlink -f /dev/opencr)` 출력 없음 확인 → 측정용 실행
   `ros2 launch ~/p3_capture_release_v13j/pi_capture.launch.py orbit_profile_file:=none orbit_profile_sha256:=none arm_motion_enabled:=false calibration_confirmed:=false`
2. 터미널 1: `cd ~/waffle-mpx-lyrical && source tools/lyrical_env.bash && export ROS_DOMAIN_ID=23 && unset ROS_LOCALHOST_ONLY && python3 lessons/13-react/view_jpeg.py`
   - 제품 1개를 로봇 왼쪽(카메라가 보는 쪽) 약 0.5 m에 세워 화면 가운데. 제품 주변 약 0.9 m, 로봇 주변 0.5 m 비움. 두 모서리 클릭 → ROI.
3. 터미널 2: `python3 ~/p3_capture_release_v13j/make_capture_profile.py measure --out ~/p3_capture_measure_1 --roi X,Y,W,H` (8초, 로봇·제품 정지)
4. 터미널 1:
   `mkdir -p ~/p3_capture_measure && scp -r pa23@pa23.local:~/p3_capture_measure_1 ~/p3_capture_measure/`
   `python3 lessons/13-react/make_capture_profile.py build ~/p3_capture_measure/p3_capture_measure_1 --urdf artifacts/pi_capture_release_v13j/r6.urdf --poses arm_poses.json --out ~/p3_capture_measure/capture_profile.json`
   `scp ~/p3_capture_measure/capture_profile.json pa23@pa23.local:~/p3_capture_release_v13j/ && sha256sum ~/p3_capture_measure/capture_profile.json`
5. 터미널 3: Ctrl+C 1번(“arm torque kept ON” 확인) → fuser 확인 → 촬영용 실행
   `ros2 launch ~/p3_capture_release_v13j/pi_capture.launch.py orbit_profile_file:=$HOME/p3_capture_release_v13j/capture_profile.json orbit_profile_sha256:=<4의 SHA> arm_motion_enabled:=true calibration_confirmed:=true`
6. 터미널 2: 원주 1회
   `python3 ~/p3_capture_release_v13j/orbit_capture_ros.py --execute --profile ~/p3_capture_release_v13j/capture_profile.json --urdf ~/p3_capture_release_v13j/r6.urdf --roi X,Y,W,H --product can --item coke250 --orientation standing --key-views 30 --seconds 1200`
   - 회차 사이 60 s 이상 쉼. 위험하면 Ctrl+C(그 회차 정지).
   - item/product: coke250=can, pokeball_soda220_label·_nolabel=pet, chocoemong190_choco·_matcha=pack. orientation standing/lying.
7. 끝: 터미널 3 Ctrl+C 1번 → fuser 확인 → 터미널 2에서
   `cd ~/p3_capture_release_v13j && python3 -B r6_capture_move.py execute --kind fold --plan move_plan_fold_B.json --plan-sha256 8b762293b6f9091001eb89845990b4178f2230b5ee78babc1163546b2f19b49e`
   → `folded_on_support` 뒤에만 전원 OFF.
