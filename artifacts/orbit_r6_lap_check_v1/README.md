# R6 원주 1바퀴 시뮬레이션 점검 (2026-12-04, 사용자 질문 계기)
- 기구학 시뮬레이션만. 로봇·ROS 없음. 실행: `cd lessons/13-react && TD=<대상 거리 m> python3 ../../artifacts/orbit_r6_lap_check_v1/r6_lap.py`
- 스크립트는 rig.body_radius와 joint1 한계를 시험용으로 바꾼다(실제 프로파일 아님).
- 결과 1: joint1을 LIM_CAPTURE(read3 ±10°, 프로파일 0~0.2 rad)로 묶으면 1.2초 만에 `gaze_joint_limit`, 진행 0°.
  joint1을 넓히면 컨트롤러가 joint1을 약 1.49 rad(≈85°)까지 돌린다 → 원주에는 옆을 보는 joint1이 필요하다.
- 결과 2: read3 카메라는 높이 0.427 m에서 59° 아래를 본다. 광축이 바닥과 만나는 곳은 차체 중심에서 약 0.19 m.
  `vertical_gaze` 허용 0.2 rad 안에서 대상은 약 0.30 m 이내여야 하는데, 차체 여유(반경 .268+.03=.298 m) 밖이어야 하므로 사실상 대상 거리가 없다.
- 결론: read3는 원주 촬영 자세로 쓸 수 없다. 옆을 보는 joint1(약 ±90°)과 덜 숙인 j2~j4로 촬영 자세·LIM_CAPTURE·FCL·이동 계획·v13c를 다시 만들어야 한다.
