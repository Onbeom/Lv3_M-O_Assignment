# R6 다음 배포 단계 (2026-12-03)

원주 v4 로컬완성 승인 `01a239ef-d6cc-7ec0-9791-dd260bec58f9`.
Pi 새 비활성 경로 `/home/pa23/p3_orbit_stage_v4_20261203`: 15 SHA/AST 및 numpy/rclpy/tf2_ros/PIL/launch/ament 존재 확인. 홈교체·import/launch·운동0.
Pi source/installed description/bringup은 R6 미지원이라 launch 파일만 교체하면 적용되지 않는다.

로컬 `artifacts/r6_overlay_candidate_v1`은 description/bringup 2패키지 + CMake가 요구하는 공식 ../tools 3파일이다. Pi 기존 hardware YAML과 ros2control 첫 hardware block은 byte 그대로 보존, 팔 profile 8/38, 초기state 동일검사. OpenCR/하드웨어코드·ELF·원본repo·홈파일은 건드리지 않는다. 별도prefix에서 xacro만 확장해 R6 한계/8·38 보존을 확인했다.

검토 순서: overlay 완성검토 → Pi 새 source/build/install/log 경로에만 복사/2개패키지 단일병렬 CMake build → 비활성 installed경로/URDF 증명 → 실제 시작 절차검토. 기존 shell startup나 underlay install에는 쓰지 않는다. 이 문서의 build 단계는 아직 실행 허가가 아니다.

실제 R6 확인 전제: 마지막 관측 raw j3=1.348/j4=.333이 새 여유상한 .20/.30 밖. 재부팅 후에는 값이 바뀔 수 있다. 저장 offsets 존재·주행시야 방향 선택은 이미 확인됐다. zero/clamp/새home 창작 금지. body mask는 R6/촬영 중 팔 범위 확인 후다.

`extras=false`도 hardware on_activate→현재목표쓰기·토크ON을 막지 못한다. 현 hardware.write에는 active_ 방어가 없으므로 controller_manager inactive만으로 무출력을 단정하지 않는다. 토크 없는 현재값 읽기는 별도 전용 read-only serial 요청만 쓰는 도구/실행계획을 먼저 검토한다. 임의 cm 시작으로 관절을 확인하지 않는다.
