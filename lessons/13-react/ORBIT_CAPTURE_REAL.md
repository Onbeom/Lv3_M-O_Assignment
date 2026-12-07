> 2026-12-03 最新: 좌표분리 `r6-logical-v2` / 새 v6 18파일 후보 검토 중. v4/v5를 실물 launch하지 않는다. raw−saved offsets를 URDF 기구각으로 사용하며 기존 영점 변경 없음. 원본 joint_states는 유지하고 RSP만 보정 topic을 받는다. controller raw 목표범위도 분리한 overlay3를 새 Pi 경로에서 빌드 중. SDK 실제 READ는 사용자 팔 지지 확인 전 보류. 아래 과거 raw 한계 표기는 좌표계 감사로 대체되며 R6_COORDINATE_FRAMES.md를 우선한다.

# 실제 원주 촬영 — 현재 로컬 구현 완료 검토 전 (2026-12-03)

**아직 촬영 실행 명령을 적용하지 않는다.** Pi 기존 launch는 사용자가 종료했다.
새 실행부와 14파일 후보는 PC 로컬에만 있다. 기본 실행은 읽기 점검이다.

## 순서

검토된 최신 후보 배포 → R6 현재 raw/URDF 기준·저장 자세·제어 확인 → SDK 카메라 K/TF/FK 일치 및 촬영 중 팔 전체 움직임의 몸마스크/충돌 외곽 확인 → 검토된 profile → 원주 촬영.
R1~R3 로컬 수정은 승인됐지만 Pi 구형 idle_query 실행기에는 아직 반영되지 않았다.
R6 launch는 project3_cameras=true, auto_home=false, arm_motion_enabled=false, calibration_confirmed=false가 기본이다.
검토된 수치/경로 없이 두 motion 인자를 true로 바꾸지 않는다.

## 구현

- `orbit_capture_ros.py`: ROS 센서·TF·Pi 상태 구독, ROI depth/위치/RGB histogram 연속성 확인, 초기 거리 유지 제어·원주 기록 연결. 단일 고립 대상이라는 실물 조건이 필요하며 이 추적기는 제품 인식기가 아니다.
- `orbit_capture_adapter.py`: probe → 실제 팔 도달 ACK → 바퀴 허가. 정지 출력과 실제 odom 정지는 별도 기록. `/robot_task`와 `/arm_task`만 발행.
- `orbit_protocol.py`: 세션·순번·status 순번, 최대 0.3초 monotonic lease, 종료 세션 재생 거부. Pi base와 arm은 만료 시 취소 latch. 외부 새 명령이 끼어들면 기존 원주를 취소한다.
- `orbit_r6_rig.py`: SimRig가 아닌 명목 R6 URDF FK/TF 비교와 **실물 검증된 전 자세 enclosing radius**에 의한 보수적 충돌 차단. 전체 scan의 NaN/너무 가까운 반환/불완전 범위는 차단. 검증된 self 각도·거리 구간만 제외한다. 기존 ±20도/0.22m 필터를 전체 외곽 안전 근거로 쓰지 않는다.
- `capture_products.py` Writer는 applied nonzero 바퀴 ACK가 있는 회차에서만 연결한다. 원본 RGB/깊이/관절/TF/ROI/제어/회차 정보를 저장한다. 배경 포함 장면이며 모든 픽셀이 제품이라는 주장은 하지 않는다.

최대 .04m/s·.15rad/s, 반경 .8m 고정 없음. 초기 optical Z와 실제 base 반경을 구분한다. signed 2π·시작점 복귀·깊이/반경 오차로 한 바퀴 완료를 판단한다. 팔 도달 때 바퀴를 기다리므로 연속 등속 원주보다 느릴 수 있다. 중단 latch 후 자동 재개하지 않는다.

## 현재 실물 blocker

1. 관측 raw [.75472,-.97254,1.34837,.33287] 중 j3/j4가 새 R6 여유 한계 밖. 저장 front=.7563/offsets=[.0245,.6243,.0276]는 존재하나 raw/논리/URDF convention 일치가 미검증이다. 영점을 임의로 다시 잡거나 목표를 clamp해서 우회하지 않는다.
2. 주행 자세 방향은 사용자가 이미 결정했다. 저장 home/ready/reach 키와 검증된 실제 목표·경로가 아직 없다. 사용자에게 방향 선택을 다시 묻지 않는다.
3. 기존 ~/self_mask.json은 R6 손목 변경 전 기록이다. 고정 자세의 마스크만으로 yaw가 변하는 팔 전체를 가렸다고 간주하지 않는다. 움직임 전 범위의 자기 가림 및 돌출 확인이 필요하다.
4. `orbit_profile_BLOCKED_EXAMPLE.json`은 차단 예제다. flags/radius를 임의로 채워 실행 인증서로 쓰지 않는다. 실측 검토 후 별도 새 profile을 만든다.
5. 실제 ROS subscribe/publish, Pi 배포·재시작·운동은 로컬 코드 승인과 별도 검토 대상이다.

## 검토 후 사용할 CLI 형식 (현재 실행 허가 아님)

Pi에서 최신 파일과 ROS 환경이 확인된 후 읽기 전용:

```bash
python3 ~/orbit_capture_ros.py
```

원주 실물 조건 승인 이후에만 다음 형식 사용. 아래 자리표시자는 실제 파일/선택 제품 ROI로 바꿔야 하므로 그대로 실행할 수 없다.

```text
python3 ~/orbit_capture_ros.py --execute --profile <검토된실측profile.json> --urdf <동일SHA의R6.urdf> --roi <x,y,width,height> --product can --orientation standing --seconds 1200
```

제품 중심을 초기 ROI로 골라 단일 제품만 두고, 3제품 × standing/lying = 6회. Ctrl+C는 해당 세션을 취소하고 정지 요청하며 재개하지 않는다. ROS가 죽으면 Pi lease가 별도로 만료된다. stale 관절로 팔 정지 hold를 보낼 수 없으면 `hold_unavailable`로 기록하고 실제 정지를 단정하지 않는다.

새 세션은 촬영 시작이 확인된 뒤 저장 디렉터리/summary/frames 확인 → 품질·주석 → 외관/합성자료 보완 → 학습·독립 평가 순으로 진행한다. 같은 회차의 인접 프레임은 train/평가에 나눠 넣지 않는다. 촬영 프로세스 소유 PID를 기록하고 다른 세션에서 중복 시작하지 않는다.
