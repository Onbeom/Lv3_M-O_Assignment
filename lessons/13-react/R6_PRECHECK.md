# R6 배포 전 점검 — 2026-12-02

목표: 손목 D435를 쓰는 R6에서 영점·저장 자세·초기 명령을 먼저 확인하고,
검증된 주행 자세로 몸 마스크를 다시 만든다. 현재 단계는 **문서·로컬 소스 분석**이다.
제품 코드 수정, Pi 연결, scp/pull/build, bringup 시작, 팔 보정·바퀴 회전은 실행하지 않았다.

검토: Codex 「Lv3 검토」(host `local`, 채팅 `01a2351c-0f42-75a2-8103-99d5d79373e5`)
1차 범위 승인 turn `01a23542-bdde-76b3-bd55-4193f9586f07`. 완성본 승인 turn `01a23545-9682-7f82-9041-2da1fd3cd54f`(문서·로컬 분석 및 사용자 읽기 명령 전달 한정). 승인 기록 갱신은 추가 재검토 없이 허용됨.

## 최신 관측: 우측 터미널 (2026-12-02)

사용자가 SSH 읽기 명령을 실행한 출력을 Codex 우측 터미널에서 확인했다.
정면 영점 `_j1_front=0.7563`, `_offsets=[0.0245,0.6243,0.0276]`이며,
파일에는 별도 home/ready/reach 키가 없다. STATUS에는 11/27 사진 영점 확인 완료도 있다.
**과거 확인 기록과 현재 저장값 존재 확인, R6 변경 후 현재 실물 일치 여부는 미검증**이다.
저장값만으로 영점 재보정이 필요하다고 단정하지 않는다. 주행 자세 방향 선택도 이미 완료했다.
남은 것은 새 자세의 관절값 적용·경로·시야 검증이며 사용자에게 방향 선택을 다시 묻지 않는다.

Pi HEAD `da12a584a6c95c4001335f87fc6a2f25e0171fe3`, 수정 파일5개(controller yaml,
control xacro, driver hpp/cpp, opencr.cpp). 출력만으로 수정 상세·R6 빌드·배포 완료를 알 수 없다.
Pi 홈 스크립트 버전과 현재 raw 관절값도 이 출력에 없다. 같은 명령을 재요청하지 않는다.

Pi도 로컬 기본 POSES를 사용한다는 **조건부** raw 계산:

| 자세 | raw joint1~4 | R6 여유 한계 초과 |
|---|---|---|
| home | [0.7563, -0.9755, 1.3243, 0.3276] | j3·j4 |
| ready | [현재 j1, -0.1755, 0.8243, 0.9276] | j3·j4, j1 별도 확인 |
| reach | [현재 j1, 0.3245, 0.8243, 1.0276] | j3·j4, j1 별도 확인 |

이는 현재 팔 위치를 측정한 값이 아니다. 이미 실행한 파일/상태 읽기 명령은 반복 요구하지 않고,
필요한 다음 자료(배포 스크립트·현재 관절값)를 별도 읽기 단계로 검토한다.

## 1. 소스에서 확인한 현재 상태

- `pi_all.launch.py`는 `project3_cameras:=true`를 robot.launch.py에 전달한다.
- R6 URDF는 D435를 link5→wrist_bracket에 장착하며 아래로 30° 기울인다.
  Pi 카메라 링크가 URDF에 있어도 실물 추가 장착은 하지 않는다는 사용자 결정을 유지한다.
- `arm_ik.py` 기본 LIM은 R6, `pi_pick_ik.py` RAW_LIM은 이를 복사한다.
  집기 시 `sync_limits()`가 raw 한계에서 offsets를 빼 논리 한계로 바꾼다.
- **`pi_arm_exec.py`는 아직 classic LIM**이다. 기본 home/ready/reach와
  `~/arm_poses.json`에서 덮어쓴 자세 모두 검증해야 한다.
- `load_poses()`는 파일의 자세로 기본값을 덮어쓴다. 코드 기본 POSES만 고치면 부족하다.
- 현 `move_arm()`은 한계 초과를 clamp한다. clamp된 위치를 성공한 목표로 취급하지 않는다.
  새 한계에 맞춘 목표 검사·초과 거부는 후속 코드 변경 및 검토 대상이다.

| joint | URDF raw 한계(rad) | arm_ik R6 여유 0.05 적용(rad, 반올림) |
|---|---|---|
| 1 | ±0.9π | -2.77743 ~ 2.77743 |
| 2 | -0.57π ~ 1.12 | -1.74071 ~ 1.07 |
| 3 | -0.3π ~ 0.25 | -0.89248 ~ 0.20 |
| 4 | -1.30 ~ 0.35 | -1.25 ~ 0.30 |

근거: `turtlebot3_manipulation_description/urdf/turtlebot3_manipulation.urdf.xacro`,
`open_manipulator_x.urdf.xacro`,같은 패키지의 `ros2_control/turtlebot3_manipulation_system.ros2_control.xacro`.
표의 반올림값은 설명용이며 실제 판정은 소스의 정밀값으로 한다.

## 2. 자동 시작도 동작 단계다

`pi_all`은 기본 12초 뒤 pi_arm_exec를 시작한다. 이 노드는 기본 `auto_home=True`로
첫 joint_states를 받은 약 1초 뒤 home과 그리퍼 중간 위치를 명령한다.
현재 잘못된 offsets/저장 home이 있으면 점검 전에 움직일 수 있다.

`auto_home=False`로 팔 자동 복귀를 꺼도 bringup 자체가 무동작이라는 뜻은 아니다.
`extras:=false`도 실행기만 제외한다. `robot.launch.py`는 ros2_control_node와
arm/gripper/diff_drive 컨트롤러 등을 `--activate-as-group`으로 활성화한다.
하드웨어 `on_activate()`는 관절값을 읽어 목표로 쓰고 바퀴 0·그리퍼 목표를 전송한 뒤
관절/바퀴 torque ON 및 프로파일·그리퍼 전류를 설정한다.
현재 위치 유지 의도여도 실제 장치가 움직이지 않는다고 보장하지 않는다.
끄는 경로 `on_deactivate()`는 토크를 끄므로 팔을 받칠 준비도 필요하다.

**이번 점검을 위해 꺼진 로봇을 새로 시작하는 명령은 제공/실행하지 않는다.**
이미 실행 중인 장치의 구독 명령도 기존 프로그램의 동작을 멈추지는 않는다.
후속 시작 설계는 자동 home 해제 전달·초기 controller/driver 목표·현재 raw 위치와
한계·팔 지지 조건을 함께 검토해야 한다. 지금 pi_all에는 auto_home 전달 인자가 없다.

## 3. 읽기 점검 자료 (사용자 실행용, 상태 변경 없음)

PC에서 Pi 저장 파일/변경 상태만 확인한다. 아래 명령은 아직 실행하지 않았다.
파일이 없거나 SSH가 안 되면 그 상태를 기록하며 새 파일/모델을 받지 않는다.

```bash
ssh pa23@pa23.local 'cat ~/arm_poses.json'
ssh pa23@pa23.local 'cd ~/waffle-mpx-lyrical && git status --short && git diff --stat && git rev-parse HEAD'
ssh pa23@pa23.local 'sed -n "1,115p" ~/pi_all.launch.py'
ssh pa23@pa23.local 'sed -n "25,85p" ~/pi_arm_exec.py'
ssh pa23@pa23.local 'sed -n "15,32p" ~/arm_ik.py'
```

기존 bringup이 이미 켜져 있고 사용자가 상태를 확인할 때만, PC의 새 터미널에서 구독한다.
ROS daemon은 사용하지 않는다. 명령 실패/timeout은 관절이 정상이라는 증거가 아니다.

```bash
cd ~/waffle-mpx-lyrical
source tools/lyrical_env.bash && export ROS_DOMAIN_ID=23
timeout 8s ros2 topic echo /joint_states --once --no-daemon
timeout 8s ros2 topic echo /arm_status std_msgs/msg/String --once --no-daemon
```

필요 자료: raw joint1~4, arm_status offsets·joints·pose·busy, 저장 파일 전체,
손목 D435 장착 상태 및 현재 자세 사진. 주행 자세는 앞 바닥부터 넓게 보는 사용자 선택을 따른다.
이 자료 없이 offsets 0 또는 과거 j3 offset 0.62를 현재값으로 확정하지 않는다.

## 4. 논리값과 raw 값을 구분한다

저장 자세는 논리 관절값이다. offsets = [`_j1_front`, `_offsets`의 3개]이며
각 목표는 **raw = 논리 + offsets**로 검사한다.
ready/reach 명령의 joint1은 이 합 대신 **현재 raw joint1**을 유지한다.
home과 그 외 저장 이름은 합산값을 사용한다.

| 코드 기본 자세 | 논리 joint1~4 | offsets=0일 때 R6 여유 한계 판정 |
|---|---|---|
| home | [0, -1.0, 0.7, 0.3] | 불합격: j3 |
| ready | [0, -0.2, 0.2, 0.9] | 불합격: j4, j1은 실제 현재값 검사 필요 |
| reach | [0, 0.3, 0.2, 1.0] | 불합격: j4, j1은 실제 현재값 검사 필요 |

과거 기록의 j3 offset=0.62가 여전히 맞다면 raw j3는 home 1.32,
ready/reach 0.82라 모두 상한을 넘는다. 실제 파일/상태로 다시 계산해야 한다.
검사 순서: 파일 형식·유한 숫자·길이 4 확인 → 현재 raw 관절 검사 →
저장/기본 자세 합산 및 ready/reach 예외 → 모든 목표의 초과 관절·초과량 기록.
한계 초과는 **불합격**이며 clamp로 바꾼 값을 승인하지 않는다.

목표가 한계 안이어도 현재 위치부터 그 목표까지의 경로에 바닥·브래킷·차체 충돌이
없는지는 별도 검증한다. FK/IK 도달 가능은 충돌 없음·카메라 시야·유지 토크의 증명이 아니다.
home/ready/reach 수치를 임의로 확정하지 않고 실물 관측 뒤 후속 검토한다.

## 5. 후속 보정·배포 (현재 실행 대상 아님)

1. 현재 `arm_poses.json`, 배포할 Pi 홈 스크립트 및 저장소 변경분을 별도 백업한다.
   `set_zero`·`clear_zero`·`save`는 파일/영점을 바꾸므로 읽기 점검과 분리해 검토한다.
2. PC와 Pi의 실제 git diff/HEAD를 비교한다. 기존 드라이버 write 감소 수정과
   Pi opencr.cpp 오른쪽 바퀴 부호 교정을 보존한다. fetch/ff-only 가능 여부는 실제
   변경을 확인한 후 판단하며, 충돌 우회를 위한 reset/checkout으로 덮어쓰지 않는다.
3. R6 LIM 공유, 저장/기본 목표 검사, 시작 제어 및 Pi 속도 변경을 구체 패치로 검토한다.
   승인 후에만 scp·허용된 fetch/ff-only·필요 패키지 빌드·시작 명령을 확정한다.
   현재 1차 승인은 이 배포 작업을 포함하지 않는다.
4. 사용자와 영점 확인·주행/ready/reach·집기 자세를 검증한다. 작은 동작부터
   실제 경로와 카메라 시야·라이다 가림·차체 밖 돌출을 확인하고 5분 유지한다.
   손목 시점이 바뀌므로 차체 카메라 시연 모델을 그대로 실물 성능 근거로 쓰지 않는다.
5. 검증된 주행 자세로 새 마스크 파일을 capture/check/compare한다.
   기존 `~/self_mask.json`·`_b.json`을 덮어쓰지 않고 새 이름을 사용한다.
   90° 회전은 읽기 점검이 아니며 `/robot_task`로만, 승인된 회전 0.20 rad/s
   (재방문 0.15) 설정을 먼저 확인한다. 구체 명령은 후속 검토 후 제공한다.
   `SLAM_NEW_MAP.md` 3절의 기존 파일명/회전 명령은 현재 단계에서 실행하지 않는다.

## 6. 다음 분야로 넘기는 조건

- Nav2: 설치도 수거/수거함 각 3곳의 접근 자세·좌표 변환·테이프 keepout을 검토하고
  도메인 77/78 모의부터 진행한다. 운반은 차체 폭 전체가 카메라로 확인된 기주행 경로만.
  단순 역순 경유점은 Nav2가 중간을 새로 계획할 수 있어 이 규칙을 단독 보장하지 못한다.
- PC: R1 취소 대기 전역 유지, R2 요청/취소 ID 유휴 ACK(정리·늦은 stop 뒤 수락 가능 시점),
  ACK 이력 보존, R3 질문 completed:true 이후 응답의 원자적 소비 + 위임 속도/대기 시간.
  13/13 기존 시험 기록과 별개로 미해결 경합 회귀 시험 및 메시지 재검토가 필요하다.
- 합성: v2 범위 수치/확정 물품/실물 사진 대기. 기존 v1·메시·난수 순서를 보존한다.

최신 관측/확정 물품·문서 정리 승인: 완성본 승인 turn `01a2355e-2a1a-7221-a134-92dd698d9a97`(문서·관측 분석 한정, 승인 기록 갱신 추가 재검토 불필요). 상세 STATUS 0-I.

## 2026-12-03 오프라인 보강 (검토 전)

팔 자세 수치 감사 도구는 `arm_pose_audit.py`이며 읽기 전용 범위 승인/5시험 완료다.
어떤 수치가 한계에 들어와도 `may_execute=false`를 유지한다.
로컬 명목 URDF FK 교차검사와 과거2613프레임의 R6 한계 차이 감사는
`VLA_R6_CONNECT_PLAN.md`를 참조한다. 이 결과는 과거 영점 사진/저장값 확인을 취소하는 것이 아니며,
현재 raw↔logical·SDK optical TF·실물 주행 자세 경로 검증을 대신하지 않는다.
사용자가 고른 주행 시야 방향은 이미 확정돼 있다. 같은 방향을 다시 묻지 않는다.
