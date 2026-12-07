# ros2_control mock 시험 결과 (Lv3 L3-02 (iv), 2026-12-04, Claude)

PC Lyrical `mock_components/GenericSystem`, ROS_DOMAIN_ID=77, LOCALHOST 탐색. 원본 xacro·source·install은 바꾸지 않았다.
`make_urdf.py`가 원본 xacro(`project3_cameras:=true use_fake_hardware:=true`)로 URDF를 만들고, 이 폴더의 사본에서만 팔 초기 상태값을 바꾼다.
- 촬영 자세 raw: read3 logical + 저장 영점 = [0.836, −0.790, 0.2976, 1.6828].
- `CMDINIT=1`: 실제 플러그인 on_activate(188행)처럼 position 명령 초기값을 현재값으로 채운다.

모든 프로세스는 `timeout`으로 스스로 끝난다. 재현:
```bash
cd artifacts/ros2_control_mock_v1 && POSE=capture CMDINIT=1 ./run_mock.sh observe
```

| 경우 | 결과 |
|---|---|
| 촬영 자세, 명령=현재값 (`run_observe_capture_cmd1`) | 첫 update에서 controller_manager가 **"Joint position is out of bounds: joint3 0.2976 > 0.25"** 예외를 낸다. arm_controller는 비활성화되어 unconfigured가 된다. diff_drive_controller와 joint_state_broadcaster는 active를 유지한다. 12 s 동안 팔 상태는 1.6828/0.2976 그대로였다. 명령 한계 강제(JointSaturationLimiter, "Enforcing command limits is enabled")가 켜져 있지만 명령을 0.35/0.25로 자르지 않았다. |
| 한계 안 자세 + 궤적 (양성 대조, `run_below_inside_cmd0/1`) | q4 0.2 → 0.3으로 따라감. mock이 명령을 상태로 반영함을 확인했다. 따라서 위의 "상태 그대로"는 유효한 관측이다. |
| (무효) 앞선 hold/nudge/below 실행 | spawner에 `--param-file`이 빠져 arm_controller가 뜨지 않았다. 결론에 쓰지 않는다. |

## 6개 항목 판단

1. **한계 적용:** Lyrical은 URDF `<limit>` 밖 실제 위치를 "하드웨어 고장 가능"으로 보고 **arm_controller를 끈다.** mock에서는 명령을 잘라 튀게 하지 않았다. 결과적으로 촬영 자세에서는 원본 bringup으로 팔 명령(`/arm_task` → JTC)을 받을 수 없다. orbit Coordinator는 `/arm_task orbit_probe/orbit_joints`의 ack를 요구하므로 **원주 촬영이 시작 단계에서 멈춘다.**
   → 대책 후보: Pi의 **새 격리 overlay**에서 촬영용 URDF(관절 `<limit>`·command min/max = LIM_CAPTURE를 raw로 바꾼 값)로 bringup한다. 원본 install은 그대로 둔다. 같은 mock 절차로 "촬영 자세 → controller 유지·명령 불변"을 먼저 시험한다.
2. **F2 경로:** 실제 플러그인은 on_activate에서 명령을 현재값으로 채운다(188). 첫 write()는 `sent_once_=false`로 그 값을 커밋한다(201·313~322). mock 결과대로 한계 강제가 값을 바꾸지 않으면 커밋 값은 현재각이다. 다만 실제 플러그인 경로의 한계 강제는 mock과 같은 ResourceManager 코드이며, 실제 하드웨어로 시험한 것은 아니다.
3. **orbit 중 팔 명령:** 현재 orbit 설계는 `/arm_task`를 쓴다(`orbit_capture_adapter.py` 31·82·87행). "팔 명령 0회"는 현재 코드에서 성립하지 않는다. 1번의 overlay가 있으면 orbit_joints는 현재 자세 유지 명령이 된다. 팔을 아예 쓰지 않는 모드는 별도 설계가 필요하다.
4. **⚠ 꺼질 때 토크 OFF:** on_deactivate(230)와 on_activate 실패(197)가 `joints_torque(OFF)`를 보낸다. 촬영 자세에서 bringup을 Ctrl+C로 끄면 **팔이 떨어진다.** 그런데 접기(`r6_capture_move --kind fold`)는 직렬 포트를 혼자 써야 하므로 bringup을 먼저 꺼야 한다. 이 순서가 서로 충돌한다. 대책 후보(Lv3 판단 요청):
   - (a) 격리 overlay 플러그인 사본에 "deactivate 때 팔 토크 유지" 매개변수를 넣는다. 원본 source/ELF는 건드리지 않는다.
   - (b) bringup 안에서 접기를 수행한다. 1번 overlay가 있으면 JTC로 접기 계획 경유점을 보낼 수 있다. 그 뒤 bringup을 끄면 받침 위에서 토크 OFF가 된다.
   - (c) 자기 PID에 SIGKILL을 보내 on_deactivate를 건너뛴다. heartbeat가 끊겨도 팔은 유지된다(F6). 정상 경로로 쓰기에는 부적합하다.
   - mock으로는 실제 토크 OFF를 재현할 수 없다. 플러그인 코드 행으로만 확인했다.
5. **heartbeat 끊김(F6):** 후보 펌웨어 619행에 따르면 연결이 false일 때 바퀴 명령만 0이 되고 팔은 토크와 goal을 유지한다. mock으로는 시험할 수 없다.
6. **직렬 포트 인계 순서:** `r6_capture_move` 종료 → `fuser $(readlink -f /dev/opencr)`가 비었는지 확인 → bringup. 역순(bringup → 접기)은 4번 문제 때문에 지금은 성립하지 않는다. 4번 대책이 정해질 때까지 **4~5단계(원주)는 진입 금지**다.

## 7. Pi 실제 launch 인자 대조 (Lv3 L3-03 요청, 12-04 추가)

Pi 실행 경로는 `artifacts/pi_capture_release_v12/pi_all.launch.py`이다. 이 파일은 overlay v3(`/home/pa23/p3_r6_frames_v3_20261203`)의 `robot.launch.py`를 다음 인자로 부른다.
- `mode:=hardware`, `opencr_port`(기본 /dev/opencr), `project3_cameras:=true`
- `rsp_joint_states_topic:=/joint_states_urdf`, `capture_frame_profile:=r6-logical-v2`
- `arm_offset_j1..4` = `~/arm_poses.json` 저장 영점 [.7563, .0245, .6243, .0276]

앞 절의 mock은 **원본 xacro**를 썼다. 원본에는 영점 인자가 없다. 그래서 overlay v3 xacro와 같은 영점 인자로 다시 돌렸다.
- `SRC=overlay_v3`: `make_urdf.py`가 overlay v3 `prefix`를 AMENT 경로 앞에 붙이고 `arm_offset_j*`를 넘긴다.
- 실행: `SRC=overlay_v3 POSE=capture CMDINIT=1 ./run_mock.sh observe` → `run_observe_capture_cmd1_overlay_v3/`
- `use_fake_hardware`만 다르다. 하드웨어 블록이 mock으로 바뀔 뿐이고, 한계 계산식은 같은 xacro 경로를 지난다.

**결과: 실제 적용 한계는 두 한계의 교집합이었다.**
- 영점이 들어가지 않은 URDF `<limit>`(논리각)과, 영점만큼 옮긴 command min/max(raw)의 교집합이다.
- controller_manager 로그의 JointSaturationLimiter 값과 확인 방법:

| 관절 | URDF `<limit>` (영점 미반영) | command min/max (+영점, raw) | 실제 limiter (raw) | 논리각으로 환산 |
|---|---|---|---|---|
| joint1 | ±2.8274 | −2.0711 ~ 3.1416 | −2.0711 ~ 2.8274 | −2.827 ~ 2.071 |
| joint2 | −1.7907 ~ 1.12 | −1.7662 ~ 1.1445 | −1.7662 ~ **1.12** | −1.791 ~ 1.0955 |
| joint3 | −0.9425 ~ 0.25 | −0.3182 ~ 0.8743 | −0.3182 ~ **0.25** | −0.9425 ~ **−0.374** |
| joint4 | −1.3 ~ 0.35 | −1.2724 ~ 0.3776 | −1.2724 ~ **0.35** | −1.300 ~ 0.322 |

- 촬영 자세 raw q3 0.2976 > 0.25이므로 같은 예외가 난다. arm_controller는 비활성으로 바뀐다. diff_drive와 jsb는 active를 유지한다. 원본 xacro mock과 결론이 같다.
- q4는 raw 1.6828이 어느 한계(0.35 / 0.3776)보다도 크다. 영점 인자와 관계없이 원본·overlay v3 모두 촬영 자세를 받지 못한다.
- **⚠ 집기 경로에도 기존 결함이 있다.** overlay v3에서 joint3 논리 상한이 R6의 0.25가 아니라 **−0.374**로 줄어든다. URDF `<limit>`이 영점 없이 raw 상태와 비교되기 때문이다. q2와 q4의 상한도 0.025~0.028 rad씩 줄어든다. 이 결함은 이번 촬영 작업과 별개다. 기록만 하고 고치지 않았다. Lv3에 보고 대상이다.
- **촬영 overlay 설계 반영:** URDF `<limit>`과 command min/max를 **둘 다** LIM_CAPTURE raw(논리 + 저장 영점)로 같게 둔다. 그래야 교집합이 의도한 한계와 같아진다. 시험에서는 controller_manager 로그의 limiter 값이 LIM_CAPTURE raw와 같은지 확인한다.
- RSP는 `<limit>`을 쓰지 않는다. 따라서 촬영 URDF의 `<limit>`이 raw 값이어도 TF에는 영향이 없다. 단, 이 URDF는 MoveIt이나 IK에 쓰지 않는다. 집기 경로는 overlay v3 그대로 둔다.

## 8. ⚠ 정정 (12-04, 실제 플러그인 + Pi 설치 yaml로 pty 시험)

위 1번과 7번의 "원본 bringup은 촬영 자세에서 arm_controller를 끈다"는 **실제 Pi 설정에서는 틀린 결론이다.**
- Pi 설치 `hardware_controller_manager.yaml`(SHA bd07834c…, `protected.json`과 같은 값)에는 `enforce_command_limits: false`가 들어 있다.
- 실제 로그에도 "Enforcing command limits is disabled"가 찍힌다. 그래서 limiter가 아예 만들어지지 않고 범위 밖 예외도 나지 않는다.
- 이 폴더의 `controllers.yaml`은 기본값(true)이었다. 1·7번은 그 설정에서만 맞는 결과다.

근거: `artifacts/r6_capture_overlay_v1/test/out_orig_neg/`
- 조건: overlay v3 `robot.launch.py` + PC 원본 플러그인 .so + 가짜 OpenCR(pty), 촬영 자세 raw.
- 결과: arm_controller **active**, goal은 현재값과 같음(오차 0 tick).
- Ctrl+C로 끄면 **199=0(팔 토크 OFF)이 써진다.** 4번 문제는 실제 플러그인 경로에서 재현되었다.

수정된 판단:
1. 원본 bringup도 촬영 자세를 받는다. 다만 ros2_control 단계에 관절 한계 보호가 전혀 없다. 한계는 Python gate(pi_arm_exec)만 지킨다.
2. 7번 표의 "집기 경로 q3 상한 −0.374"는 지금 Pi에서는 **잠복 결함**이다. 한계 강제를 켜야 드러난다. 기록만 하고 고치지 않았다.
3. 4번의 정지 시 팔 토크 OFF는 **확정**이다. 그래서 촬영 overlay에는 다음을 넣었다.
   - `keep_arm_torque_on_deactivate`
   - `enforce_command_limits=true`, 촬영 전용 yaml 사본으로 이중 보호
   - 결과는 `artifacts/r6_capture_overlay_v1/RESULT.md`
