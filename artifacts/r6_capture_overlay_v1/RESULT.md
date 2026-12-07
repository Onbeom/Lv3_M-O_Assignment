# 촬영 전용 격리 overlay v1 (Lv3 (a) 조건부 승인: 로컬 설계·빌드·mock까지, 2026-12-04 Claude)

> **사용 금지(LIM v1, 2026-12-04 Lv3):** 이 overlay의 capture_urdf.py는 LIM_CAPTURE v1(read3) 범위다. Pi 빌드(P0~P4)는 도구 사슬·헤더 확인용일 뿐 launch·사용 금지. v2 envelope 확정·Lv3 검토 뒤 새 폴더(~/p3_capture_overlay_v2)에 다시 빌드한다.


원본 source/install, Pi, 장치는 건드리지 않았다. Pi 복사·빌드·실행은 하지 않았다(승인 범위 밖).

## 구성
| 경로 | 내용 |
|---|---|
| `src/p3_capture_hardware/` | 플러그인 사본입니다.<br>• 원본: 작업트리 hpp/cpp. Pi `protected.json`의 SHA 80213a95/eeb46de5와 같습니다.<br>• 패키지·클래스 이름: `p3_capture_hardware/TurtleBot3ManipulationSystemHardware`<br>• 매개변수 2개(기본값 모두 false = 원본 동작):<br>  – `keep_arm_torque_on_deactivate`: true면 on_deactivate, on_activate 실패, 활성화 거부 때 **팔 토크 OFF를 보내지 않습니다**. 바퀴는 OFF합니다.<br>  – `require_arm_inside_limits`: on_activate에서 현재 팔 위치가 `info_.limits`(=LIM_CAPTURE raw) 밖이면 활성화를 거부합니다.<br>• on_init에서 매개변수 값과 실제 로드된 .so 경로를 기록합니다(`P3_CAPTURE_PLUGIN so=…`). |
| ↳ `opencr.cpp` | **복사하지 않았습니다.** 빌드 때 대상 기기의 기존 파일을 SHA 확인 후 씁니다(`-DP3_OPENCR_CPP`, `-DP3_OPENCR_SHA256`).<br>• Pi 파일(850187eb)에는 오른쪽 바퀴 부호 교정이 들어 있습니다. PC 파일(b89acfb8)과 다릅니다.<br>• SHA가 틀리면 CMake가 실패합니다(시험함).<br>• `build.sh`의 PC 빌드는 PC 파일을 씁니다. **PC 시험 전용이며 배포 금지**입니다. |
| `src/p3_capture_bringup/launch/capture_urdf.py` | overlay v3 xacro 결과에 다음을 적용합니다.<br>• 팔 4관절의 URDF `<limit>`과 command min/max를 **둘 다** LIM_CAPTURE + 저장 영점(raw)으로 바꿉니다.<br>• 플러그인을 교체하고 매개변수 2개를 true로 둡니다.<br>• LIM_CAPTURE 값과 SHA(23ee66c7…)를 파일에 넣었습니다. 시험이 `capture_limits.py`와 같은지 확인합니다. |
| `src/p3_capture_bringup/launch/capture_robot.launch.py` | overlay v3 `robot.launch.py`의 hardware 모드와 같은 노드를 띄웁니다. 다른 점:<br>• 촬영 URDF를 씁니다.<br>• 설치 yaml을 복사해 `enforce_command_limits`만 true로 바꿉니다(정확히 1곳인지 확인).<br>• **OpenCR 포트를 다른 PID가 잡고 있으면 거부**합니다(`/proc/*/fd` 확인).<br>• 프레임 계약(r6-logical-v2, /joint_states_urdf)과 영점 4개가 명시되어야 합니다.<br>• stereo는 끕니다. |
| `pi/pi_capture.launch.py` | pi_all과 같은 노드에서 pi_pick_ik만 뺐습니다. bringup은 위 launch로 바꿨습니다. orbit 계약 파일과 SHA는 필수입니다. **Pi 실행 시험은 하지 않았습니다.** |
| `test/` | 가짜 OpenCR(pty, Dynamixel 2.0, heartbeat 연결 창 500 ms 모형)과 경우별 실행 스크립트입니다. |

## 시험 (`lessons/13-react/test_capture_overlay.py` 9개 + 기존 30개 = 39개 통과, `P3_PTY=1`이면 pty 4건 재실행)
| 경우 | 결과 |
|---|---|
| `cap_ok` (촬영 자세, 실제 .so) | • limiter = LIM_CAPTURE raw: j1 0.6615~1.0106, j2 −0.9645~−0.6155, j3 0.1231~0.4721, j4 1.5083~1.8573<br>• 컨트롤러 5개 모두 active<br>• goal과 현재값 차이 0 tick. 첫 commit은 IMU 3 s 대기로 연결 창이 끝나 거부되었습니다(F2). 다음 write부터 받아들여졌습니다.<br>• **Ctrl+C 뒤 199=0 쓰기 0회.** 바퀴는 0, 팔 토크는 1을 유지합니다. |
| `cap_refuse` (접힌 read6 자세) | • "Refuse activation: joint2 −2.080 outside [−0.9645, −0.6155]"<br>• 컨트롤러 비활성, goal 쓰기 0회, 199=0 쓰기 0회 |
| `orig_neg` (원본 launch + 원본 .so, 음성 대조) | Ctrl+C 때 199=0이 써져 팔 토크 OFF. 검출기가 정상임을 확인했습니다. |
| `handover` (unfold 계획 목표 tick에서 bringup → Ctrl+C) | • 끝 상태: 15=0, 199=1, goal = present = 계획 목표<br>• 이 상태를 r6_capture_move 가짜 펌웨어에 넣고 **fold 계획을 실행해 통과**했습니다.<br>• 같은 상태에서 199=0이면 fold가 preflight에서 거부됩니다. 220/199 쓰기는 없습니다. |

## 한계
- 가짜 OpenCR는 후보 펌웨어 문서의 동작을 흉내 낸 모형입니다. 실제 탑재 펌웨어, 서보 응답, 전류는 확인하지 않았습니다.
- 실제 그리퍼 위치가 [−0.01, 0.019] m 밖이면 한계 강제 때문에 gripper_controller만 비활성이 됩니다. 팔과 jsb는 영향이 없습니다.
- 포트 점유 확인은 같은 사용자 프로세스만 볼 수 있습니다. root 프로세스(예: ModemManager)는 보이지 않습니다.
- Pi(aarch64) 빌드, `pi_capture.launch.py` 실행, 실물 구동은 하지 않았습니다.

## L3-04 조건 반영 (12-04)
| 경우 | 결과 |
|---|---|
| `twist` (한계 강제 ON, 원주 속도 바퀴 명령) | 도메인 77 시험 전용 `twist_probe.py`로 보냈습니다. 실물에서는 PC가 /cmd_vel을 쓰지 않습니다.<br>• OpenCR cmd_velocity(×100) 값이 (4,0), (0,±15), (4,±15) 그대로 들어왔습니다. 잘리지 않았습니다.<br>• diff_drive는 active를 유지했습니다. |
| `drift` (12 s 뒤 joint4 present를 +130 tick, 1.882 > 1.857) | • arm_controller만 unconfigured가 되었습니다. diff_drive, jsb, imu, gripper와 하드웨어는 active를 유지했습니다.<br>• 199=0 쓰기 0회.<br>• 플러그인은 표류값을 따라가지 않고 마지막 정상 goal(촬영 자세)을 1 s마다 다시 보냈습니다. |
| `grip_refuse` (그리퍼 0.030 m > 0.019) | 플러그인이 활성화를 거부했습니다("Refuse activation: gripper_left_joint"). goal 쓰기 0, 팔 토크 OFF 0.<br>시작 전 그리퍼 확인 항목은 플러그인 자동 거부로 넣었습니다. |
- **원주 정지(Coordinator):** PC 모형은 rig 한계(= LIM_CAPTURE raw) 밖 상태를 `joint_limit`으로 보고 바로 정지합니다. arm ack가 없으면 8 s 뒤 `arm arrival timeout`으로 정지합니다. 기다리는 동안 바퀴 명령은 0입니다. 시험: `test_orbit_capture_v4`, `test_orbit_capture_adapter`.
- **⚠ 시험 준비 중 발견해 고친 PC 원주 결함 3건** (Lv3 재검토 필요):
  - `orbit_r6_rig.verify_profile`이 v3 계약만 받았습니다. v4는 거부되었습니다.
  - `R6Rig.limits`가 LIM_R6 raw였습니다. read3에서 바로 `joint_limit` 정지가 났습니다.
  - `orbit_capture_adapter`가 R6 `raw_safe`로 목표를 검사했습니다.
  - 수정: v3/v4를 모두 받고, 한계는 계약 envelope(v3=R6, v4=LIM_CAPTURE) ∩ 모터 한계로 바꿨습니다. adapter는 `capture_contract.raw_ok`를 씁니다. SimRig는 기존 R6를 그대로 씁니다.
  - 시험 `test_orbit_capture_v4.py` 5개. 시험 픽스처인 `orbit_task_packets`(R6)는 바꾸지 않았습니다.
- 시험 합계: 관련 100개 통과. 이 가운데 overlay 시험은 12개이고 pty 7건을 `P3_PTY=1`로 다시 실행했습니다.
