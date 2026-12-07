# 관절 한계 "초과" 주장과 반복 측정 요구 재검토 (Claude, 2026-12-04)

사용자 질문: Codex가 "실제 모터가 R6 모델·프로그램 관절 한계를 넘었다"며 자세가 바뀔 때마다 관절값을 다시 측정하라고 했는데, 정말 문제인가?
자료: `artifacts/pi_readonly_v1/user_v12_snapshot_*.json` 5개(마지막 샘플), 저장 영점 `front=.7563, offsets=[.0245,.6243,.0276]`, 저장소 xacro. 파일만 읽었다.

## 1. R6 한계의 정체

- `turtlebot3_manipulation.urdf.xacro` 58~60행: `project3_cameras:=true`이면 `floor_pick=true`, `wrist_lower=-1.30`이다.
- `open_manipulator_x.urdf.xacro`·ros2_control xacro에서 floor_pick일 때 상한이 j2 1.12 / j3 **0.25** / j4 **0.35**로 줄어든다. 원래 OpenMANIPULATOR-X 상한은 1.571 / 1.382 / 2.042다.
- 저장소 README 24행 설명: "R6 손목 메시와 **바닥 파지용** joint2·joint3·joint4 범위".
- 따라서 R6 한계는 **튜터가 바닥 집기용으로 정한 명령 허용 범위**다. 모터 쪽 한계(servo EEPROM Min/Max Position Limit, 주소 48/52)는 **읽은 적이 없어 미확인**이다(Lv3 지적으로 "0~360°라 물리 한계 아님" 표현을 정정). 프로그램 안의 `LIM_R6`는 여기서 0.05 rad를 더 줄인 값이다.

## 2. 측정값 대조 (logical = raw − 저장 영점, 도)

| 측정 | logical q1~q4(도) | R6(여유) | R6 URDF | 원래 OM-X |
|---|---|---|---|---|
| read1 08:59 (부팅 직후, 토크 ON) | 4, −81, 98, 28 | q3·q4 밖 | q3·q4 밖 | q3 밖 |
| **read3 09:11 사용자가 고른 촬영 시야** | 5, −47, −19, **95** | q4만 밖 | q4만 밖 | **전부 안** |
| read4 09:25 | −4, −47, 16, 68 | q3·q4 밖 | q3·q4 밖 | 전부 안 |
| read5 09:25 | −2, 100, −82, −73 | q2·q3·q4 밖 | q2·q3 밖 | q2·q3 밖 |
| read6 09:55 지금 접힌 받침 자세 | 1, −121, 95, 39 | q2·q3·q4 밖 | q2·q3·q4 밖 | q2·q3 밖 |

재계산 값은 인수인계에 적힌 raw/logical과 일치한다. 측정 자체는 정상이다.

## 3. 판단

1. **로봇 고장이나 모터 이상의 근거는 없다.** 토크를 끈 채 손으로 놓은 자세가 바닥 집기용 명령 범위 밖에 있을 뿐이다. 모터 EEPROM 한계는 미확인이다. 접힌 자세(read6)는 브래킷이 2번 모터에 닿아 멈춘 기계 접촉 자세라서, 원래 OM-X 범위보다도 밖에 있는 것이 자연스럽다.
2. **사용자가 고른 촬영 시야(read3)는 원래 OM-X 범위 안이다.** 막는 것은 R6 바닥 집기용 손목 상한 0.35 rad(20°) 하나뿐이고, 실제 자세는 95°였다. 원주 촬영은 바닥 집기가 아니므로 이 상한을 그대로 적용할 근거가 약하다. 대신 촬영 전용 허용 범위를 만들어야 한다. 근거는 원래 OM-X 범위, D435·브래킷 충돌 검사, 실제 시야 확인이다.
3. **"자세가 바뀌면 이전 값을 쓰면 안 된다"는 원칙은 맞다.** 다만 이 원칙이 요구하는 것은 **움직이기 직전에 측정하는 것 하나**다. 드라이버는 실행 중에 관절을 계속 읽는다(약 13.8 Hz 관측). 사용자가 손으로 따로 snapshot을 반복할 필요가 없다. "부팅당 6회" 예산은 Codex 검토 과정에서 스스로 정한 제한이다. 하드웨어가 요구한 것이 아니다. read4·read5(q4 범위 관측)는 제어에 필요한 측정이 아니었다.
4. 반복 측정으로는 풀리지 않던 **진짜 문제는 두 가지**다.
   - (a) 지금 시작 자세가 범위 밖이라 일반 launch·guard가 거부하거나, ros2_control 범위로 잘린 목표로 튈 수 있다 → 범위 밖에서 안으로 들어가는 **복구 경로**가 필요하다.
   - (b) 토크 ON 때 목표 동기화 문제(`FW_GOAL_SYNC_AUDIT.md` F1·F2) → 전원 투입·launch 순서를 설계해야 한다.

## 4. 다음 할 일

- 촬영 전용 관절 범위 `capture` 프로파일: 원래 OM-X 범위 ∩ 충돌 검사 통과 ∩ read3 근처 시야. R6 바닥 집기 범위는 집기 작업에 그대로 둔다. 원본 xacro는 고치지 않고 새 프로파일 파일로 둔다.
- 접힌 자세 → read3 근처 촬영 자세 경로: 관절 하나씩 천천히, 먼저 q3를 줄여 받침 접촉에서 떨어지는 방향으로 움직이고, 각 단계를 충돌 모델로 검사한다.
- 측정은 실제 구동 직전 1회(드라이버 연속 읽기)로 충분하다. 사용자에게 손으로 받치기·추가 snapshot을 요구하지 않는다.

## 5. 모형 충돌 대조 (2026-12-04 추가, FCL 표면 검사)

`camera_surface_audit.probe`(Codex가 만든 독립 FCL 프로그램, 손목 D435·브래킷이 있는 R6 명목 URDF `artifacts/r6_nominal_v1/robot.urdf`)를 5개 측정 자세에 돌렸다. 인접한 링크끼리와 고정 결합(링크 사이·브래킷·카메라·그리퍼)은 제외하고 **인접하지 않은 부품끼리의 접촉**만 셌다.

| 측정 | 인접하지 않은 접촉 |
|---|---|
| read1 (부팅 직후) | link2~link4/link5, link3~link5, 그리퍼·link5~라이다/차체 |
| **read3 사용자 선택 촬영 시야** | **없음** |
| read4 | 없음 |
| read5 | 없음 |
| read6 지금 접힌 자세 | **link2~link4, link2~link5**, link3~link5, base_link~link3, 그리퍼~라이다 |

- read6의 link2~link4/link5 접촉은 사용자 설명("4·5번 브래킷이 2번 모터에 기대어 있음")과 맞는다. 저장 영점(raw − offsets) 좌표계가 실제 팔과 일치한다는 독립 근거다.
- read3은 R6 손목 상한만 어기고, 모형에서는 인접하지 않은 부품끼리의 접촉이 없다. 즉 R6 손목 상한은 **이 자세에서는 기하 충돌 때문에 필요한 값이 아니다.**
- 한계: 표면 접촉이 없다고 내부 포함까지 없다고 증명되지는 않는다(Codex 반례). 케이블·실물 오차·경로 중간 자세는 검사하지 않았다. 그래도 링크 크기의 부품이 통째로 다른 부품 안에 들어가는 경우는 read3 형상에서 생기지 않는다.

## 6. 실행 경로별 한계 적용 주체 (Lv3 [2](d))

| 실행 경로 | 한계를 적용하는 곳 | 범위 | 촬영 자세(q4 95°) 처리 |
|---|---|---|---|
| 집기·VLA·pi_pick_ik (python gate) | `arm_frames.raw_safe`·`arm_r6_safety` (LIM_R6, logical) | R6 바닥 파지 | **거부 유지**(회귀 시험) |
| 원주 촬영 (python gate) | `CaptureContract` + 새 `LIM_CAPTURE` (logical) | read3 근처 ∩ OM-X ∩ FCL | 허용(시험 통과 범위만) |
| `r6_capture_move.py` (OpenCR 직접, bringup 없음) | 같은 `LIM_CAPTURE` + 경유점 FCL | 위와 같음 | 허용 |
| Pi bringup (ros2_control command_interface) | xacro floor_pick min/max (raw 기준, 원본 불변) | j4 ≤ 0.35 등 | **미확인 위험**: 잘린 목표로 튈 수 있음 → bringup이 떠 있는 동안 팔을 R6 밖에 두는 방법을 확인하기 전에는 촬영 4~5단계에 들어가지 않는다 |
| servo 자체 | EEPROM Min/Max Position Limit(48/52), Operating Mode(11) | 미확인 | 읽기 수단이 OpenCR 제어표에 없다 |

원본 xacro는 바꾸지 않는다.

## 7. LIM_CAPTURE 구현 결과 (2026-12-04, Lv3 [2] 조건)

- `capture_limits.py`: LIM_CAPTURE = read3 logical [0.0797, −0.8145, −0.3267, 1.6552] ± 10°(관절별) ∩ 원래 OM-X − 0.05 rad. 도: q1 −5.4~14.6, q2 −56.7~−36.7, q3 −28.7~−8.7, q4 84.8~104.8. `capture_raw_safe`는 촬영 경로에서만 쓴다.
- FCL(`capture_limits_fcl.py` + 새 `tools/project3/fcl_distance_probe.cpp`): 16 모서리 + 32 변을 1° 이하 간격으로, 중심 포함 641자세를 검사했다. 인접하지 않고 팔 부품이 낀 쌍의 접촉은 0, 최소 거리는 17.95 mm(base_scan~link2)로 10 mm 이상이다. `artifacts/capture_limits_v1/fcl_check.json`, limits SHA `23ee66c7…`.
- 분리: `CaptureContract` schema v4(`joint_envelope=capture_read3_v1` + SHA)만 LIM_CAPTURE를 쓴다. v3는 LIM_R6 그대로다. `pi_arm_exec.capture_gate`는 현재 자세 검사를 계약(v3=R6, v4=LIM_CAPTURE)에 맡긴다. `movement_gate`(집기)는 그대로다.
- 회귀 시험 `test_capture_limits.py` 9개: read3는 집기 경로(raw_safe, arm_r6_safety.target, orbit_task_packets)에서 계속 거부되고, v4 촬영 계약·Pi capture_gate에서는 허용된다. read6/read1은 촬영 범위에서도 거부된다. FCL 결과 파일과 현재 범위·소스·URDF·바이너리 SHA가 연결되어 있다. 접힌 자세(read6)에서는 검출기가 접촉을 찾는다(음성 대조).
- 한계: 명목 메시이며 케이블·실물 오차는 없다. 면·내부는 모서리와 변으로만 표본했다. 이동 경로는 `capture_move_plan.py`가 따로 검사한다.
- (L3-02 [2] 수정) 내부 검사: `capture_limits_grid.py` → `artifacts/capture_limits_v1/fcl_grid.json`. 관절당 9점(2.5°) 격자 6,561자세 모두 접촉 0, 최소 17.95 mm. 격자점 사이(가장 가까운 점에서 ≤ 1.25°)는 10 mm 위 여유 7.95 mm로만 덮는다. 시험 `test_capture_limits.py` 10개.

## 8. ⚠ 집기 경로: enforce_command_limits=true 금지 (Lv3 L3-04 (iv), 2026-12-04)
- overlay v3에서는 URDF `<limit>`(영점 미반영, 논리각)과 ros2_control command min/max(+저장 영점, raw)가 함께 쓰입니다. 한계 강제를 켜면 limiter가 이 둘의 **교집합**을 raw 상태에 적용합니다.
- 그 결과 집기 경로의 **q3 논리 상한이 0.25가 아니라 −0.374**가 됩니다. q2와 q4 상한도 0.025~0.028 rad 줄어듭니다. 근거: `artifacts/ros2_control_mock_v1/RESULT.md` §7·§8.
- 지금 Pi 설치 yaml은 `enforce_command_limits: false`라 이 결함이 드러나지 않습니다. **집기 경로에서는 true로 바꾸지 않습니다.**
- 수정 계획: 이후 집기 경로 작업에서 새 버전 v4(`<limit>`에도 영점 반영)를 따로 검토합니다. v3는 원본으로 보존합니다.
- 촬영 overlay(`artifacts/r6_capture_overlay_v1`)는 두 한계를 모두 LIM_CAPTURE raw로 바꿔 쓰므로 영향이 없습니다. 시험 `test_capture_overlay`가 이를 확인합니다.
