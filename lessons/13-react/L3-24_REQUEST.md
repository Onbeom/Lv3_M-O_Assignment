# REQ-20261204-L3-24 — 12번 VLA·R6 연결: 준비 실패 fail-closed·바퀴 접근/팔 집기 분리·주행 자세 계약·새 제품 접근 유용성 평가 설계 (계획·범위 승인 요청)

세션 「VLA 261204 7」. 근거 `lessons/13-react/VLA_R6_CONNECT_PLAN.md`, `NEXT_SESSION_TODO_20261204.md` 12번.
이번 범위는 **PC 로컬 코드·순수 시험·문서**만이다. ROS 실행, 모델 forward, GPU, 다운로드, Pi 접속·배포, 로봇 동작, 원주 촬영 파일(r6_capture_move·orbit·Pi 묶음·state)은 다루지 않는다. 승인 전 코드 0.

## 0. 확인한 현재 상태 (근거)
- Pi `pi_arm_exec.py`(R6 executor)는 이미 fail-closed다: 자동 home 금지, 내장 자세 없음(`POSES={}`), 저장 자세는 `arm_r6_safety.profile()`이 R6 raw_safe로 검사, clamp 없이 거절, `motion_ready`는 profile·calibration·motion_enabled·관절 신선도 모두 참일 때만.
- 현재 저장본 `arm_poses.json`에는 `_j1_front`·`_offsets`만 있고 이름 자세(home/ready/reach)가 없다 → Pi에서 `profile_ready=False`, `home` 명령은 거절된다.
- **PC 결함 1 (핵심):** `vla_core.prepare_start()`가 `{'action':'home'}`·`{'action':'open'}`을 보내고, 8 s 안에 확인 못 하면 로그만 남기고 `False` 반환 → `run_vla()`·`run_vla_approach()`는 반환값을 보지 않고 **바퀴(/robot_task twist)와 팔·그리퍼 궤적을 그대로 낸다.** R6에서는 home이 거절되므로 항상 이 경로로 들어간다.
- **PC 결함 2:** `vla_agent.Executor.run()`의 `home`/`open` 단계는 명령 후 2.5 s 자고 무조건 `'home ok'`를 반환한다(Pi 거절이어도 성공으로 기록 → LLM 재계획 근거가 틀림).
- **PC 결함 3:** `run_vla_approach()`의 `arrived`는 "충분히 전진 뒤 멈춤 1.5 s"뿐이다. 집기 가능한 3D 위치 확인이 아니다. `run_vla()`는 바퀴와 팔을 한 정책 출력으로 같이 낸다.
- `_agent_loop`의 재계획 중단 조건은 `no_sensor`/`no_response`뿐 → 준비 실패가 LLM 재계획으로 우회될 수 있다.
- 과거 VLA 체크포인트(bb2e04f9…): 19시연/2613프레임, 전부 빨간 블록·home 시점(HOME_LOGICAL [0,−1,.7,.3]). j4는 2613프레임 전부 R6 밖. 새 3제품·R6 손목 시점 행동 정답 0.
- 주행 자세(사용자 선택 read3, logical [0.0797, −0.8145, −0.3267, 1.6552]): **j4 1.6552가 R6 상한 0.30을 1.36 rad 넘는다.** 따라서 현재 Pi `profile()`(R6 raw_safe)에 `drive` 이름 자세로 저장하면 거절된다. LIM_CAPTURE v1(read3 ±10° ∩ OM-X, FCL 641자세 17.95 mm, 라이다 실측 반영 전)은 이 자세 주변을 이미 계산한 적이 있다.

## 1. 반대 의견 (가감 없이)
- 과거 VLA 체크포인트는 새 제품 접근에 쓸 근거가 없다(물체·시점·팔 자세 모두 학습 밖). **12번에서 VLA는 기본 hold·그림자(shadow, 예측만 기록) 전용**으로 두고, 실제 접근은 depth 후보(`recycle_grasp_candidate`) 기반 규칙 접근으로 하는 것을 제안한다. VLA 실행 허용은 새 R6 시점 시연과 평가(§5) 뒤 별도 승인.
- 주행 자세 read3를 그대로 쓰려면 R6와 **별도의 주행 계약(envelope)** 이 필요하다. R6 한계를 완화하거나 read3를 R6 안으로 임의 변경하는 것은 하지 않는다.

## 2. 수정 A — 준비 실패 fail-closed (PC)
- 새 파일 `r6_ready.py`(순수): `check_ready(arm_status_snapshot, now, drive_contract, camera_age, pi_idle, load_state)` → `{ok, reason}`.
  - `pick_r6_guard.validate_arm()` 통과(PROFILE·offsets·신선도 ≤0.5 s·fault 없음·auto_home False).
  - 현재 raw → logical이 주행 계약 envelope 안, 관절 j1~4 정지(연속 2샘플 ≤0.01 rad).
  - 비적재: `held`/`load_unknown`이 False이고, 그리퍼 측정이 열림 범위(“닫힘에 무언가 있음” 구간 아님).
  - Pi 유휴 확인(기존 `wait_pi_idle` 결과)·카메라 영상 나이 ≤0.7 s.
  - 하나라도 실패하면 `ok=False` + 사유 코드. **명령을 하나도 내지 않는다**(home/open 자동 명령 없음).
- `vla_core.py` 최소 수정:
  - `prepare_start()`: R6 모드(기본, `ARM_IK_LIM`≠classic)에서는 명령 없이 `r6_ready.check_ready`만 호출. classic 모드는 기존 동작 유지(교안 호환).
  - `run_vla()`·`run_vla_approach()`: 준비 실패면 **어떤 twist·궤적도 내기 전에** `'not_ready:<사유>'` 반환.
- `vla_agent.py`:
  - `_agent_loop`: `not_ready`로 시작하는 결과는 `no_sensor`처럼 **재계획 없이 종료**(`'not_ready'`).
  - `Executor.run()`의 `home`/`open`: R6 모드에서는 `pick_r6_guard.arrived()`로 실제 도착 확인, 못 하면 `'not_ready(arm_unconfirmed)'`(종료). 성공 위장 제거.
- `pc_all.py`: 새 종료 코드 `not_ready`를 상태 문구·로그에 표시만(흐름 변경 없음). FakeIO/MockExecutor에 준비 실패 주입 옵션.

## 3. 수정 B — 바퀴 접근과 팔 집기 분리
- 새 파일 `approach_r6.py`:
  - 순수 상태기계 `ApproachController`: 입력 = (depth 후보 결과, odom, 카메라 나이, 정지 이벤트, 새 명령 id), 출력 = `twist(vx,wz)` 의도 또는 종료.
  - 바퀴만 움직인다. **팔·그리퍼 명령 경로가 없다**(객체에 arm 발행자 자체를 주지 않음).
  - 속도 상한 전진 .08 m/s·회전 .20 rad/s(초기 상한 .04/.15 옵션), /robot_task twist로만 위임(PC /cmd_vel 없음).
  - 종료 `arrived`는 **세 조건 모두**: (1) `recycle_grasp_candidate`가 reobserve가 아닌 `candidate`, (2) 그 후보 위치가 R6(집기 계약, 변경 없음) 안에서 `arm_ik` 위에서 접근 IK 해가 있음(도달성 표시만, 집기 인증 아님), (3) odom 정지 ≥1 s 후 재관측 1회에서도 (1)(2) 유지.
  - 정지 사유: 영상/odom stale, 대상 상실(연속 N 프레임 없음), 시간 초과, stop event, 새 명령(command_id 변경 즉시 덮음), 후보가 차체 keepout 안.
  - VLA 연결: `vla_shadow=True`면 같은 영상으로 VLA 예측을 기록만 한다(바퀴에 반영 0). `vla_drive_approved`(기본 False)가 False면 VLA 출력은 절대 twist가 되지 않는다.
- 팔 집기: 이번 범위는 **인터페이스만** 정의(`RecycleMission`의 `plan_pick`/`pick` 의도에 대응). 실제 IK·충돌·그리퍼 집기 경로는 별도 요청. `approach_r6`의 `arrived`는 `RecycleMission`의 `approached` 이벤트 필드(`base_stopped`·`within_grasp_range`·`arm_profile_verified`)를 실측 근거로만 채운다.

## 4. 수정 C — 주행 자세 계약 (계산·계약만, Pi 미변경)
- 새 파일 `drive_pose_contract.py`(capture_limits_v2와 같은 방식, 기존 파일 byte 불변):
  - 중심 = 사용자 선택 read3 logical. envelope = 중심 ± 관절별 허용(제안 ±0.03 rad 정지 판정, 계약 envelope ±10°) ∩ 원래 OM-X − 0.05.
  - 용도는 "**바퀴가 움직이는 동안 팔이 주행 자세에 정지해 있는가**" 판정뿐. 집기·VLA 팔 목표에는 쓰지 않는다(집기는 R6 유지).
  - 계약 SHA·버전을 파일에 고정. 계약 밖이면 `r6_ready`가 not_ready.
- 계산(순수, 기존 도구 재사용): (a) FCL — read3 envelope에 라이다 실측(75/83/91 mm) 반영 최소 거리, (b) 명목 URDF 카메라 시야로 바닥 가시 영역(차체 앞 몇 m까지·폭) — "이미 카메라로 비운 경로만 운반" 규칙의 입력. 결과 `artifacts/drive_pose_v1/`.
- **하지 않음:** Pi `pi_arm_exec`/`arm_r6_safety`에 drive 계약 추가, 자세 저장, 팔을 주행 자세로 옮기는 이동 계획. 이 셋은 로봇 필요·Pi 변경이므로 별도 요청(원주 담당과 파일 충돌 확인 필요).

## 5. 설계 D — 새 제품 접근의 유용성 평가 (문서만)
- 새 문서 `VLA_R6_APPROACH_EVAL.md`:
  - 비교 대상: ① depth 규칙 접근(`approach_r6`), ② VLA shadow 제안. 같은 회차 기록에서 비교.
  - 결과 정의: 접근 종료 후 재관측에서 `candidate`+도달성 성립 여부(성공), 접근 시간, 정지 사유 분포, 최소 장애물 거리, 상한 위반 0.
  - 사전 고정: 판정 기준·회차 수·split(회차 단위)·채택 기준(예: VLA가 규칙 대비 성공률 하한 비열등 + 안전 위반 0일 때만 실행 승인 요청)을 평가 전에 기록.
  - 자료 원칙: 단순 이미지(합성·외부 사진·원주 정지 영상)로 행동 정답을 만들지 않는다. 다른 로봇의 궤적을 섞지 않는다. VLA 학습이 필요하면 R6 주행 자세 시점의 새 원격조종 시연을 별도 승인으로 수집.
  - 실물 평가는 로봇 필요 → 설계만.

## 6. 시험 (순수, ROS 없음)
- `test_r6_ready.py`: stale status·profile 불일치·fault·주행 계약 밖·관절 움직임·그리퍼 닫힘/held·Pi busy·카메라 stale → 각 not_ready, 모두 통과 시 ok, 어떤 경우에도 발행 호출 0.
- `test_vla_core_fail_closed.py`: 가짜 io로 준비 실패 시 `run_vla`/`run_vla_approach`가 twist·joints 호출 0회로 `not_ready` 반환, `_agent_loop`가 재계획 없이 종료, `home` 단계 도착 미확인 시 성공 위장 없음. classic 모드 기존 동작 유지.
- `test_approach_r6.py`: 상한 속도, arm 발행 경로 부재, arrived 3조건(하나라도 빠지면 계속/정지), stale·상실·timeout·stop·새 명령 즉시 덮음, `vla_drive_approved=False`에서 VLA 출력 twist 0.
- `test_drive_pose_contract.py`: 계약 SHA 고정, read3 중심 포함, envelope 밖 거절, 기존 capture_limits·capture_limits_v2·arm_ik byte 불변.
- 기존 회귀: `test_pc_all_safety.py`(17)·`test_recycle_mission.py`·R6 관련 시험 재실행해 깨짐 없음 확인.

## 7. 승인 요청
- Q1. §1 반대 의견(VLA 기본 hold·shadow 전용, 규칙 접근 우선, 주행 별도 계약)에 동의하는가.
- Q2. §2 fail-closed 범위(R6 모드에서 prepare가 명령 0·실패 시 운동 0·재계획 금지, home/open 도착 확인)와 classic 모드 유지.
- Q3. §3 `arrived` 3조건과 팔 집기를 인터페이스만 두는 분리.
- Q4. §4 주행 계약(용도 한정·Pi 미변경·FCL/시야 계산)과 허용값(정지 ±0.03 rad, envelope ±10°).
- Q5. §5 평가 설계 문서 범위와 §6 시험.
- 승인되면 구현·시험 후 결과를 L3-25로 보고한다. 운영 연결(실제 ROS 실행)·Pi 반영은 없다.

## 8. 한계
- 모든 판정은 명목 URDF·가짜 io 기준이다. 실제 /arm_status·TF·D435 교정·실제 바닥 시야는 로봇 복귀 뒤 확인.
- 주행 자세로 팔을 옮기는 경로·Pi 계약 반영이 없으면 R6 모드 실물 실행은 항상 `not_ready`로 멈춘다(의도된 동작).
