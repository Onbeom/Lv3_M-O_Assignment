# REQ-20261204-L3-25 — L3-24 조건부 승인(C1~C6) 반영 구현 결과 보고

세션 「VLA 261204 7」. PC 로컬 코드·순수 시험·문서만 만들었다. 실행하지 않은 것: ROS, GPU, 모델 forward, Pi, 로봇, 원주 파일, 다운로드.
인수인계 검사(「VLA 261204 6」)에서 받은 보충 (a)~(c)도 반영했다.

## 1. 파일 SHA
| 파일 | 수정 전 | 수정 후 |
|---|---|---|
| vla_core.py | 447b196a… | e33ce390… |
| vla_agent.py | 7bf17d69… | ef4b1a2c… |
| pc_all.py | 8cc8da0d… | 40832c37… |
| pick_r6_guard.py · arm_ik.py · capture_limits.py · capture_limits_v2.py · recycle_mission.py | — | **불변**(시험으로 byte 확인) |

- 새 파일 목록은 `artifacts/drive_pose_v1/new_files_sha256.txt`에 있다. 전체 SHA는 `pre_sha256.txt`·`post_sha256.txt`에 있다.
- 새 파일: `drive_pose_contract.py`(86f54112…), `drive_pose_study.py`, `r6_ready.py`(f45b1cec…), `approach_r6.py`(e9afa935…), `VLA_R6_APPROACH_EVAL.md`, 시험 4개.
- 계약 drive_read3_v1의 SHA는 3c0876cf5f68f56e…다.
- 모두 git 미추적이라 TRACKED_CHANGES 대상이 아니다. 추적 파일 수정은 0이다.

## 2. 조건별 반영
- **C1**
  - `prepare()`가 (ok, 사유)를 반환한다. R6 모드는 명령을 0개 보내고 증거만 확인한다. classic 모드는 home/open을 보낸 뒤 확인하고, 실패하면 `classic_home_unconfirmed`를 낸다.
  - `run_vla`·`run_vla_approach`는 준비가 실패하면 모드와 관계없이 twist·궤적 없이 `not_ready:<사유>`를 반환한다.
  - `ARM_IK_LIM`이 없거나 빈 값이거나 알 수 없는 값이면 R6로 처리한다(`r6_ready.arm_mode`). 정확히 classic일 때만 classic이다.
  - Q1에 따라 R6에서는 `r6_vla_approved`(기본 False)가 아니면 실행하지 않고 `not_ready:vla_not_approved_r6`를 낸다. 이 검사는 준비 검사보다 먼저 한다.
  - `_agent_loop`는 `not_ready` 결과면 재계획 없이 종료한다.
  - `Executor`의 home/open은 R6에서 `arm_task_id`를 붙여 보내고, `pick_r6_guard.arrived`가 참이어야 성공이다. 그렇지 않으면 `not_ready(arm_unconfirmed / arm_status_missing / arm_rejected)`다.
  - `GuardedIO.pi_idle_confirmed`를 추가했다. 작업이 취소되지 않았고, 런처 pi_ready, pi_pending 없음, 작업 pi_busy 아님이 모두 맞아야 참이다.
- **C2** (`approach_r6.py`): 정지 조건에 다음을 추가했다. 상수는 파일 머리에 미리 기록했다.
  - 앞 통로: 폭은 반폭 .153+.05, 길이 .40 m다. 최소 거리 < .15 m면 `obstacle_ahead`.
  - 회전이 필요할 때 반경 .30 m 안에 대상이 아닌 점이 있으면 `obstacle_in_rotation_radius`.
  - scan이 .5 s보다 오래됐거나 없으면 `scan_stale`.
  - grasp point가 차체 앞면에서 .10 m 안이면 `standoff_violation`.
  - 대상 점(grasp point 반경 .10 m 안)은 장애물에서 뺀다.
  - 기존 정지 조건(영상·odom stale, 대상 상실 1 s, timeout 60 s, stop, 새 명령, 팔이 주행 자세 (i)를 벗어남)은 유지했다.
- **C3:** 도달성은 `reachable_nominal`(R6 IK, φ .8~1.6, 명목 URDF와 oracle TF 기준)이다.
  - arrived 출력에는 `within_grasp_range_basis='nominal_urdf_oracle_tf'`, `reachable_nominal=True`, `grasp_pose_certified=False`, `yaw_defined`가 함께 들어간다.
  - IK 판정점은 `grasp_point_world`다(보충 c).
- **C4**
  - 새 계약 id는 `drive_read3_v1`이다. LIM_CAPTURE/capture_read3_v1은 쓰지 않는다. `edge_samples`·`make_urdf` 같은 계산 함수만 재사용했다.
  - 허용값 (i)은 모든 관절 |q−read3| ≤ .03 rad다. 이것이 유일한 판정 기준이다. `r6_ready`와 주행 중 감시(`drive_hold_ok`)가 이 값을 쓴다.
  - 허용값 (ii)는 ±10° ∩ OM-X−.05다. 계산 범위로만 쓰며, `in_study_range`는 판정에 쓰지 않는다.
- **C5** (`VLA_R6_APPROACH_EVAL.md`): 다음을 평가 전에 고정했다.
  - 비열등 기준: Newcombe hybrid score 95% CI 하한 ≥ −10%p, 안전 위반 0.
  - 최소 회차: 방식별 200회차, 10칸마다 방식별 ≥ 20. 200 미만이면 채택하지 않는다.
  - 회차 단위 split, 안전 위반 7항목, 단계 S(shadow ≥ 30회차) → 단계 E(블록 무작위, 별도 승인).
  - GPU는 다른 작업과 동시에 쓰지 않고, 시작 전 nvidia-smi 확인을 기록한다.
  - 현재 VLA 체크포인트는 평가 대상이 아니라고 적었다.
- **C6:** 시험 결과는 §4.

## 3. 승인 문구와 다르게 한 것 1건 (판단 요청)
- **R1. `r6_ready`가 `pick_r6_guard.validate_arm()`을 직접 쓰지 않는다.**
  - `validate_arm`은 현재 관절이 R6 안(`raw_safe`)이어야 통과한다. 주행 자세 read3는 j4가 R6 상한을 1.36 rad 넘으므로, 주행 자세에서는 **구조적으로 항상 실패**한다. 이 경우 준비 통과 경로가 존재하지 않는다.
  - 그래서 `validate_arm_for_drive()`를 새로 만들었다.
    - 다른 검사는 그대로 둔다: PROFILE, frame, motion_ready, auto_home False, fault, offsets, joint·grip 신선도, status_seq.
    - R6 범위 검사 하나만 바꿨다. 대신 Pi 상태가 `drive_contract_id`와 `drive_contract_sha256`을 정확히 선언해야 하고, 관절이 모터 명령 envelope 안이어야 한다.
    - `pick_r6_guard.py`는 바뀌지 않았고 집기 경로는 R6 그대로다.
  - **현재 Pi `pi_arm_exec`는 drive 계약을 선언하지 않는다.** 또 Pi `motion_ready`도 R6 raw_safe를 포함한다. 그래서 실물에서는 지금 항상 `not_ready`다(의도된 동작). 이 상태를 시험으로 고정했다.
  - Pi 쪽 drive 계약 선언, 주행 자세 저장, 주행 자세로 옮기는 경로는 별도 요청 대상이다. 로봇이 필요하고, 원주 담당과 파일 충돌을 확인해야 한다.
  - 판단 요청: 이 대체 방식을 승인하는가.

## 4. 시험 (전부 CPU, ROS 없음)
- 새 시험 33개 통과: `test_drive_pose_contract` 6, `test_r6_ready` 7, `test_vla_core_fail_closed` 8, `test_approach_r6` 12.
  - C1: classic 준비 실패 시 home/open만 나가고 twist·궤적·base 명령은 0. `ARM_IK_LIM`이 미설정·빈값·이상값이면 R6. R6 미승인·준비 실패 모두 발행 0. agent loop는 계획 1회, 다음 단계 실행 없음. home 도착 미확인이면 not_ready.
  - C2: 장애물, 회전 반경, scan stale·None, standoff 정지. 대상 점 제외 확인.
  - C4: 각 관절 +.031은 (ii) 안이어도 not_ready. (i) 경계 ±.0299 통과, ±.0301 실패.
  - 기타:
    - AST로 approach_r6에 팔·publish·cmd_vel 이름이 없음을 확인했다.
    - LINK1_IN_BASE가 URDF와 일치한다.
    - VLA shadow는 twist 0이고, `vla_drive_approved=True`는 거부한다.
    - arrived는 정지 1 s 뒤 더 새로운 관측이 있어야만 낸다.
    - 도달 불가 높이의 대상은 arrived가 나오지 않는다.
- 기존 회귀 85개 통과: `test_pc_all_safety` 17, `test_pc_all` 13, `test_pc_all_stt` 8, `test_pick_r6_guard` 6, `test_recycle_mission` 16, `test_mission_mock_io` 3, `test_verified_carry` 6, `test_arm_frames` 6, `test_capture_limits` 10.

## 5. artifacts/drive_pose_v1/ 결과 (명목 모형)
- **FCL**(비인접 팔 쌍 전체, 그리퍼 .01, 라이다 실측 하우징): 표본은 hold 상자 17자세, study 범위 722자세(모서리 1° + 3^4 격자 + 중심)다.

| 라이다 거리 | 전체 최소 (쌍) | 라이다 최소 (쌍) | 접촉 | <10 mm |
|---|---|---|---|---|
| 75 mm | 18.09 mm (wrist_bracket~link4) | hold 19.95 / study 18.72 mm (base_scan~link2) | 0 | 0 |
| 83 mm | 18.09 mm | hold 27.33 / study 26.08 mm | 0 | 0 |
| 91 mm | 18.09 mm | hold 34.87 / study 33.58 mm | 0 | 0 |

  - 세 경우 모두 ≥ 10 mm다. 계약과 허용값은 바꾸지 않았다.
- **바닥 시야**(명목 K, 평평한 바닥, 가림 없음, 40 px 안쪽 테두리):
  - 카메라 위치는 base_footprint 기준 (−.035, .036, .427), 광축은 아래쪽 약 59°다.
  - 화면 아래 중앙 광선은 x .061 m에 닿는다. 명목 차체 앞면은 .069이므로 앞면 바로 앞부터 보인다(틈 −.008).
  - hold 모서리 16개에서 아래 중앙 광선은 x .032~.093 m다. 즉 (i) 안에서도 최대 2.4 cm의 틈이 생길 수 있다.
  - 화면 위 중앙은 x .46 m, 테두리 다각형은 x .046~.482, y −.206~+.366 m다(좌우 비대칭).
  - 결론: 카메라로 비운 경로로 쓸 수 있는 앞쪽 길이는 명목상 약 .46 m다.
- **도달성**(참고, `reachable_nominal`, y=0): z .02 → x .14~.21, z .05 → .16~.235, z .08 → .175~.235, z .11 → .185~.215, z .14 → 없음.
  - standoff .10(x ≥ .169)과 겹치는 구간은 4~7 cm로 좁다.
  - 세운 포켓볼(h170)이나 높은 grasp point는 R6 명목 도달성이 없어 arrived가 나오지 않을 수 있다. 집기 R6 계약을 바꾸지 않는 한 그대로 둔다.

## 6. 남은 한계
- 실물에서는 현재 항상 `not_ready`다. 이유는 다음과 같다.
  - Pi drive 계약 선언이 없다.
  - load_state를 만드는 곳이 없다.
  - 인식 gate가 hold다. 실물 calibration_verified 근거가 없어 `candidates()`는 hold를 낸다(보충 a).
  - 목표 선택은 승인 gate나 oracle(시험 전용)일 때만 된다(보충 b).
- 실제 hold 처짐이 .03 rad를 넘을 수 있다. 넘으면 not_ready이고, 허용값은 완화하지 않는다.
- 후보 좌표는 입력 world/plane 기준이다. 11번 fixture는 카메라 .30 m·대상 .47 m 배치뿐이라 read3 시점(카메라 .43 m, 각도 다름)의 오차는 검증되지 않았다(보충 c).
- 세운 물체는 yaw가 정의되지 않는다. 그래서 그리퍼 방향은 집기 단계에서 따로 정해야 한다.
- 라이다 평면은 세운 제품 높이 이상일 수 있다. 그러면 낮은 장애물은 depth 점이 필요하다. 모듈은 2D 점의 출처를 구분하지 않는다.
- standoff는 grasp point 기준이다. 눕힌 170 mm 제품이 x축 방향이면 가까운 끝이 앞면에서 약 1.5 cm까지 올 수 있다.
- 운영 연결은 아직 없다. pc_all과 RecycleMission에서 approach_r6를 실제로 호출하는 경로는 16번(통합)에서 따로 한다.

## 7. 요청
- R1 대체 방식(§3) 승인 여부.
- C1~C6 반영 결과 확인. 승인되면 12번을 완료로 기록하고 13번(native 맵 SE2 차체 fixture) 계획을 L3-26으로 요청한다.

## 8. Lv3 회신(조건부 승인) 반영 — D1·D2·R1(a)(b)
- R1 승인. Pi 별도 요청 항목으로 남긴다(지금은 고치지 않음):
  - Pi `motion_ready`가 R6 raw_safe를 포함한다. 그래서 drive 계약을 선언하더라도 motion_ready 정의를 바꾸지 않으면 계속 not_ready다.
- (a) AST 시험을 추가했다.
  - 대상 11개 파일에서 `validate_arm_for_drive`를 import·호출하지 않음을 확인한다: pick_r6_guard, arm_r6_safety, arm_frames, vla_core, vla_agent, pc_all, pi_pick_ik, pi_arm_exec, approach_r6, recycle_mission, recycle_grasp_candidate.
  - r6_ready 안에서 이 함수를 호출하는 곳은 `check_ready` 하나뿐임도 확인한다.
- (b) `validate_arm_for_drive` 안에서 모터 envelope 검사 바로 뒤에 (i) |q−read3| ≤ .03을 적용한다.
  - 시험: 관절 하나가 +.031이면 `arm_status_invalid`가 나오고, 사유에 "tolerance (i)"가 들어간다.
- D1: 대상 depth 군집 평면 투영 점 중 차체 앞면에 가장 가까운 점까지의 거리 ≥ `TARGET_CLEAR_MIN_M` .04를 추가했다. 기존 grasp point ≥ .10도 유지한다.
  - 군집 정보가 없으면 `target_footprint_missing`으로 정지한다.
  - 시험: x축 방향으로 눕힌 170 mm 제품은 (1)을 통과하고 (2) 때문에 정지한다. 같은 제품이 가로로 놓이면 통과한다.
- D2: 대상 제외 영역을 군집 볼록 외곽 + .02 m로 바꿨다(`TARGET_HULL_MARGIN_M`). 군집 정보가 없으면 아무 점도 제외하지 않는다.
  - 시험: 대상 옆 .06 m의 점은 `obstacle_ahead`가 된다. 군집이 없으면 대상 자신의 점도 장애물이 된다.
- SHA(수정본): approach_r6 ff2e9331…, r6_ready 7cdc4880…, test_approach_r6 f4c796b5…, test_r6_ready 7877e3f1….
  - vla_core, vla_agent, pc_all은 이번에 바뀌지 않았다. 목록은 `artifacts/drive_pose_v1/post_d1d2_sha256.txt`에 있다.
- 시험: 새 37개(contract 6, r6_ready 9, fail_closed 8, approach 14)와 기존 회귀 85개가 모두 통과했다.
- 유지하는 한계:
  - 도달 띠가 좁다.
  - 세운 포켓볼은 도달할 수 없을 수 있다.
  - read3 시점의 오차는 검증되지 않았다.
  - 라이다 평면이 낮은 장애물을 못 볼 수 있다.
