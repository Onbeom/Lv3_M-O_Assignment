# REQ-20261204-L3-21 — 11번 unknown 거절 보정 경로 + 물체 영역·depth → 집기 위치 후보: 계획·범위 승인 요청

세션 「VLA 261204 6」. 코드·시험만 만든다. 실행 범위는 CPU 순수 시험과 기존 승인 fixture 재생이다.
모델 실행, GPU, 다운로드, ROS, 로봇, 원주 촬영 코드는 다루지 않는다. 실제 보정 수치와 실제 제품 성능은 실물 자료가 나온 뒤 별도로 요청한다.

## 0. 현재 있는 것 (바꾸지 않고 위에 얹음)
- `lessons/13-react/recycle_geometry.py`
  - `candidates()`: depth 전경 군집. 보이는 표면점 후보를 만든다. 교정이 검증되지 않았거나 센서가 stale이면 hold.
  - `classification_gate()`: 승인 안 된 모델이나 보정되지 않은 점수면 hold.
- `replay_depth_fixture.py`: 합성 geometry pilot 20프레임 재생(완료 승인 01a237a4). K·TF·plane은 oracle 입력이다.
- 10번 결과: ridge 점수는 확률이 아니다. holdout14는 소진됐다. WaRP·TACO에는 쓸 수 있는 보정용 자료가 없다.

## 1. unknown 거절 보정 경로 — 새 파일 `recycle_reject_calib.py`
- **입력:** 보정 전용 role(calibration)의 표본별 raw 점수 4개와 정답(can/pet/pack/other/distractor).
  - train·holdout·평가 role과 겹치면 거부한다(id·source_group·SHA 교차 검사).
- **점수:** 고정 규칙 2개만 쓴다. ① top1 점수, ② top1−top2 margin. 사후에 다른 규칙을 고르지 않도록 보정 전에 규칙을 기록 파일에 고정한다.
- **임계값 선택:** non-target(other+distractor)이 목표로 accept되는 비율에 대해 Clopper-Pearson 단측 95% 상한 ≤ ε(기본 .05, 기록 파일에 고정)를 만족하는 가장 낮은 threshold를 고른다.
  - non-target 표본 수가 상한 조건을 만족할 수 없을 만큼 적으면 `insufficient_calibration` → hold. 예: ε .05면 오수락 0이어도 n≥59가 필요하다.
  - 목표 유지율(target retention)과 그 구간도 함께 기록한다. 유지율이 낮다는 이유로 ε를 완화하지 않는다.
- **출력:** `calibration.json`. 내용은 threshold, ε, 규칙, 입력 SHA, ridge/freeze SHA, n, 상한, `approved=false`.
- **연결:** `classification_gate`의 새 래퍼가 calibration.json SHA, `approved=true`(Lv3 승인 뒤 사람이 별도 기록), 모델 freeze SHA가 일치할 때만 accept/reject/reobserve를 낸다. 그 외에는 지금처럼 hold다.
  - 기존 `classification_gate` 함수는 바꾸지 않는다.
- **시험(순수 fixture):**
  - 분리된 점수 → threshold 결정.
  - non-target 부족 → insufficient.
  - role 교차 → 거부.
  - SHA 불일치·approved=false → hold.
  - 점수 NaN → hold.
  - 경계 동점.

## 2. 물체 영역 + depth → 집기 위치 후보 — 새 파일 `recycle_grasp_candidate.py`
- **입력:** 인식이 준 영역(bbox 또는 mask, 이미지 좌표)과 `candidates()` 결과(같은 depth·K·TF·plane·stamp).
- **연결 규칙:**
  - 영역과 depth 군집의 IoU가 가장 큰 것을 고른다(≥ .3).
  - 같은 군집에 영역 2개가 붙거나, 영역 하나에 군집 2개가 IoU .3 이상으로 붙으면 `ambiguous` → reobserve.
  - 군집이 프레임 가장자리에 닿거나 depth fill이 낮으면 reobserve.
- **기하 추정 (보이는 점만, 중심 추정 없음):**
  - 지지면 위 높이 분위수, 평면 투영 점의 PCA 주축·길이·폭을 구한다.
  - 자세 추정: 세움(높이 ≫ 평면 길이)과 눕힘(평면 길이 ≫ 높이)을 실측 제품 치수(TRACK_ITEMS_MEASURED: 콜라 h133/d52.5, 포켓볼 h170/폭52.8, 초코에몽 118×50×37)와 허용폭으로 비교한다. 들어맞지 않으면 `unknown_posture` → reobserve.
  - 위치 후보: 세움이면 보이는 윗면 근처 점, 눕힘이면 주축 중앙의 위쪽 표면점. world/base 좌표와 접근 방향(위에서), 주축 yaw를 낸다.
  - 출력에 `grasp_pose_certified=False`, `from_visible_surface_only=True`를 항상 넣는다.
- **이번 범위에서 하지 않는 것:** 팔 IK·도달성(arm_ik, R6 한계)과 연결, 그리퍼 폭 판정, ROS 발행, 실제 TF.
  - 도달성 연결은 R6 계약(집기 R6 유지)과 얽히므로 별도 요청으로 한다.
- **시험:**
  - (a) 해석적 합성 depth: 원기둥 세움/눕힘, 상자 눕힘. K·TF는 알려진 값을 쓴다. 정답 위치·주축과의 오차 상한을 확인한다(예: 위치 1 cm, yaw 5°, 픽셀 양자화 허용).
  - (b) 가림·가장자리·영역 2개 겹침 → reobserve.
  - (c) stale·교정 미검증 → 기존 hold 그대로.
  - (d) 기존 depth_fixture_v1 20프레임 재생: 주석 bbox를 영역 입력으로 쓰는 oracle 진단이다. 연결률과 자세 판정 분포만 진단으로 기록하고 정확도 주장은 하지 않는다.
  - 출력은 새 폴더 `artifacts/grasp_candidate_fixture_v1/`에만 쓴다.

## 3. 승인 요청
- Q1. 보정 방식(고정 규칙 2개, Clopper-Pearson 단측 95% 상한 ≤ ε .05, 부족하면 hold)과 role 분리 조건이 맞는가. 보정 자료는 실물 원주 회차 중 calibration 전용 회차로 따로 떼는 것을 제안한다. 실제 분할은 원주 자료가 나온 뒤 별도 요청한다.
- Q2. 집기 후보를 "보이는 표면 기반 후보 + 자세 추정 + 불확실하면 reobserve"로 한정하고, IK·도달성은 제외하는 범위가 맞는가.
- Q3. 시험 범위(a)~(d)와 오차 상한, 그리고 기존 fixture 20프레임 재생을 진단으로만 쓰는 것.
- 승인되면 코드·시험을 만들고 결과를 보고한다(L3-22). 이 단계의 운영 연결은 없다.

## 4. 한계
- 보정에 쓸 실제 자료가 아직 없어서 이번에는 경로와 시험만 만든다. ε를 만족하려면 non-target 표본이 많이 필요하다(≥59).
- 세움/눕힘 판정은 단일 시점에서 보이는 면만 보고 한다. 찌그러진 제품은 `unknown_posture`로 빠질 수 있다. 이 경우 reobserve가 맞는 동작이다.
- 오라클 K·TF·plane은 실제 D435 교정이 아니다.
