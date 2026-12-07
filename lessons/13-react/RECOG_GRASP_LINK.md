# 11번 unknown 거절 보정 경로 + 영역·depth → 집기 위치 후보 (2026-12-04, L3-21 조건부 승인 C1~C8 반영)

코드와 CPU 순수 시험만 만들었다. 운영 연결, 모델 실행, GPU, ROS, 로봇은 0이다. `recycle_geometry.py`는 바꾸지 않았다(SHA 06e524c5…).
실제 보정 수치와 실제 제품 성능은 실물 자료가 나온 뒤 별도로 요청한다.

## 파일
| 파일 | SHA | 시험 |
|---|---|---|
| `recycle_reject_calib.py` | ae7b37d8… | `test_recycle_reject_calib.py` 8 |
| `recycle_grasp_candidate.py` | d3269d29… | `test_recycle_grasp_candidate.py` 8 |
| `replay_grasp_fixture.py` | c0a9f553… | (d) 진단 재생 |

- 기존 `test_recycle_geometry.py` 5개를 포함해 21개가 통과했다(시스템 python, IsaacLab venv 둘 다).
- 실행 명령(lessons/13-react 안): `python3 -m unittest test_recycle_reject_calib test_recycle_grasp_candidate test_recycle_geometry`

## unknown 거절 보정 (`recycle_reject_calib.py`)
- **C1 임계값 선택:** 격자를 미리 기록한다. 격자는 엄격→느슨 순으로 엄격히 감소해야 하며, 아니면 거부한다.
  - 엄격한 값부터 차례로 검사하고, 처음 실패하는 곳에서 멈춘 뒤 그 직전 값을 채택한다.
  - 첫 값부터 실패하면 `insufficient_calibration`이 되고 gate는 hold한다.
  - 판정 조건: non-target 단위 오수락률의 Clopper-Pearson 단측 95% 상한 ≤ ε(.05).
  - 점수가 고정되면 오수락 수는 threshold를 낮출수록 줄지 않는다. 그래서 순서가 맞는 격자에서는 실패 뒤 다시 통과하는 값이 생기지 않는다. 순서가 틀린 격자는 거부한다(시험 포함).
- **C2 규칙 하나만 사용:** primary 규칙(top1 또는 margin)을 보정 전에 고정한다. 다른 규칙은 `secondary_rule_record_only`에 기록만 하고 gate는 쓰지 않는다.
- **C3 독립 단위:** 단위는 `unit_id` = non-target 물체×회차다. 회차 안 프레임 중 하나라도 accept되면 그 단위 전체를 오수락으로 센다.
  - 같은 회차 100프레임은 n=1로 센다(시험 포함).
  - 오수락 0이어도 non-target 단위가 59개 이상 있어야 한다(58개면 insufficient, 시험 포함).
- **C4 자료와 gate 일치:**
  - 원주 계획(5종×세움/눕힘)에는 non-target이 없다. 보정하려면 **non-target 회차(실제 방해물·다른 쓰레기)를 59개 이상 추가 촬영**해야 한다.
  - 목표끼리의 혼동(예: pet→can)은 이 보정이 다루지 않는다. 대신 단계마다 `target_units_with_cross_target_confusion`으로 기록한다.
  - `calibrated_gate`는 아래가 모두 맞을 때만 accept/reject/reobserve를 낸다. 하나라도 틀리면 hold다.
    - calibration.json SHA
    - 별도 approval 파일(`approved:true`, `calibration_sha256` 일치. calibration.json 자체는 `approved=false`로 남는다)
    - score_path: freeze SHA, 전처리 spec SHA, model revision
  - 기존 `classification_gate`는 그대로 둔다.
- role 분리: calibration role만 받는다. train·holdout·평가 자료와 id·source_group·sha256 중 하나라도 겹치면 거부한다.

## 집기 위치 후보 (`recycle_grasp_candidate.py`)
- **처리 순서:**
  - `candidates()`가 먼저 hold를 판단한다(교정 미검증, stale, 시각 불일치).
  - 같은 규칙으로 군집 화소를 다시 구한다. 군집 bbox 목록이 `candidates()`와 다르면 RuntimeError로 중단한다(fail-closed).
  - 영역과 군집을 bbox IoU ≥ .30으로 연결한다. 한 영역에 군집이 2개 붙거나, 한 군집에 영역이 2개 붙으면 `ambiguous_association`이다.
- **reobserve 사유:**
  - `low_depth_fill`: 영역 안 유효 depth가 50% 미만
  - `no_depth_cluster`
  - `frame_edge`
  - `too_few_points`: 40점 미만
  - `unknown_posture`: 실측 치수와 맞지 않거나, 세움과 눕힘이 둘 다 맞음
  - **C7:** 이 모듈은 사유만 낸다. 재관측 횟수를 세거나 포기하는 판단은 상위 행동 쪽 예산으로 별도 요청한다.
- **미리 기록한 상수:**
  - TOP_Q .98: 보이는 꼭대기 높이
  - TOP_BAND 10 mm: 이 띠의 extent 중앙으로 평면 중심을 잡고, 이 띠로 주축을 잡는다
  - BODY_Q .80: 세움일 때 집는 높이
  - EXTENT_Q .02/.98
  - YAW_MIN_RATIO 1.3
  - 허용폭 15 mm + 10%
  - 제품 치수(TRACK_ITEMS_MEASURED): 콜라 133/52.5, 포켓볼 170/52.8(장식 제외), 초코에몽 118×50×37
  - 이 상수들은 해석적 fixture로 개발하는 동안 정했다.
- **C5 yaw:** 세운 물체는 항상 `yaw=None`, `yaw_defined=false`다. 누운 물체는 길이/폭 ≥ 1.3일 때만 yaw(mod π)를 낸다.
- **C6 제품별 처리:**
  - 포켓볼 장식을 단 상태(+40 mm 가정)는 `unknown_posture`로 빠진다(시험).
  - 무라벨 투명 PET는 depth가 비면 `low_depth_fill` → reobserve가 정상 동작이다(시험). 실물에서 이 제품만 늘 reobserve가 될 수 있다.
  - 초코에몽 지붕은 집는 높이를 BODY_Q로 잡는다. 지붕 모형(능선)을 넣은 시험에서 집는 높이가 지붕 시작 높이보다 낮았다.
- **출력:** `centre_world`, `grasp_point_world`, 접근 방향(평면 법선 반대 방향), `posture`, yaw. 항상 `grasp_pose_certified=False`, `from_visible_surface_only=True`다.
- **제외:** IK, 도달성, R6 한계, 그리퍼 폭, ROS, 실제 TF.

## 시험 (C8)
- **해석적 ray-cast depth**: 640×480, f 457.6, 카메라 높이 .30 m, 대상까지 약 .47 m.
  - 조건 3가지: 잡음 0, σ 3 mm, σ 4 mm. 고정 seed와 정수 mm 양자화를 적용했다.
  - 세운 콜라: yaw_defined=false
  - 누운 콜라: yaw .5 rad
  - 누운 초코에몽: yaw 1.0 rad
  - 세운 포켓볼
  - 세 조건 모두 위치 ≤ 1 cm, yaw ≤ 5°를 지켰다.
- 같은 조건을 seed 10개로 반복한 30회 개발 측정의 최대 오차:

| 대상 | 최대 위치 오차 | 최대 yaw 오차 |
|---|---|---|
| 세운 콜라 | 4.3 mm | — |
| 누운 콜라 | 5.9 mm | 1.2° |
| 누운 초코에몽 | 3.8 mm | 0.75° |
| 세운 포켓볼 | 4.8 mm | — |

- reobserve와 hold 경로도 확인했다: 가장자리, 두 캔을 한 영역으로 감쌈, 빈 영역, 투명 depth 70% 손실, 교정 미검증, stale.

## (d) 기존 depth fixture 20프레임 진단 재생 — 진단만, 정확도 주장 없음
- 출력: `artifacts/grasp_candidate_fixture_v1/`(summary SHA 22ce150d…). 입력 pilot20 meta·labels SHA는 depth_fixture_v1과 같다.
- 주석 bbox와 class를 영역 입력으로 쓴 oracle 진단이다.
- 영역 60개 결과:
  - 연결률 1.0(no_depth_cluster·ambiguous 0)
  - candidate 30, reobserve 30(frame_edge 7, unknown_posture 23)
- 자세 분포. 대부분 찌그러진 변형이고, None은 reobserve다:

| 주석(종류/자세/상태) | 결과 분포 |
|---|---|
| can/누움/찌그러짐 | 누움 2, None 5 |
| can/누움/온전 | 누움 1 |
| can/세움/찌그러짐 | 세움 7, None 5 |
| pack/누움/찌그러짐 | 누움 4, None 4 |
| pack/세움/찌그러짐 | 세움 4, None 8 |
| pet/누움/찌그러짐 | 누움 3, None 5 |
| pet/세움/찌그러짐 | 세움 8, None 3 |
| pet/세움/온전 | 세움 1 |

## 한계
- 보정에 쓸 실제 자료(non-target 59회차 이상)가 아직 없다. 경로와 시험만 있다.
- 집기 후보는 단일 시점에서 보이는 표면만으로 만든다. 찌그러진 제품은 `unknown_posture`가 자주 나온다.
- 투명 PET는 depth 손실로 reobserve가 반복될 수 있다.
- K·TF·plane은 oracle이며 실제 D435 교정이 아니다.
- 실제 D435 잡음에는 가장자리 flying pixel과 다중 경로가 있다. 이번 시험은 가우시안과 양자화만 다룬다.

## L3-22 C1 독립 seed 1회 확인 (상수 고정, 재조정 없음)
- 고정한 상수: ASSOC_IOU, MIN_REGION_DEPTH_FILL, MIN_POINTS, MIN_BAND_POINTS, TOP_Q, TOP_BAND_M, BODY_Q, EXTENT_Q, YAW_MIN_RATIO, TOL_ABS_M, TOL_REL, PRODUCTS.
  - 값 JSON의 SHA는 0fa341a9…이고, 모듈 SHA는 d3269d29…로 바뀌지 않았다.
- 실행 조건:
  - 개발에 쓰지 않은 seed 1000~1019(사전 기록)
  - 잡음 σ 3 mm, 4 mm
  - 4가지 경우를 각각 40회(seed 20개 × σ 2개), 모두 1회씩 실행했다.
- 결과: 160회 모두 candidate였다. 자세 오판·위치 1 cm 초과·yaw 5° 초과·yaw_defined 오류는 모두 **0건**이다.

| 경우 | 최대 위치 오차 | 최대 yaw 오차 |
|---|---|---|
| 세운 콜라 | 4.5 mm | — (yaw 미정의 확인) |
| 누운 콜라 | 6.1 mm | 0.85° |
| 누운 초코에몽 | 3.9 mm | 0.61° |
| 세운 포켓볼 | 4.9 mm | — (yaw 미정의 확인) |

- 출력은 `artifacts/grasp_candidate_seedcheck_v1/`에 있다: summary.json, runs.jsonl, 실행한 스크립트 사본. 시험 파일에는 넣지 않았다.
- 한계: 이번에 새로 바꾼 것은 잡음 seed뿐이다. 물체 위치·자세·카메라 배치는 개발 때와 같다. 다른 배치에서도 같은 결과가 나오는지는 확인하지 않았다.
