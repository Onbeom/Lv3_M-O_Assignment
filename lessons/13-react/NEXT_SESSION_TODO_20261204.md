# 다음 세션 할 일 — 로봇 없이 가능한 것만 (2026-12-04, Claude)

사용자 지시(12-04): 원주 촬영은 다른 담당에게 넘긴다. 다음 세션은 **원주 촬영이 아닌 일**부터 하고, **로봇 없이 할 수 있는 일만** 한다.
- 원주 촬영 쪽 최신 상태는 `.claude/STATUS.md` 맨 위 Codex 항목(v13l runtime, 배터리 교체 뒤 rollback 완료)을 따른다.
- 이 세션은 그 실행 경로를 건드리지 않는다: Pi 묶음, `reports/` state, overlay 설치본.

## 규칙 (그대로 유지)
- 커밋·푸시·브랜치 변경은 하지 않는다.
- PC에서 /cmd_vel을 발행하지 않는다.
- 프로세스는 이름으로 종료하지 않는다(`pkill -f` 금지).
- 다운로드:
  - 데이터셋은 사전 허용됨.
  - 모델·패키지는 사용자 승인이 필요하다.
- 원본은 보존한다: Pi 홈·영점·OpenCR 부호, hardware 2개 diff, 합성 v1.
- 추적 파일을 고치면 `TRACKED_CHANGES.md`에 기록한다.
- GPU 8GB에서는 Isaac 렌더와 학습을 동시에 돌리지 않는다.
- 결론은 한국어로 짧게 쓴다.
- 검토 순서: 「Lv3 검토세션」에 먼저 요청하고, 승인 시에만 진행한다. Codex는 필요할 때만 부른다.
- Pi bashrc가 ROS 환경을 자동으로 설정한다. 사용자에게 환경 설정 명령을 주지 않는다.
  - 터미널 1 = PC, 2·3 = Pi.

## ▶ 다음 세션 범위 = 8~11번 (사용자 12-04)
- 사용자 지시: 새 세션은 **8·9·10·11번만** 진행한다. 순서는 TACO 육안검토 → SortWaste 권한 → WaRP258 FP16 기준선 → unknown 거절·depth 위치.
- 1~7번과 12~17번은 이번 범위가 아니다. 원주 촬영 관련(0번)은 이 세션에서 손대지 않는다.
- 회귀시험은 다른 에이전트가 맡는다. 이 세션은 하지 않는다.

### 8번 TACO 이어가기 — 실제 상태와 방법
- **[12-04 완료]** 49장 판정·finalize·check 통과, R5 집계, L3-19 보고(회신 대기). index_v4는 승인 뒤. 9번 SortWaste: 사진 라이선스 미명시 → 보류 유지. 상세 STATUS 0-CE. **index_v4 생성 완료(L3-19 C1~C4, STATUS 0-CF), Lv3 결과 승인·현재본 확정.** 다음은 10번.
- 기록된 판정: S1_00~02. 이전 세션은 S1_03을 화면으로 열어 보기만 했다. `decisions.json`에는 아무것도 쓰지 않았으므로 **S1_03부터 새로 판정한다**.
- 남은 시트:
  - S1_03~13 (11장)
  - S2_00~05 (pack, 출처 사진 + bbox)
  - S3_00~20 (EXIF)
  - S4_00 (병합·교차쌍)
  - Z_00~04 (zoom 54칸, 미답)
- 기록 형식: `decisions.json`의 `views`에 시트마다 항목 1개를 추가한다.
  - 형식: `{"sheet": "S1_03.jpg", "sha256": <sheets_index.json 값>, "reject": {"<aid>": "이유"}, "zoom": [aid, ...]}`
  - reject와 zoom에 없는 aid는 accept로 처리된다.
  - 같은 aid를 reject와 zoom에 동시에 넣을 수 없다.
- 판정 기준(`criteria` 필드): 음료 캔, 투명 음료 PET, 음료 팩이 분명히 보일 때만 accept한다.
  - 조각, 심한 가림, 종류 불분명, 라벨 오류, bbox·회전 불일치는 reject한다.
  - 재라벨은 하지 않는다.
  - 찌그러진 캔이라도 캔이 분명하면 accept한다(S1_00~02와 같은 기준).
- 필수 조건(`check`가 검사):
  - 짧은 변 < 96 px인 crop은 Z 시트 판정이 있어야 한다.
  - pack은 S2 판정, EXIF 플래그가 있는 crop은 S3 판정이 있어야 한다.
  - zoom을 요청했으면 Z 시트에서 답해야 한다.
  - 기존 Z_00~04에 없는 aid를 zoom하려면 먼저 아래 명령으로 시트를 만든다.
    `python3 sim/recycle_synth/taco_review_sheets.py zoom artifacts/external_waste_v3/index_v3/manifest.jsonl artifacts/external_waste_v3/taco_review_v1 Z_05.jpg <aid...>`
- 시트를 모두 판정한 뒤 실행할 명령:
  - `python3 sim/recycle_synth/taco_review_sheets.py finalize artifacts/external_waste_v3/index_v3/manifest.jsonl artifacts/external_waste_v3/taco_review_v1 artifacts/external_waste_v3/taco_review_v1/decisions.json`
  - 다음으로 `check`를 같은 인자로 실행한다.
  - 그다음 R5 집계, 「Lv3 검토세션」 보고, 승인 뒤 index_v4를 만든다.
- 시험: `sim/recycle_synth/test_taco_review_sheets.py` (7개).
- 이 세션이 만든 시트 47장과 `sheets_index.json`의 SHA는 바꾸지 않는다.

## 순서

### 0. 원주 촬영 관련 — 8~11번 세션(「VLA 261204 5」)만 손대지 않는다 (사용자 12-04)
- **이 제한은 8~11번을 맡은 세션에만 해당한다.** 원주 촬영과 회귀시험을 맡은 다른 계정 Claude/다른 에이전트는 아래 파일을 수정할 수 있다.
- 8~11번 세션이 손대지 않는 범위:
  - r6_capture_move(팔 펴기·접기 도구)
  - make_capture_profile, orbit 계약·recorder, view_jpeg
  - Pi 묶음 v13~v13l, overlay, state 파일
  - 원주 명령 문서
- 위 파일의 시험 추가, 정리, 철회 표시도 하지 않는다.
- 1~4번 목록은 사용자 지시로 삭제했다.

### 1. 시작 확인 (읽기만)
4. `TRACKED_CHANGES.md`를 대조한다: `git status`의 수정 파일이 기존 hardware 2개뿐인지 확인한다.

### 2. 원주 자료를 받은 뒤 처리 준비 (촬영 코드·Pi는 건드리지 않음)
5. 별도 후처리 도구 `capture_session_qc.py`를 v13l recorder 출력 형식에 맞춘다. 이 도구는 이미 찍힌 파일만 읽는다.
   - 출력 형식: 5 Hz 연속 + 대표 30 key_view, operator_observed provenance.
   - QC 항목: 파일 무결성, 실제 회전 각, RGB-depth 동기, 흔들림, 가림, 누락.
   - 시험 데이터는 기존 `capture_runtime_v13l_measure`나 가짜 회차로 만든다.
6. 회차 → 선별·주석 → split 규칙을 문서로 확정한다.
   - 같은 회차의 모든 frame과 crop은 한 split에 넣는다.
   - 계획: 13회차(구긴 3 포함), 5품목×세움/눕힘.
   - 검증 분할은 Lv3가 승인한 6×6° 층화·±5° 제외를 따른다.
7. 원주 자료 → 합성 보완 → VLM/VLA 학습으로 가는 연결 계획을 쓴다.
   - 근거: `ORBIT_CAPTURE_PLAN_20261204.md`, `sim/recycle_synth/PRODUCT_V3_PLAN.md`.
   - 새 180장은 training_eligible=false다. 실물 외관을 반영하는 방법을 정한다.

### 3. 외부 자료 (TACO·WaRP)
8. TACO 육안검토를 재개한다. S1_00~02는 끝났으므로 **S1_03부터** 한다.
   - 도구: `sim/recycle_synth/taco_review_sheets.py`.
   - 결과 기록: `artifacts/external_waste_v3/taco_review_v1/decisions.json`.
   - zoom 요청 16개는 Z 시트로 처리한다.
   - 끝나면 finalize → check → R5 집계 → Lv3 보고 → 승인 뒤 index_v4.
   - L3-13 조건(R1~R5)을 따른다. TACO는 승인 전 학습·임계값에 쓰지 않는다.
9. SortWaste 사진 권한을 확인한다. 확인될 때까지 보류한다.

### 4. 인식·위치
10. WaRP train258 고정 FP16 기준선을 진행한다: 계획·도구 → Lv3 → 학습 → 새 holdout14 단독 평가 1회.
    - 기존 33개로 반복 튜닝하지 않는다.
    - dev의 can/pack 0개로 모델을 고르지 않는다.
    - 근거: `EXTERNAL_V2_TRAIN_PLAN.md`.
    - **[12-04 완료] L3-20 승인·C1 반영 후 실행, holdout14 9/14(.643) 1회 소진. EXTERNAL_V2_TRAIN_RESULTS.md. Lv3 결과 승인.**
11. unknown 거절 보정 경로와 물체 영역+depth → 집기 위치 연결 코드를 만든다.
    - depth oracle fixture로 시험한다.
    - **[12-04 완료] L3-21 C1~C8 반영 구현·시험21, RECOG_GRASP_LINK.md, L3-22 조건부 승인·C1 독립 seed 확인(L3-23) → 완료.**
    - 실제 제품 성능은 실물 자료가 나온 뒤 확인한다.

### 5. VLA·IK
12. `VLA_R6_CONNECT_PLAN.md`를 진행한다.
    - **[12-04] L3-24 조건부 승인 → 구현·시험(새33+회귀85) 완료, **완료** — L3-25 반영분 Lv3 승인. 세션 「VLA 261204 7」. STATUS 0-CN. 다음 13번(L3-26).**
    - R6 준비 실패 시 차단(fail-closed) 프로필.
    - 바퀴 접근과 팔 집기를 분리한다.
    - 주행 자세 프로필.
    - 새 제품 접근의 유용성 평가 설계까지 한다.
    - 단순 이미지로 행동 정답을 만들지 않는다. 다른 로봇의 궤적을 우리 팔에 섞지 않는다.

### 6. 지도·주행 (모의까지)
13. native 맵 SE2 차체 fixture를 검토한다.
    - 명목 접근점, keepout, 좁은 틈, 팔·적재물 돌출, 3 bin 정합.
    - **[12-05] 완료 — L3-27 승인(STATUS 0-CQ). 이어서 D1 2.5 cm 격자 비교 + D3 (b)(c) 운반 관측 설계 → L3-28. D3(a)/TTL 완화는 사용자 결정 대기.**
14. 실제 맵 조건으로 ROS 모의를 한다.
    - 모의 범위는 Lv3 승인 뒤 정한다.
    - RPP/DWB를 같은 조건에서 추가 비교한다.
    - 운반은 카메라로 이미 확인한 경로만 다닌다는 규칙을 코드에 반영한다.

### 7. 8GB 경량화
15. 이미 캐시된 작은 text LLM으로 문맥 비교를 격리해서 계획하고, 한국어 24문항 평가를 준비한다.
    - 새 모델 다운로드는 승인을 받는다.
    - Gemma 영상 기능 자리를 text-only 모델로 바꾸지 않는다.
    - int8은 메모리 절감만 보고 채택하지 않는다.

### 8. 통합
16. 새 모듈을 pc_all·ROS에 production으로 연결하고 모의 범위를 검토한다.
    - 새 모듈: 미션 FSM, MockIO, 센서 watchdog, 인식 consumer.
    - 연결 뒤 R1~R3 회귀와 offline_checks를 다시 돌린다.
    - 음성 → 탐색 → 인식 → 접근 → 집기 → 운반 → 놓기 흐름을 모의로 검증한다. 취소, 새 지시, 통신 끊김, 실패 복구를 포함한다.

### 9. 기록
17. 작업 단위마다 STATUS 맨 위, AGENTS 최신 줄, 이 파일의 체크를 갱신한다.

## 로봇이 필요해서 이번 목록에서 뺀 것 (참고)
- 실물 팔의 현재 위치 확인과 배터리 전압 확인.
- 원주 촬영 13회차, 프로파일 재측정, 접기(fold 8b762293 `--operator-watch`). 담당은 Codex/다른 담당이다.
- controller_manager IO 경고 계측(`DRIVER_TIMING_DIAG.md`). 오프라인 준비는 끝났다.
- 펌웨어 실제 탑재본과 모드, goal 동기화 확인(`FW_GOAL_SYNC_AUDIT.md`).
- 16:06 OpenCR USB 리셋의 원인 확정(전원 강하 가설). 실측이 필요하다.
- 실제 TF와 몸 마스크(옛 `~/self_mask.json`은 R6 이전 것), 실제품 집기, 실제 맵 운반, 동시 부하 측정, 전체 실물 회귀.
