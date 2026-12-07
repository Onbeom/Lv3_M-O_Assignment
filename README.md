# Lv3_M-O_Assignment — 프로젝트 3: 재활용품 수거 로봇 (TurtleBot3 Waffle + OpenManipulator-X R6)

손목 D435 카메라를 단 모바일 매니퓰레이터로 경기장 안의 재활용품(콜라 캔·포켓볼 소다 페트·초코에몽 팩)을 찾고, 집어서 수거함에 넣는 과제다. 이 저장소에는 그 과정에서 직접 작성한 코드·문서·결과 요약만 넣었다. 원본 튜터 저장소(`waffle-mpx-lyrical`)의 파일은 넣지 않았다.

## 폴더
- `lessons/13-react/`: 주 작업 폴더(스크립트·시험·설계 문서). 원본 저장소와 같은 경로라서 그 저장소 안에 복사하면 그대로 실행된다.
  - R6 팔: 좌표·한계·충돌 검사(`arm_*`, `camera_*`, `R6_*.md`)
  - 촬영 자세·Pi 배포 묶음·펌웨어 감사(`capture_*`, `r6_capture_*`, `make_release_*`, `ARM_SMOOTH_*`)
  - 원주 촬영(`orbit_simple_v2.py`, `orbit_auto_roi.py`, `arm_watch.py`, 명령 `ORBIT_V2T_COMMANDS.md`)
  - 여러 시점 자동 촬영(`orbit_multi_v1.py`, 명령 `ORBIT_MULTI_V1_COMMANDS.md`)
  - 실물 사진 학습: 감사 → 상자 검토 → 색인 → 인식 기준선(`orbit_dataset_audit.py`, `orbit_box_review.py`, `orbit_train_index_v1c.py`, `orbit_ridge_v2.py`, 계획 `ORBIT_TRAIN_PLAN_V1.md`)
  - VLA·주행·운반·놓기 계약과 통합 모의(`vla_*`, `carry_*`, `d5_*`, `mission_*`, `pc_all.py`)
  - 검토 요청·보고 기록(`L3-*.md`, `CODEX_FIX_*.md`)
- `sim/recycle_synth/`: 외부 폐기물 데이터셋(TACO·WaRP) 색인과 기준선
- `tools/project3/`: R6 overlay 준비·FCL 탐침·양자화 실행 도구
- `artifacts/`: 결과 요약만(사진·특징·빌드 산출물은 제외)
  - `orbit_train_v1/`: 감사 결과, 색인 요약, **사용자 상자 검토 기록**(`review/`), 학습 결과(`ridge_v2/RESULTS.md`), 사진 묶음(`sheets/`)
  - `orbit_real_v1/`: 바퀴별 촬영 요약(`summary.json`·`camera_info.json`)
- `patches/`: 원본 저장소 hardware 패키지에 적용한 변경(diff)

## 사진 자료
사진(학습 12바퀴 3,479장)은 용량 때문에 git에 넣지 않는다. 사용자가 모든 장의 상자를 검토한 공유 묶음(`orbit_share_v1`: 사진 + `annotations.jsonl`·`coco.json`·YOLO 라벨)은 따로 공유한다. 라벨 파일은 `artifacts/orbit_share_v1/`에도 있다.

## 주의
- 실물 사진 학습 점수는 같은 날·같은 바닥·라벨마다 한 바퀴에서 나온 것이라 실제 성능이 아니다. 찌그러진 물품은 아직 찍지 않았다.
- 로봇 실물 명령(펴기·촬영)은 각 명령서의 순서와 승인 조건을 따른다. PC가 `/cmd_vel`을 직접 발행하지 않는다(바퀴는 Pi `/robot_task`로만 움직임).
