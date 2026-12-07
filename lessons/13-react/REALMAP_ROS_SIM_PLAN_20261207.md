# 14번 실제 맵 조건 ROS 모의 계획 (2026-12-07, Lv3 L3-45 요청, 실행 0)

## 1. 근거와 현재 상태
- 12-02 rooms 모의 RPP/DWB 1회씩(compare_dwb_rpp, 격리·정리 0 잔류, 승인 범위 종료). 실제 p3 지도 조건은 미검증.
- 지도 파생본 artifacts/p3_maps_v1(free_thresh .19), 명목 layout fit, run4/run8 bin_aligned 경로 상태, se2 fixture v2.
- lidar_explore_mock `--world project3`는 옛 4.434×6.334 도면이라 p3_A/B/C 실측 조건으로 쓰지 않는다(PLAN 차단 3).

## 2. 제안 단계 (단계마다 따로 승인, 한 번에 한 설정·한 회차부터)
**A. 세계 생성(비ROS, 승인 시 구현):** `realmap_world.py` — p3 지도 파생본 점유 칸 → 모의 벽 세그먼트(.02 격자 그대로,
  compare_map native2cm 방식), 명목 tape(바닥 표시만, 라이다 안 보임)·수거함 3개(196×246, 뒷·옆벽 .160, 앞 입구)를 layout fit에 놓음.
  검사: 세계↔지도 ±1칸, 수거함·tape 좌표 manifest, 지도 SHA.
**B. Nav2 비교(ROS, 격리):** run_compare 인프라 재사용(도메인 77/78·LOCALHOST·PID/PGID 소유권·자기 그룹만 정리),
  Nav2 → /nav_cmd_vel → bridge → /robot_task → 모의 Pi 실행기(PC /cmd_vel 발행 0). RPP/DWB YAML은 기존 초안 사본.
  목표: (i) 출발 → 수거함 정면 도킹 접근점(run4 bin_aligned strict 상태 중 지도별 1개) (ii) 출발 → 물품 접근점(B·C pet 도달 상태).
  처음엔 지도 B, 목표 (i) 하나, RPP→DWB 각 1회. 판정 = 12-02와 같은 지표(xy ≤.12·yaw ≤.20·충돌 0·관측 유효), 사후 기준 변경 금지.
**C. 운반 규칙 코드 반영(“카메라로 이미 확인한 경로만”):**
  운반 목표는 NavigateToPose로 보내지 않는다. `carry_route_gate.py`(새 파일):
  1) 탐색 중 모의 카메라 시야(drive_v2 자세 frustum, 바닥 칸)로 carry_rules_v2.EvidenceMap에 seen_clear 기록,
  2) 운반 시 ComputePathToPose로 경로만 받고, 경로의 차체+팔+적재물 외곽(E1v2′) 칸이 전부 seen_clear·불확실도 예산 안일 때만
     FollowPath에 그 경로를 그대로 넘김, 아니면 정지(라이다 막힘이면 확인 칸 안 우회 재계획, 없으면 정지 대기),
  3) 실행 중 cross-track 오차가 증거 여유(EVIDENCE_POS_MARGIN_M) 넘으면 정지.
  RPP/DWB 지역 제어기가 경로를 벗어날 수 있으므로 3)이 핵심 검사다. 모의에서 확인 칸 밖 경로 요청이 거부되는지 반례 시험 포함.

## 3. 한계·범위 밖
명목 layout fit·URDF·튜터 수거함, 물리 접촉 없음, AMCL 모의 잡음만. 실제 Pi·도메인 23·GPU·Isaac 동시 사용 0.
다중 seed·튜닝 비교는 B 1회씩 통과 뒤 별도 승인. 결과는 기본 제어기 교체 근거가 아님.

## 4. Lv3에 묻는 것
- A(비ROS 구현)·C(순수 로직+시험) 구현 승인, B는 A·C 검토 뒤 실행 승인 받기로 순서 승인 여부.
- 목표 선택(지도 B, bin 접근 1개)·판정 기준 재사용 승인 여부.
