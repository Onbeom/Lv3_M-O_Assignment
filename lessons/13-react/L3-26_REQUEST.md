# REQ-20261204-L3-26 — 13번 native 맵 SE2 차체 fixture 검토: 명목 접근점·keepout·좁은 틈·팔/적재물 돌출·3 bin 정합 (계획·범위 승인 요청)

세션 「VLA 261204 8」(사용자 "13번부터"). 근거 `NEXT_SESSION_TODO_20261204.md` 13번, `nav_cfg/real_maps/README.md`, `verified_carry.py`, `ref/project3_closed_layout.png`, `artifacts/p3_maps_v1`(prepare 승인본), `artifacts/drive_pose_v1`.
이번 범위는 **PC 로컬 순수 계산·시험·문서**만이다. ROS/Nav2 실행, RPP/DWB(14번), GPU, 다운로드, Pi·로봇, 원주 촬영 파일은 다루지 않는다. **승인 전 코드 0**(아래 §0 진단은 scratchpad 일회 계산, 저장소 파일 변경 0).

## 0. 확인한 현재 상태 (근거)
- 지도: `~/p3_A/B/C.{pgm,yaml}` 원본 불변, 파생 `artifacts/p3_maps_v1`(free_thresh .19, unknown 보존, 5 cm). fit은 STATUS 0-C 근사(A +4.0°/(.44,.32), B −.5°/(.40,.38), C +.5°/(.38,.36); 벽까지 거리 중앙 .9~2.0 cm, 90% 4.5~5.4 cm).
- 기존 v1 fixture(`footprint_planning.py`, 미완성 재검토 상태): Nav2 footprint `[-.205,.125]×[±.16]`, 8방향, raster+명목 테이프 205 mm 정사각(전체 keepout)+명목 bin. 결과 A/B/C 모두 수거1/3만 경로, 수거2·bin 3개 없음.
- **§0 진단(이번에 다시 계산):** v1 조건에서 출발점 도달 가능 영역은 세 지도 모두 설치도 x ≤ 1.37 m(서쪽 절반)뿐이다. 원인은 **벽–구역–벽 사슬**: N벽–I2–T2–T1–T3–I1–S벽이 맵을 동·서로 나누고, 사슬의 틈이 모두 차체 폭 .32보다 좁거나 거의 같다.
  | 틈(설치도 명목) | 최소 거리 |
  |---|---|
  | T2–I2 | .228 |
  | T3–I1 | .261 |
  | T1–T2 | .311 |
  | T1–T3 | .345 (가장 넓음, 한쪽 여유 1.25 cm < fit 90% 오차 4.5 cm) |
  | (참고) T2–T3 .435, bin–bin .254, bin–동벽 .032, bin(캔)–I1 .522 |
  → **"테이프 구역 전체 keepout + 현재 차체"로는 bin 3개와 수거2에 갈 수 없다.** 이것은 v1의 이산화 한계가 아니라 명목 기하 결론이다(실측 아님).
- bin 3개: 세 지도 모두 명목 bin 사각형 안에 점유 셀이 없다(점유는 x ≥ 2.28 동벽뿐). 즉 **어느 지도에도 bin이 관측되지 않았다**(C의 상자 1개도 이 사각형에는 없음). bin 정합은 지도로 할 수 없고 실물 관측(AprilTag ID 30/31/32)이 필요하다.
- bin 치수 불일치: 설치도 196×246 mm vs 실측 회수통 24.5×16×19.5 cm(턱 2.5, 벽 .31). 라이다(.132 m)는 19.5 cm 본체는 보지만 턱은 못 본다.
- 차체 앞 불일치: Nav2 footprint 앞 **.125** vs URDF base 충돌 상자 앞 **.069**(`approach_r6.BASE_FRONT_X`). 실측 없음.
- 주행 자세 drive_read3_v1 명목 FK: 팔 링크 원점은 모두 x ≤ .004, |y| ≤ .04(EEF x .004, z .334) → 팔은 차체 위에 접혀 있어 수평 돌출은 작을 것으로 보이나 형상(mesh) 기준 계산은 아직 없다. **운반 자세(물건을 든 자세)는 아직 정의되지 않았다.**
- `verified_carry`: 운반은 기주행 이력을 거꾸로만, 이동 원판(disk) capsule 셀이 모두 30 s 안의 카메라 확인 바닥이어야 함. 차체 뒤 모서리만으로 원판 반경 ≥ .26 → 원판 폭 ≥ .53 + 셀 반대각선. 벽·bin 셀은 카메라로 "빈 바닥"이 될 수 없으므로 **폭 ≈ .6 m 미만 통로·bin 바로 앞은 원판 모형으로는 운반 불가일 가능성이 크다**(계산으로 확인 예정).

## 1. 반대 의견 (가감 없이)
1. 구역 keepout을 줄이거나 여유를 깎아 경로를 만드는 것은 하지 않는다(README 규칙 유지). 대신 **근거 있는 상태 전이**를 제안한다: 구역 keepout은 그 구역 바닥 전체를 보정된 카메라로 본 뒤에만 "관측된 물체 외곽 + 여유"로 바뀌고, 집기 뒤 새 관측으로 빈 것이 확인되면 해제된다. 이 전이 없이는 대회 명목 배치에서 bin에 갈 방법이 없다. fixture는 이 전이를 **가정 시나리오**로만 계산하고 운영 허가는 만들지 않는다.
2. 운반 원판 모형은 지금 기하에서 bin 앞·좁은 통로 운반을 막을 수 있다. 원판 모형을 완화하는 코드 변경(verified_carry)은 이번 범위가 아니다. fixture는 원판과 방향 다각형 둘 다 계산해 차이를 보고만 하고, 바꿀지는 결과 보고(L3-27) 때 판단받는다.
3. p3_A/B/C는 연습용 지도일 가능성이 있다(대회는 도면 7개 중 추첨). 그래서 도구는 설치도 좌표를 JSON 입력으로 받게 하고, 하드코딩된 FITS/GOALS는 새 파일에서 쓰지 않는다.

## 2. 산출물 (모두 새 파일, 기존 파일 byte 불변)
위치 `lessons/13-react/nav_cfg/real_maps/`. 불변 확인 대상: `planning.py`·`footprint_planning.py`·`prepare.py`·기존 시험 3개·`verified_carry.py`·`approach_r6.py`·`drive_pose_contract.py`·nav2 yaml·`artifacts/p3_*_v1/v2`.

### A. `p3_layout_nominal_v1.json` (설치도 입력)
- 외벽·I1·I2 선분, 테이프 구역 3개(205 mm), bin 3개(**설치도 196×246 ∪ 실측 160×245+턱 25 mm 중 큰 쪽**, 입구 −X, 종류 can/pet/pack·태그 ID), 출발 (.55,.55,+X), 지도별 fit과 불확실도(±.03 m, ±1°), 출처·SHA. 값은 설치도/STATUS 0-C에서 그대로 옮기고 새로 정하지 않는다.

### B. `se2_envelope.py` (외곽 다각형, 순수)
- E0 차체 = Nav2 footprint(앞 .125; URDF .069보다 큰 쪽 사용, 실측 아님 표시).
- E1 주행 = E0 ∪ 팔 형상 수평 투영 볼록 외곽. 팔은 drive_read3_v1 STUDY_LIMITS(중심 ±10°) 표본(기존 `drive_pose_study.study_poses` 재사용, 계산만)에서 `export_geometry` 형상으로 계산, +.01 m.
- E2 운반(**가정**) = E1 ∪ EEF 위치의 적재물 원(반경 = 제품 실측 최대 반대각선, 몬스터 PET 눕힘 .170 m 기준 + .02). 운반 자세 미정의이므로 `carry_pose_defined=False`로 기록, 운영 사용 금지.
- 각 외곽의 원판 반경(verified_carry용)도 함께 기록.

### C. `se2_fixture_v2.py` (계산, 순수)
1. **좁은 틈 표** — 설치도 명목 틈과 지도 raster 측정 틈(fit 적용)을 같이, E0/E1/E2 폭 대비 여유. fit 불확실도 반영 최소값.
2. **구역 상태 시나리오** — 구역마다 `keepout`(205 mm 전체 + .02) / `observed`(물체 외곽 + .05, 물체 위치·자세는 구역 안 격자 5×5 × 세움/눕힘 0°/45°/90°/135°, 제품 3종 실측 치수) / `cleared`. 시나리오: S0 전부 keepout, S1 관측 가능한 구역만 observed, S2 순서별(집은 구역 cleared).
3. **SE2 탐색** — 16방향(22.5°), 5 cm native 격자, 전후진·제자리 회전, 다각형 외곽 충돌(분리축, 셀 정사각형 기준), 중간 표본 변위 여유는 v1 방식 유지. unknown=blocked.
4. **명목 접근점** — 구역: 구역 중심을 향하는 링(16 방위 × 앞 끝–구역 거리 .05~.25), 각 후보에서 구역 격자 점 중 `approach_r6.reachable_nominal`(R6, 계산만) 통과 비율. bin: 입구(−X) 정면 후보, 앞 끝–bin 면 거리, joint1–bin 입구 중심 수평 거리(명목 OM-X 도달 표시만, 놓기 가능 인증 아님).
5. **fit 민감도** — 지도마다 dx,dy ∈ {−.03,0,+.03}, dθ ∈ {−1°,0,+1°} 27조합. "robust" = 전 조합 통과. 명목 단일 결과와 분리 보고.
6. **3 bin 정합** — 명목 bin이 지도 점유·unknown과 겹치는지, bin이 지도에 관측되었는지(현재 모두 아님), bin 사이·동벽 간격. 결과는 `bin_observed=False`, `registration_source='nominal_layout_only'`.
7. **운반 규칙 오프라인 재생** — 출발 → 구역 관측 → bin 방문(관측) → 구역 집기 → bin 귀환 순서로 외향 경로를 만들고, `drive_pose_v1/floor_view.json` 바닥 시야 다각형을 경로를 따라 찍어 카메라 확인 셀을 만든 뒤, `VerifiedCarry`(가상 시계, 속도 .08 m/s·.20 rad/s)로 lock_return 가능 여부를 원판 반경 그대로 검사. 같은 경로를 방향 다각형 swept로도 계산해 비교만. evidence_ttl 30 s 안에 귀환 시작이 가능한지 시간도 보고.
- 출력 `artifacts/p3_se2_fixture_v2/`: `results.json`(지도×시나리오×목표: path_found·사유·노드·접근점·robust 여부), `gaps.json`, `bins.json`, `carry_replay.json`, 지도별 PNG, `pre/post/new_files_sha256.txt`. 모든 결과에 `operational=False`, `ros_started=False`, `real_envelope_verified=False`.

### D. 시험 `test_se2_fixture_v2.py`
- 다각형–셀 분리축 판정을 촘촘한 점 샘플 brute force와 대조(무작위 200 자세).
- v1 재현: E0 + 8방향 + S0에서 bin·수거2 경로 없음(§0과 일치).
- 합성 복도: 폭 W 통로에서 E0 통과 경계가 W ≈ .32 + 2·여유 근처에서 바뀜.
- 구역 상태 전이: keepout→observed는 "구역 전체 관측" 플래그가 True일 때만, cleared는 새 관측일 때만; 플래그 문자열 "true"/1 거부.
- fit 27조합 중 하나라도 실패면 robust False.
- 운반 재생: 기주행 밖 셀 하나면 lock_return 거부, 30 s 초과 시 거부(기존 VerifiedCarry 동작 그대로 확인).
- 기존 `test_planning`·`test_footprint_planning`·`test_prepare` 재실행, 대상 파일 SHA 불변 확인.

## 3. 판단 요청
- **Q1** 구역 keepout → observed(물체 외곽+.05) → cleared 전이를 fixture 가정 시나리오로 계산하는 것(운영 허가 아님) — 허용? 여유 .05 적정?
- **Q2** 충돌 외곽은 Nav2 앞 .125 사용. `approach_r6` standoff(.069 기준 .10 → Nav2 앞 기준 .044)의 불일치는 기록만 하고 12번 코드는 이번에 바꾸지 않음 — 동의? (후속 요청으로 분리)
- **Q3** 운반 외곽 E2를 "가정(운반 자세 미정의)"으로 계산·보고만 — 동의?
- **Q4** bin 크기는 설치도·실측 중 큰 쪽 사용 — 동의?
- **Q5** robust 기준 fit ±.03 m/±1°(27조합)와 외곽 패딩 .01(v1과 같음) — 충분? 더 큰 값(±.05) 요구 시 지정 바람.
- **Q6** §0의 "전부 keepout이면 bin 불가" 결론을 STATUS·README에 명목 기하 결론으로 기록 — 동의?

## 4. 하지 않는 것
ROS/Nav2·costmap 필터 실행, 경유점 파일의 운영 반영, RPP/DWB 비교(14번), verified_carry·approach_r6·Nav2 footprint 변경, Pi·로봇·원주 파일, 새 다운로드·GPU.

다음 번호 L3-27(구현 결과 보고).
