# L3-48 보고 — 14번 A `realmap_world.py` 결과 (2026-12-07)

근거: L3-45 Q3(A·C 먼저, 파생본 새 폴더·명목 표기), L3-47 회신(14번 A 조건: 수거함은 명목 위치, strict 도달 근거 금지).
범위: 비ROS·CPU·파일 생성만. 장치·ROS·Pi·도메인 23·GPU 실행 0, git 추적 파일 수정 0, 커밋 0. C6 유지.

## 1. 만든 것
- `nav_cfg/real_maps/realmap_world.py`(8afd9c6d), 시험 `test_realmap_world.py`(5096d8b6) **12 통과**. 관련 기존 시험(se2_fixture_v2·planning·prepare·footprint_planning) 재통과.
- 출력 `artifacts/realmap_world_v1/{A,B,C}/`: world.pgm, world.yaml(Nav2 trinary, .02 m, 원본 지도 origin 그대로), collision_grid.npy, manifest.json(status `nominal`, operational_verified false). `summary.json`(6cfec87d), `overview.png`, `tests.txt`.
- 입력은 SHA를 대조한다: artifacts/p3_maps_v1 manifest의 image·derived_yaml SHA, layout JSON SHA, 스크립트 SHA를 manifest에 기록. 하나라도 다르면 거부한다(시험 있음).

## 2. 규칙(전부 보수적)
- .02 칸은 겹치는 5 cm 원본 칸 중 하나라도 점유 또는 **미지**면 막힘이다. 원본 래스터 밖에 일부라도 걸치면 막힘이다.
- 수거함 3개는 used_xy .196×.246를 **명목 layout fit 역변환**으로 놓는다. 사각형에 닿는(경계 접촉 포함) .02 칸은 모두 막힘이다. 높이 .195 > 라이다 평면 .132라 라이다에 보이는 물체로 둔다.
  used_xy에는 라이다 평면 아래 턱 25 mm가 들어 있다. 그래서 라이다 관점에서 이 격자는 보수적이다.
- 테이프 구역은 바닥 표시라 격자에 넣지 않고(라이다 안 보임) manifest에만 적는다.
- 수거함 위치 표기는 `position: nominal_layout_fit_inverse`다. bin_note에 "bin 명목 위치, strict 도달 근거 아님"을 적었다(L3-47 조건).

## 3. 검사(지도마다 8개, A·B·C 모두 통과)
| 검사 | 뜻 |
|---|---|
| source_blocked_covered | 막힌 원본 칸과 겹치는 .02 칸은 전부 막힘 |
| fine_blocked_within_1_cell | 수거함 전 막힌 .02 칸은 원본 막힌 칸에서 ±1칸 안 |
| fine_free_is_source_free | 빈 .02 칸 중심은 원본에서도 빈 칸 |
| grid_superset_of_map | 세계 = 지도 + 수거함만 더함(빼는 칸 0) |
| bins_inside_and_blocked | 수거함이 격자 안·중심 칸 막힘·layout 왕복 오차 ≤1e-5 |
| zones_round_trip | 테이프 구역 좌표 layout 왕복 |
| start_clearance_positive | 출발 자세 차체(compare_map FOOTPRINT) 여유 > 0 |
| pgm_round_trip | 쓴 pgm을 Nav2 공식으로 다시 읽으면 npy와 같음 |

음성 시험으로 원본 막힌 칸 빠뜨림, 엉뚱한 막힘 추가, 출발 칸 막힘, SHA 변조, 같은 폴더에 다시 쓰기를 넣었고 모두 잡힌다.

## 4. 결과(명목)
| 지도 | 격자 | 원본 빈/미지/점유 | .02 막힘(지도→세계) | 출발 차체 여유 | 출발(지도 좌표) |
|---|---|---|---|---|---|
| A | 136×153 | 1530/1472/292 | 11494→11867 | .190 m | (.126, .222, −4.0°) |
| B | 133×151 | 1539/1367/274 | 10720→11110 | .240 m | (.149, .171, +.5°) |
| C | 133×151 | 1509/1414/257 | 10906→11223 | .215 m | (.172, .189, −.5°) |

- 테이프 구역 T1~T3 아래 원본 칸은 세 지도 모두 **전부 빈 칸**이다(미지·점유 0).
- 수거함 아래 원본 칸(빈/미지/점유):
  - A: can 24/0/6, pet 26/0/4, pack 27/0/3
  - B: can 24/0/6, pet 24/0/3, pack 29/0/0
  - C: can 24/0/6, pet 24/2/4, pack 21/1/2
- 점유 칸은 동쪽 벽(5 cm 래스터)과 겹친 부분이다. 명목 간격(수거함 뒤 ↔ 동벽 중심선) .027 m가 5 cm 칸보다 작기 때문이다.
- C의 pet·pack 근처 동쪽에는 래스터의 짧은 점유 돌기가 있다(overview.png). 12-02 C SLAM 때 있던 실제 수거함 1개일 수 있다. 하지만 위치·크기를 확인할 근거가 없어 수거함으로 쓰지 않았다. 원본대로 막힘으로만 남겼다.
- 수거함이 새로 막은 .02 칸: A 119/133/121, B 130/130/130, C 104/104/109.

## 5. 한계
- 지도·fit·수거함·테이프 모두 명목이다(fit 잔차 중앙 .9~2.0 cm, 90% 4.5~5.4 cm, layout JSON 출처). 실측 등록(AprilTag 30/31/32)이 없다.
- 이 세계로 낸 D5·도킹 결과에는 "bin 명목 위치"를 붙이고 strict 도달 근거로 쓰지 않는다.
- 출발 여유는 한 자세 표본이다. 연속 경로 검사가 아니다. 미지 칸을 막힘으로 둬서 지도 가장자리가 실제보다 좁을 수 있다.

## 6. 다음
- 14번 B(Nav2 격리 실행)는 이 결과를 받은 뒤 따로 요청한다(도메인 격리 검증, PC /cmd_vel 0 확인, 정리 방식, 횟수). 지금 요청하지 않는다.
- L3-47 K2(base_motion_gate, P1~P5 조건)를 다음으로 구현한다.

**판단 요청:** 14번 A 결과(세계·검사·명목 표기)를 승인하는지, 그리고 C 래스터 돌기를 수거함으로 쓰지 않은 처리가 맞는지. 다음 번호 L3-49.
