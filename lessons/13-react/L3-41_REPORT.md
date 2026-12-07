# L3-41 보고 — run5: 놓기 전 j1 보기 자세 + 물품 가림 포함 (2026-12-06)

근거: L3-40 M1(W1~W6)·M3. 모형 계산만(장치·ROS·Pi·GPU 0, 추적 파일 0, 커밋 0).

## 1. 파일·순서
| 항목 | 경로 | SHA 앞 8 |
|---|---|---|
| 규칙 파일(새) | `lessons/13-react/d5_drop_look_v1.py` | 13adc2c6 |
| 시험(새, 5 통과) | `lessons/13-react/test_d5_drop_look_v1.py` | e9b5046a |
| prereg | `artifacts/d5_drop_contract_v1_run5/prereg.json` | a1f83ac4 |
| 보기 결과 | `artifacts/d5_drop_contract_v1_run5/look/look.json` | 3bf6d446 |
| 경로 결과 | `artifacts/d5_drop_contract_v1_run5/path/path.json` | 40d5d967 |
| 실행 | `artifacts/run5_pipeline.sh` / `.log` | look 20:23~20:28, path ~20:30 |

- 순서: 규칙 파일·시험 → prereg(규칙 SHA + 입력 12개 SHA: run3 ik·fcl·envelopes·prereg, run4 prereg·path, v1~v3·drive 모듈) → look → path. prereg 뒤 수정 0. run3·run4·기존 모듈 불변.
- 개발 중 prereg 전에 pack 50y g1.0 d.02 한 행을 시범 계산함(함수 확인용, 근거 아님). run5 결과에서 같은 행이 같은 값(dj1 −.4, 최소 lidar75 .0167)으로 나옴.

## 2. 규칙(prereg 고정)
- 보기 격자: 가운데 + dj1 [−1.0,1.0] .05, dj4 {0,+.05}; dj4 0 먼저 → |dj1| 작은 순 → 음수 먼저. 바닥 4모서리 가시(물품 가림 포함)를 통과한 후보만, 행마다 최대 8개를 FCL.
- FCL(W1·W4): 보기 자세, 가운데→보기 스윙, 보기→q_in 스윙(≤ .05 rad; T/TL은 도구각 경로)에서 차체+팔+든 물품+튜터 수거함+라이다 75/83/91. 판정 항목 arm·arm_bin·item_bin·item_robot(K2′)·lidar ≥ .01. item_fingers(쥔 물품)는 판정 안 함, body_bin은 보고만(차체 고정, 도킹 경로가 따로 검사). q_in 이후는 run3 통과분.
- W2: j1은 ±1.0 안(격자 자체). dj4 +.05는 drive 계약 한계 LIM_OMX 안 확인 — **LIM_R6는 주행 자세에 적용되지 않음**(drive_v2 j4 1.93 자체가 LIM_R6 밖, validate_arm_for_drive, L3-25 R1). 정적 전류 ×1.5 ≤ 900 mA.
- M3: tag·2단계 바닥·1단계 바닥 모두 로봇+든 물품 가림.
- strict = tag(물품 가림) ∧ (가운데 바닥 ∨ 보기 통과) ∧ J3 ∧ IK/FCL 이웃 ∧ 1단계 바닥(물품 가림). strict_centre = 같은 규칙에서 보기 없이(물품 가림 효과와 보기 효과 분리). 경로 = run4 bin_aligned.
- W3(같은 정지 프레임·차체 0·R2/D1~D4·라이다 새 장애물 정지)은 설계 조건, 계산 아님.

## 3. 보기 자세 결과(70행: F·T·TL fcl 통과 명목)
- 보기 자세 통과 66/70. 못 찾은 4행은 바닥 보이는 후보 자체가 0(pokeball 세움 d.16, pokeball TL 3행). FCL로 떨어진 후보는 없음(모두 첫 후보 통과).
- pack 9행 전부 통과: 50y g0.8 dj1 −.10/−.20/−.25, 50y g1.0 −.20(+dj4 .05)/−.40/−.40, 37y g1.0 +.10. 전류 ×1.5 393~395 mA(가운데와 같음).
- 통과 자세들 최소 간격: arm .0166, arm_bin .0227, **item_bin .0101(겨우 통과)**, item_robot .0110, lidar75 .0167 / 83 .0239 / 91 .0313.
- body_bin: d .00 행에서 −1(차체 앞이 수거함 앞에 닿음) — 판정 밖이며 도킹 외곽(앞 .089+pad)이 경로에서 이 d를 막음.
- 1단계 바닥: 물품 가림 넣어도 run3와 전 행 동일.

## 4. 경로 결과(bin_aligned, 명목 상태 수 · 섭동 n/26)
| 변형 | 지도 | pet F | pet TL(참고) | pack F | can |
|---|---|---|---|---|---|
| run4 strict | A/B/C | 14·26 | 8·26 | 0 | 0 |
| **run5 strict** | A / B | 14·26 | **0** | **12·26 (50y g0.8)** | 0(섭동만 10/9) |
| **run5 strict** | C | 14·26 | 0 | **0**(섭동 13/26) | 0(섭동 1) |
| run5 strict_centre | A/B/C | 14·26 | 0 | 0 | 0 |
| no_tag | A/B · C | 16 · 16 | 112 | 48 · 0 | 0 |

## 5. 해석
- **pack 사슬의 넣기 고리가 열림(명목, 지도 A·B)**: 보기 자세로 strict pack 12(50y g0.8). 지도 C는 no_tag부터 0이라 경로 문제(보기 규칙과 무관, run3·4와 같음).
- 50y g1.0·37y g1.0이 경로에 안 나오는 이유: 쓸 수 있는 놓기 d가 .00~.04인데, 도킹 외곽 때문에 작은 d는 못 가고 d .03~.04는 이웃 d .04의 1단계 바닥이 안 보임. → 밀어 눕힌 뒤 잡기 조합은 **g0.8(50 mm가 손가락 사이)** 이 유일한 strict 통로. Q5 X4 재판정 때 이 조합이 넘어진 자세에서 나오는지가 핵심.
- **W6 pet·coke**: pet F는 변화 없음(14, 가운데로 이미 통과). **pet TL strict 8→0**은 보기 규칙이 아니라 M3(물품 가림) 효과 — 눕혀 든 pokeball이 tag를 가림(pokeball TL 전 행 tag 0). TL은 참고 후보라 계약 영향 없음, 기록. coke는 can 경로 0이 그대로라 변화 없음.
- item_bin .0101은 기준 .01 경계 — 실물 위치 오차가 이를 바로 깎으므로, 운영 전 수거함 위치 오차(K2 조건 ±.03 m·±1°)와 함께 다시 봐야 함.

## 6. 판단 요청
N1. run5 결과 수용: strict 2단계 바닥 = "가운데 또는 prereg 보기 자세" 규칙으로 pack F strict(지도 A·B, 50y g0.8) 인정 여부. 지도 C pack은 경로 문제로 기록.
N2. pet TL strict 0(M3 효과) 기록 처리 — TL은 원래 불채택이라 추가 조치 없음으로 제안.
N3. item_bin .0101 경계: 지금은 기준대로 통과로 두고, 운영 연결 요청(C6) 때 수거함 추정 오차로 다시 판정하는 항목에 넣을지.
N4. 다음 q5_push_v1 prereg(X1~X5, 넘어진 자세에서 눕힘 잡기는 g0.8/50y가 strict 통로임을 사전 명시) 진행 여부.

한계: 전부 명목(URDF·튜터 수거함·명목 fit·물품 볼록 껍질 가림·정적 FCL 표본). B4·B5·D4·AprilTag 미실측. 다음 번호 L3-42.

## 7. L3-41 회신 반영(덧붙임, 원문 보존)
- Y1: dj4 ≠ 0 보기 자세(이번엔 pack 50y g1.0 d.00 한 행, dj4 +.05)는 drive 계약 유지 허용 ±.03 밖의 새 자세 → drive_pose_contract v3(C6 아래 별도 요청)에 보기 자세로 등록되기 전 운영 사용 금지. dj1 보기(j4 그대로)도 v3 보기 자세 목록에 등록 대상. **현재 strict 경로 pack 50y g0.8의 보기 자세는 모두 dj4 = 0(dj1 −.10/−.20/−.25)이라 Y1 영향 없음.**
- N1 표기: "명목 strict, 수거함 오차 강건성 미검사"(Y2 결과 전).

---
## 정정 (2026-12-07, Lv3 L3-44 R2 승인 — 원문은 위에 보존)
- 지금까지 눕힘 잡기 판정(`d5_drop_contract_v1.grasp_feasible`, m3 grasp_feasibility의 눕힘 행)은 **IK만 보고 손가락–바닥 간격을 검사하지 않았음**. run7b(L3-44)에서 위에서 잡는 눕힘 잡기는 가운데 높이에서 **손가락 끝이 바닥을 관통**함(URDF 명목, g .80~1.20).
- 따라서 다음은 모두 **"손가락–바닥 미검사 → 잡기 근거 없음"**: 초코에몽 50y g .80 통로, run5/run6 pack strict의 잡기 쪽, coke·pokeball T(눕힘 g 1.0/1.2)의 잡기, m3 grasp_feasibility 눕힘 행.
- run5/run6 "pack 50y g0.8 명목 strict"는 **"놓기 사슬만의 근거"**로 읽음.
- 앞으로 모든 잡기 판정에 Z2(접근 구간을 포함한 손가락–바닥 간격, 하강 IK, 옆 간격)를 필수로 넣음. 세움 h0는 prereg Q1에서 손가락·팔–바닥 ≥ .010을 이미 검사했으므로 해당 없음.
