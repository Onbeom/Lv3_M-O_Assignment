# L3-39 보고 — J2(a) run4: 방향 격자를 수거함 정면에 정렬한 D5 경로 재계산 (2026-12-06)

근거 승인: L3-37 J2(a), L3-38 K3(허용치 완화 금지·A 원/정렬 병기·B·C 재실행·prereg 선기록). 모형 계산만(장치·ROS·Pi 0, 추적 파일 0, 커밋 0).

## 1. 파일·순서
| 항목 | 경로 | SHA 앞 8 |
|---|---|---|
| 규칙 파일(새) | `lessons/13-react/nav_cfg/real_maps/d5_drop_path_v3.py` | prereg에 기록 |
| 시험(새, 8개 통과) | `lessons/13-react/test_d5_drop_path_v3.py` | — |
| prereg | `artifacts/d5_drop_contract_v1_run4/prereg.json` | b3632f19 |
| 결과 | `artifacts/d5_drop_contract_v1_run4/path/path.json` | c73729fb |
| 로그 | `artifacts/d5_drop_contract_v1_run4/path_stdout.txt` | 2분 31초 |

- 순서: 규칙 파일·시험 → `prereg`(규칙 SHA + 입력 17개 SHA: run3 prereg·ik·fcl·tag·stage1·envelopes·path, layout, v2 규칙, se2 모듈, 지도 yaml/pgm) → `path`(시작 시 SHA 전부 대조). prereg 뒤 수정 0.
- run3 기록·v2 규칙 파일(64072cd7) 불변. run3 d5 입력은 재계산하지 않고 SHA로 그대로 사용.

## 2. 바꾼 것(하나만)
- 격자 `bin_aligned`: 상태 격자(2.5 cm)와 16 격자 방향을 지도의 **명목 fit layout 축**에 놓음(방향 0 = 세 수거함 정면, 입구 −x). 충돌 검사는 지도 좌표로 바꿔 기존 그대로.
- 섭동 fit(robust_03 ±.03 m·±1°)도 **명목 정렬 격자 유지**(로봇은 추정 fit으로 계획, 세계만 섭동). → 섭동 ψ 오차 ≤ .0175 rad.
- 허용치 그대로: ψ 격자 .10(ψ=0은 |ψ|<.05), e .03, d .01, 1단계 d1 [.10,.30], 도킹 직진·E1v2′ x≤.089, strict/no_tag/direct_ref, 명목/섭동 26 분리.
- 같은 run에서 `map` 격자(run3와 같은 계획기)도 다시 계산 → **run3 path 요약과 완전 일치(reproduction true)**.

## 3. 결과(명목 상태 수, 섭동 통과 n/26)
| 변형 | 지도 | 수거함·후보 | map 격자(=run3) | bin_aligned |
|---|---|---|---|---|
| strict | A | pet F(pokeball 세움 h0) | 0 · 0/26 | **14 · 26/26** |
| strict | A | pet TL(참고) | 0 · 0/26 | 8 · 26/26 |
| strict | B, C | pet F | 7 · 26/26 | 14 · 26/26 |
| strict | B, C | pet TL(참고) | 4 · 26/26 | 8 · 26/26 |
| strict | A / B / C | can F·T·TL | 0·0 / 0·3 / 0·0 | **0** · 10 / 9 / 1 (섭동만) |
| strict | 전부 | pack | 0 | 0 |
| no_tag | A | pack F(초코에몽 눕힘) | 0 | 48 · 26/26 |
| no_tag | B | pack F | 24 · 26/26 | 48 · 26/26 |
| no_tag | C | pack F | 0 · 12/26 | 0 · 13/26 |
| no_tag | A/B/C | pet TL | 0/56/56 | 112 각 |
| direct_ref | 전부 | 전부 | 0 | 0 (예상대로) |

- ψ 최소(수거함 .80 m 안, 명목): map A .0698·B/C .0087 → bin_aligned 전부 0.
- 계획기 상태 수 비슷(map 41.7k~42.4k, aligned 41.5k~42.2k), 전부 dijkstra ok.

## 4. 해석
- **지도 A 0은 격자 인공물로 확정**: 정렬하면 A가 B·C와 같은 결과(strict pet F 14). 기하 근거상 A만 특별히 막힌 곳은 없음.
- 상태 수가 2배(7→14)인 것은 정렬로 ψ=0 방향에 e≈0 칸이 더 생긴 격자 효과. 도달 "종류"(pokeball 세움 F, TL 참고)는 run3와 같음 — 새 후보가 생긴 것이 아님.
- **can은 명목 0 유지**(I1 구석, J4 ①대로 D5와 분리·D4/AprilTag 실측 뒤 판정). 섭동만 통과(최대 10/26)는 L3-35 P4대로 근거 아님.
- 초코에몽 눕힘 pack은 strict 0 유지(J3 (a): 2단계 바닥 가시 요구), no_tag만 참고. C pack no_tag 0(섭동 13/26)은 run3와 같은 경향.
- 이 결과는 D5 "경로 조건"만의 근거. 잡기(h0)는 L3-38대로 coke 세움 실행 근거 없음·pokeball 보류(B4 실측 대기)이므로 pokeball 세움 F strict 도달도 **잡기 판정 보류 상태의 명목 경로**임.

## 5. 판단 요청
K1. run4 결과 수용 여부 — 제안: D5 경로 조건은 앞으로 `bin_aligned` 격자를 기준으로 하고(지도 A 포함), run3 `map` 격자 결과는 기록으로 유지.
K2. 운영 의미: 실제 계획기도 수거함 추정 방향(AprilTag/fit)에 격자를 맞춰야 이 결과와 같아짐. 지금은 계산 규칙일 뿐, 운영 계획기(Nav2·pc_all) 변경은 C6 아래 별도 요청 — 이 이해가 맞는지.
K3. 다음 순서(J5): Q5 초코에몽 세움 밀어 눕히기 설계(넘어질 영역 seen_clear·차체 쪽 금지·재관측 전 잡기 금지) → 목 관측 게이트(B4 미실측 표기). U scope(눕힌 pokeball 세운 뒤 당기기, 기하 범위만)는 아무 때나. 제안: Q5 설계 요청을 L3-40으로.

한계: 전부 명목(URDF·튜터 수거함·차체 앞 .069·명목 fit). B4·B5·D4·AprilTag 미실측. 다음 번호 L3-40.
