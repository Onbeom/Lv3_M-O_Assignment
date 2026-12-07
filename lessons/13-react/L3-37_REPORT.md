# L3-37 보고 — run3(D5 놓기 계약 v2)·standing_h0_v1 결과 (2026-12-06, 세션 「VLA 261206 1」)

근거 요청: L3-36 조건부 승인(V1~V6, Q1·Q2·Q5 사용자 수용). 모형 계산만, 실물·Pi·GPU 0.
사용자 수용(12-06): Q1 세운 coke 수평 잡기(h0) · Q2 눕힌 coke/pokeball은 T(기울여 넣기), U(세운 뒤 당기기)는 예비 · Q5 세운 초코에몽은 밀어 눕히기 후보.

## 0. 고정 파일 (prereg 뒤 수정 0)
| 파일 | SHA256 앞 | 비고 |
|---|---|---|
| lessons/13-react/d5_drop_contract_v2.py | 0a70d99290dd | v1(fbfda0e2) import, v1 byte 불변 |
| lessons/13-react/nav_cfg/real_maps/d5_drop_path_v2.py | 64072cd7be71 | 경로 규칙 |
| run3 prereg | 7a4d144d (기록값) | artifacts/d5_drop_contract_v1_run3/prereg.json |
| lessons/13-react/standing_h0_v1.py | d32c4ed75ae0 | prereg 0ed4fc32, SELECT 규칙 prereg 고정 |
| test_d5_drop_contract_v2.py / test_standing_h0_v1.py | ecbc7257 / e9de158f | 11 / 5 시험 통과 |

수거함 = 튜터 값(깊이 .196·벽 .160·립 .025·두께 .003, `user_adopted_tutor_model`). 차체 앞 끝 .069(D4 미실측). B4(그리퍼 최대)·B5 미실측.

## 1. run3 결과 (artifacts/d5_drop_contract_v1_run3)
### 1.1 FCL (명목 .02 간격 + 모서리 ±.2/±.06, 라이다 75/83/91)
| 후보 | 물품/자세 | 통과 d | 모서리 | J3 허용 |
|---|---|---|---|---|
| F | coke 세움(phi_g 0) | .02~.14 | 2/4 | (.02, 3°) |
| F | pokeball 세움 | .02~.16 | 4/4 | (.02, 3°) |
| F | choco 눕힘 | .00~.06 | — | — |
| T | coke 눕힘 | g1.0 pd .3~.5, g1.2 pd .5 / d .06~.10 | — | 일부 |
| T | pokeball 눕힘 | **0** (뒤 벽 fall_final_outside) | — | — |
| TL(참고) | pokeball 눕힘 | g1.0·1.2 여러 pd / d .04~.10 | — | — |
| W(참고) | coke·pokeball 세움 | 통과 | — | — |
fall 단계는 벽만 검사(fall_item_walls ≥ .003). T 놓은 뒤 거동(구름·튀김)은 모형 밖.

### 1.2 2단계 tag+바닥(놓기 자세)
F coke d .02~.04, F pokeball d .02~.06, T coke g1.0 pd .5 d .06, TL coke g1.0 pd .5 d .06, TL pokeball g1.2 pd .0·.2 d .06 → ok.
**choco 눕힘 F: 놓기 자세에서 바닥 안 보임 → strict 0.**

### 1.3 1단계(d1 .10~.30 정지) 바닥 가시
세운 coke·pokeball d1 .10~.30 전부, choco .14~.26, T g1.0 pd .5 가시.

### 1.4 경로(E1v2′ Dijkstra + 직진 도킹, 명목 + 섭동 26)
| 변형 | 지도 | 수거함 | 명목 상태 | 섭동 |
|---|---|---|---|---|
| strict | B, C | pet F(pokeball 세움) | 7 | 26/26 |
| strict | B, C | pet TL(pokeball g1.2 pd .2) | 4 | 26/26 |
| strict | B | can (F/T/TL) | 0 | 3/26 |
| no_tag | B | pack F(choco 눕힘) | 24 | 26/26 |
| no_tag | C | pack F | 0 | 12/26 |
| no_tag | B, C | pet TL | 56 (7 모드) | 26/26 |
| strict/no_tag | A | 전부 | **0** | 0 |
| direct_ref | 전부 | 전부 | 0 | — (예상대로, E1v2′ 앞 .135) |

**지도 A 0 = 격자 인공물(진단, 규칙 파일 미수정)**: A 맞춤 회전 4.0° → 16방향 격자 최소 ψ .0698 > .05 → 놓기 자세 ψ 격자가 .10으로 반올림돼 명목(ψ=0) 집합에 못 들어감. A에도 1단계 상태(can 192·pet 349·pack 294)와 도킹 직진 충돌 없는 상태(72·144·138)가 있음. B·C는 최소 ψ .0087.
**can 0 = 기존 J2(i) I1 구석 기하와 같은 결론**(B 섭동 3/26만).

### 1.5 설계와 다른 점(보고)
- strict는 2단계에서도 바닥 가시를 요구 → 원 설계(1단계 바닥 + 2단계 tag)보다 엄격. 그래서 choco 눕힘 pack은 strict 0, no_tag만 도달.
- TL(뒤 벽 기대기)은 참고만(V2: 뒤 벽 접촉 = 실패). 채택 요청 아님.

## 2. standing_h0_v1 결과 (artifacts/standing_h0_v1)
SHA: grasp.json 21639bc7 · carry.json 029e1365 · d5.json 96745c65 · select.json e9cd396b (규칙은 prereg 고정, 결과로 안 바꿈).
22050 잡기 표본(물품 4 × frac 4 × phi 7 × bearing 3 × r .18~.42 × 접근 3).

| 물품 | 선택 | frac | r 구간(bearing 0) | phi 허용 | Q2 | 운반 K2′ | 넣기 F d |
|---|---|---|---|---|---|---|---|
| coke 세움 | vertical(=base 같은 결과) | .90 | **.31~.32 (폭 .01)** | ±.05 | 명목 가능·실행 불확실 | 전부 통과 | .04~.16 |
| pokeball 세움 | vertical(=base) | .80(상한) | **.31~.34 (폭 .03)** | ±.10 | 명목 가능·실행 불확실 | 전부 통과 | .04~.16 |
| 초코에몽 세움 50y/37y | **없음** | — | phi ≥ +.03에서 r .31~.32뿐 | 음수 phi 0 | — | 통과 | .04~.16 |

- 실패 대부분은 ik_grasp: 수평 도구각으로 잡는 높이(frac·h)에 닿는 r이 .31 아래로는 없음(R6 j2·j3). radial 접근은 전부 ik_approach(수평 .06 뒤로 빼는 자세 없음) → 0. vertical·base는 같은 표본에서 같은 통과.
- bearing ±.10은 모두 통과(j1이 흡수). 문제는 반경 방향 폭: 차체 정지 오차 ±.03을 r 폭 .01/.03이 못 받음.
- 초코에몽 세움 h0 불가 → Q5 밀어 눕히기 후보로 넘어감(설계는 별도 요청).
- Q4 목: pokeball frac .75/.80(.85 h 아래) 통과 → 목 관측 게이트는 이 구간 기준으로 새 파일에서 설계 가능. B4 벌림 미실측(명목 URDF).
- h0 F 넣기 d .04~.16은 h0 잡는 높이 기준 FCL 결과(run3 F 세움 표와 잡는 높이가 달라 범위가 조금 다름).

## 3. 판단 요청
J1. h0 결과 수용 여부: coke·pokeball 세움 = "명목 가능·실행 불확실"(r 폭 .01/.03 < .06). 제안: 계약 채택 보류, 다음 단계로 **도착 뒤 반경 미세조정** 설계 요청(재관측 depth로 대상 r 추정 → 차체 직진 ≤.03 보정(base 모드 이미 통과) → 재관측 → r 구간 안일 때만 잡기, 벗어나면 다시 보정/중단). 이 설계는 approach_r6 R2 신선도 규칙을 새 파일로 따름.
J2. 지도 A 0(격자 인공물) 처리: (a) run4 경로만 다시 — 새 규칙 파일에서 16방향 격자를 수거함 정면 기준으로 정렬(지도별 회전 보정), run3 기록은 그대로 / (b) 지도 A는 지금 "격자 한계로 미판정" 표기로 두고 넘어감. 제안 (a).
J3. strict가 2단계(놓기 자세)에서도 바닥 가시를 요구한 점: (a) 유지(보수적, 누운 초코에몽 pack strict 0) / (b) 원 설계대로 1단계 바닥 + 2단계 tag만(run4 새 규칙). 제안 (a) 유지 — 놓기 직전 바닥 확인이 없으면 수거함 앞 낮은 물체를 못 봄. 대신 누운 초코에몽은 no_tag 도달(B 24)만 참고.
J4. 눕힌 coke·pokeball: T는 pokeball 0, coke는 pd 큰 경우만 놓기 통과지만 can 수거함 자체가 경로 0(I1 구석, 기존 J2(i)). pokeball은 TL(뒷벽 기대기)만 통과 = V2상 실패. 제안: ① can 수거함 접근 문제를 별도 항목으로(D5 놓기 이전 경로 문제) ② 눕힌 pokeball은 U(세운 뒤 당기기) 예비를 범위 확인만 해 볼지 판단 요청 ③ TL 채택 요청 아님.
J5. 다음 순서 제안: J1 미세조정 설계 → J2(a) run4 경로 → Q5 밀어 눕히기 설계 → 목 관측 게이트. Codex S1·S2 재검토는 사용자 실행 대기(ToCodex 같은 ID).

한계: 모두 명목(URDF·튜터 수거함·차체 앞 .069). 실물·ROS·Pi·GPU 0, 추적 파일 0, 커밋 0. T 놓은 뒤 거동·미끄럼·그리퍼 힘 미모형.

---
## 정정 (2026-12-07, Lv3 L3-44 R2 승인 — 원문은 위에 보존)
- 지금까지 눕힘 잡기 판정(`d5_drop_contract_v1.grasp_feasible`, m3 grasp_feasibility의 눕힘 행)은 **IK만 보고 손가락–바닥 간격을 검사하지 않았음**. run7b(L3-44)에서 위에서 잡는 눕힘 잡기는 가운데 높이에서 **손가락 끝이 바닥을 관통**함(URDF 명목, g .80~1.20).
- 따라서 다음은 모두 **"손가락–바닥 미검사 → 잡기 근거 없음"**: 초코에몽 50y g .80 통로, run5/run6 pack strict의 잡기 쪽, coke·pokeball T(눕힘 g 1.0/1.2)의 잡기, m3 grasp_feasibility 눕힘 행.
- run5/run6 "pack 50y g0.8 명목 strict"는 **"놓기 사슬만의 근거"**로 읽음.
- 앞으로 모든 잡기 판정에 Z2(접근 구간을 포함한 손가락–바닥 간격, 하강 IK, 옆 간격)를 필수로 넣음. 세움 h0는 prereg Q1에서 손가락·팔–바닥 ≥ .010을 이미 검사했으므로 해당 없음.
