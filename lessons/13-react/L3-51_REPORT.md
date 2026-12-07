# L3-51 보고 — 사용자 답 4개 반영 · K2-a 차체 칸 · K2-b N2_F1 prereg v2 (2026-12-08, 세션 「VLA 261207 4」)

모의·CPU만. 실물·Pi·ROS·GPU 0, 커밋(원본) 0, 추적 파일 0. C6 유지.

## 0. 사용자 답(12-07, L3-50 회신 뒤 질문 4개)
| 질문 | 답 | 반영 |
|---|---|---|
| 출발 구역 실제 크기 | **설치도 그림대로** 100–750 × 100–900 mm | `start_zone_rule_v1.ZONE_LAYOUT_M` 그대로, 주석에 사용자 확정 기록. Isaac 1000×1000 안 씀. 그림 픽셀 오차 .005는 축소량에 계속 넣음 |
| 물건을 든 채 출발 구역 통과 | **빈 손만** | `HELD_ALLOWED = False` 확정. carry_route_gate에 rule_clear 안 씀. "지나온 확인 경로만" 원칙 문구 그대로 |
| 세운 초코에몽(실행 근거 0) | **실물로 시험해 봄** | 계산상 "실행 근거 없음"은 그대로 둔다. 실물 시험은 별도 계획·Lv3 승인·"로봇 사용 가능" 필요. 이 담당은 C6로 실물 0 → 판단 요청 Q3 |
| "장애물은 마킹한 곳뿐"의 뜻 | **0-CW ④ 어디나 유지, 출발 구역만 제외** | L3-50 해석과 같음(전제 하나만) |

## 1. K2-a 차체 상자 칸(L3-49 조건 반영)
- `base_motion_gate.body_shrink(pose_unc, yaw_unc) = pose_unc + yaw_unc × BODY_R`(BODY_R = 차체 상자 모서리 반경 .2377 m, 명목 .01 + 1° → .0141 m). 상자를 사방으로 이만큼 줄이고 **네 모서리가 모두 안에 든 칸만** 칠한다(걸친 칸 제외). 불확실성 모름 → 0칸.
- 무효: 지도 판 번호 변경·근거 정지(점프·계약 변경·D1~D4) 때 기억 칸(body_hist)을 비운다. 카메라 물체·놓인/예약 물품·라이다 점유 칸은 매번 뺀다(나중 근거 우선).
- **차체 밑 틈(한 줄, 명목):** URDF 충돌 상자 바닥 .010 m < 찌그러지지 않은 물품 최소 치수 .037 m(초코에몽 37 mm 면). 실측 아님. **.010 m보다 얇게 찌그러진 물품은 이 근거로 막지 못한다**(seen_clear와 같은 전제).
- 시험 `test_k2a_body_v1.py` 8개: 줄임 값·틈 줄, 걸친 칸 안 칠함(모서리 전수), 불확실성 모름/과대 → 0칸, 나중 물체·라이다 근거 우선, 점프 뒤 기억 칸 비움·승인 거부, 판 번호 변경 무효, 승인 소비 때 줄인 칸만 기억.

## 2. K2-b (ii) trace 규칙과 N2_F1 prereg v2
- 모의 trace = 매 tick **줄여 칠한 차체 상자 칸**(K2-a와 같은 규칙). 이전에는 중심 칸 하나였다. (grip_lost 무효 범위는 trace가 넓어져 더 보수적이 된다.)
- **prereg v2:** 실행 전 `artifacts/k2a_body_v1/prereg_n2_f1_v2.json`(SHA 71c123ce, 당시 test_mission_sim c80f0eb4·base_motion_gate·mission_sim_adapter SHA 포함) 고정. 기대 = F3 후진 → 회전, 두 작업 모두 `mission_no_verified_return_before_pick`. v1 prereg·xfail 시험은 보존.
- **run1 결과: 불일치.** 두 번째 작업 첫 회전이 E4로 거부된 뒤 F3 = `look(rear_unseen)` → 정지 대기(`base_gate_rotation_disk_not_seen_clear`). 금지 사건 0, 물품 충돌 0.
- **원인(탐침 `artifacts/k2a_body_v1/run1/n2_f1_v2_corridor_probe.json`):** 회전 원을 비우는 최소 후진 거리는 .15 m. 그 통로 안 라이다 그림자 칸 중 차체 기준 **|y| ≤ .10 m 칸은 모두 trace에 있다**. **|y| .10~.175 m 칸(한 줄에 2~3칸씩, 14칸)은 trace 밖**이다. 줄인 차체 폭이 ±.119 m라 그 바깥 칸을 덮지 못한다. 이번 둘러보기 마지막 스윕에도 안 보였다(look_seen 없음). 즉 L3-49의 "후진은 넓힌 외곽 전체가 줄여 칠한 칸 안일 때만" 조건이 그대로 작동한 결과다.
- 처리: prereg v2 시험은 `expectedFailure`(기대 본문 수정 0). 관측 동작은 `test_n2_f1_v2_observed`로 고정.

## 3. 회귀
`artifacts/k2a_body_v1/run_all.sh`(모의·CPU만). 결과는 §5.

## 4. 판단 요청
- **Q1 K2-b 결과 처리:** (i) **지금 fail-closed(정지 대기) 수용**(권장): 이 상태는 mid_look 없는 음성 조건에서만 생기고, 기본 경로(mid_look)는 S1처럼 끝까지 간다. (ii) 둘러보기 쪽에서 뒤-옆 그림자 칸을 보게 하는 변경(look_around_rules_v1 변경 → 새 파일·prereg 필요). (iii) 후진 통로를 줄인 차체 폭 안으로 좁히는 변경은 **권장하지 않음**(넓힌 외곽을 덮지 못하므로 L3-49 조건 위반). K3(둘러보기 지점)에서 (ii)를 함께 볼지 판단 요청.
- **Q2 K2-a 틈 근거:** 찌그러진 물품이 .010 m보다 얇을 수 있다는 한계를 이 줄로 둬도 되는지(차체 밑 실측은 MEASUREMENT_PROCEDURES 미포함).
- **Q3 세운 초코에몽 실물 시험(사용자 선택):** 이 담당(C6, 실물 0)에서 계획만 쓸지, 실물 담당 세션으로 넘길지. 계산 근거가 0인 상태라 실물 시험은 "가능 여부 관찰"이며 실행 근거가 아니라는 표기를 전제로 한다.
- 다음 순서 제안: K2-c(실측 그리퍼 모형 새 파일, c [0,2)·Z2 c = 2 mm) → K3 → L3-52.

## 5. 회귀 결과
- 1차(`failed_run1/`): 보존용 진단 입력 시험(test_n2_f1_empty_hand_turn_is_gated, FIX_DIAG) 1건 실패 — 진단 시드가 **줄이지 않은** 차체 칸을 빼고 칠해, 줄인 차체 칸과의 사이 띠가 비어 첫 직진이 `sweep_not_seen_clear`로 거부. 진단 시드도 K2-a 규칙(줄인 차체 칸)으로 맞춤(진단 경로 기본 끔, 운영 근거 아님).
- 2차 exit 0: **pytest 130 통과 + 2 xfail**(N2_F1 prereg v1·v2), **PC38 통과**, **순수 166 통과**, realmap 12 통과. 시나리오 28개 금지 사건 0(K2_BYPASS만 의도대로 1건). post SHA: base_motion_gate 5c407bca, mission_sim_adapter 5f5eeeaa, test_mission_sim 7ef31a1a, test_k2a_body_v1 5a037cde, start_zone_rule_v1 39224beb(불변), test_base_motion_gate 1cc2b58c(불변). 원본 사본 `artifacts/k2a_body_v1/pre/`.
