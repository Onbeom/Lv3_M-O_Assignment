# L3-52 보고 초안 — L3-51 R1·R2 처리 · K2-c 실측 그리퍼 모형 (K3 뒤에 함께 보냄, 2026-12-08, 세션 「VLA 261207 4」)

## R1 (prereg 뒤 어댑터 변경)
- prereg v2 시점 어댑터를 현재 파일에서 진단 시드 1줄만 되돌려 복원 → SHA **16267e68**(prereg JSON 값과 일치). 차이 = **1줄**(`_diag_start_seed` 안, `diag_start_operator_observed`가 꺼지면 바로 return하는 줄 뒤): 안 줄인 차체 칸 → 줄인 차체 칸. diff `artifacts/k2a_body_v1/adapter_prereg_to_post.diff`.
- post SHA(5f5eeeaa) 회귀에서 `test_n2_f1_v2_observed`(N2_F1_v2_obs)와 prereg v2 실행(N2_F1_v2) 모두 run1과 같음: 결과 [not_ready, not_ready], latched [mission_no_verified_return_before_pick, base_gate_rotation_disk_not_seen_clear], F3 look(rear_unseen), 금지 사건 0. 운영 경로(start_zone_rule 기본 FIX) 영향 없음 → prereg v3 불필요.

## R2 (틈 한계 줄)
- `base_motion_gate.py` 설명 문구에 추가(코드 변경 0, 5c407bca → 6ed9f6a5): 지나간 칸 = 비어 있음은 처음부터 물품이 없었다는 전제(seen_clear·충돌 0)에 기대며, 차체가 민 물품은 감지 못함 / 실측 차체 밑 높이는 MEASUREMENT_PROCEDURES A3(전원 없음, 쇠자)로 요청, .010보다 크면 실측값 사용.
- `MEASUREMENT_PROCEDURES_20261207.md`에 **A3 차체 밑 높이**(g1 앞·g2 뒤·g3 튀어나온 부품) 추가.

## K2-c 실측 그리퍼 모형(새 파일)
- `gripper_model_v2.py` + `test_gripper_model_v2.py`(10): 끝 72.5/뿌리 56 테이퍼(한쪽 8.25 mm/36.5 mm = 12.7°), 닫힘 17(패드 끝), 패드 36.5×14·1.3 돌출, c ∈ [0, 2] mm(C_Z2 = 2 mm 판정 기본), 접촉 = 닫으면 물품 폭에서 정지(G4), 손가락 끝 최저점(G5).
- 가정(측정 아님, 파일 머리에 명시): A1 손가락 끝 x = URDF .1467 m, A2 패드 z 가운데, A3 닫는 동안 테이퍼 유지(모형상 닫힘 뿌리 간격 .5 mm — 실제 빈 닫힘 첫 접촉점 미측정), A4 손가락 몸체 z 반높이 .0122(URDF).
- A1 표 재현(시험): 콜라 52.5 끝 10.0/뿌리 1.75/여유 뒤 7.0·−1.25, 포켓볼 유효 58.4 끝 7.05/뿌리 −1.2/여유 뒤 4.05, 초코에몽 50 끝 11.25/뿌리 3.0/여유 뒤 8.25·0.0, 포켓볼 쓸 수 있는 패드 끝에서 17.9 mm.
- **c 민감도**(`artifacts/gripper_model_v2/c_sensitivity.json`): c는 손가락 끝이 바닥에 닿을 때 패드 끝을 c·sin(기울기)만큼만 올린다 → 최대 2.0 mm(수직), 1.0 mm(30°). 옆 여유·쓸 수 있는 패드 길이는 c와 무관. **run8의 손가락–바닥 막힘(창 반폭 ≤ 7.5 mm)을 c로 풀 수 없다.**
- 기존 run은 재계산 0, 표기만: `artifacts/gripper_model_v2/OLD_RUNS_LABEL.json`("구 그리퍼 모형", d5 run1~8·run7b·q5_push_v1·standing_h0_v1). 다음 집기 계산부터 적용.

## 남은 것
- K3(둘러보기 지점 계획: 상한 3, look_around_rules_v1 29bcda3e 불변, 지점 이동도 게이트, 원래/바뀐 장면 분리, S3 포함, (ii) 뒤-옆 그림자 칸은 새 파일·prereg 먼저일 때만).
- R3 세운 초코에몽 실물 시험 명령서(코드 0, K3 뒤 가능).
