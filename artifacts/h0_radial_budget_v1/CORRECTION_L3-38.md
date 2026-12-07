# budget.json(a5e82f3c) 정정 — Lv3 L3-38 (원본 파일은 수정하지 않음)
- `perception_certified_m` .010은 "인증된 실물 오차"가 아니라 **합성 시험 상한**이다(L3-22 C1 합성 depth σ .003/.004 seed 160회, seedcheck eaf83f3b). 실물 D435는 미실측이다.
- 판정 이름 `certified`는 `synthetic_bound`로 읽는다.
- coke 판정: 실행 근거 없음(실물 u ≥ .005면 불가). pokeball 판정: 실행 판정 보류(실측 필요).
- 실물 값이 나오면 max(실측, .010)을 쓴다. 실측 방법은 별도 Lv3 승인을 받는다.
