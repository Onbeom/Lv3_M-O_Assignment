# Codex 재검토 잔여 S1·S2 반영 (2026-12-06, 세션 「VLA 261206 1」)

요청 ID `VLA-SAFETY-CLAUDE-20261205-01`(같은 ID). 근거: ToClaude.md 맨 위(turn 01a2475b-…) S1·S2. 장치·ROS·Pi 실행 0, 운영 연결 C6 보류 유지, 추적 파일 0, 커밋 0.

## S1 정지 증거의 현재 신선도·연속성 (`arm_task_ledger.py` 54b5f9e087df)
- `stop_evidence(samples, stop_id, seq0, sent_t, now)`: **now가 유한하지 않으면 절대 measured_stopped가 아님**(held_output까지만). `observe(snap, now)`는 now를 넘긴다(pc_all·vla_agent 호출부는 이미 now 전달).
- 정착 창은 **가장 새 유효 상태에서 끝나야** 한다: 최신 수신이 now보다 미래(+.02 초과)거나 now−수신 > RECEIPT_MAX_AGE_S(.3)면 불가. 뒤에서부터 연속 표본만 모은다: 수신 간격 ≤ SAMPLE_MAX_GAP_S(.15), 수신 시각 역행 없음, 각 표본 _sample_ok, 관절·그리퍼가 최신 표본과 허용 안, **추정 측정 시각(수신 − joint_age_s/grip_age_s)이 표본마다 ≥ .01 진행**(같은 측정 재발행은 끊음). 창 길이 ≥ .3 초여야 해제. 과거 안정 구간 뒤 busy/fault/움직임/공백이 있으면 최신 창이 끊겨 해제 안 됨.
- 한계(정직): 추정 측정 시각은 수신 시각과 공개된 나이로 만든 대리값이다. Pi status에 측정 stamp/세대 필드가 없어 지연·재발행을 완전히 구분하지 못한다. 정식 해결은 **Pi status 확장(별도 요청)** 이며, 그 전까지 unknown/held_output 차단을 유지한다. .2/.3/.15 초·각도 허용치는 실측 보증 아님.
- 시험 `test_arm_task_ledger.py`(9bda49f99a95): Codex 반례 2개(now=100에 .1/.5, 19초 공백), 오래됨·미래·역행·재발행·안정 후 busy, 대조(정상 새 측정 → 해제). 기존 시험은 now 전달로 갱신.

## S2 G1 라이다 커버리지·마스크 고정 (`carry_rules_v2.py` 31c4485cc3fc, `look_around_rules_v1.py` 3a6993867729)
- 승인 마스크 레지스트리 `APPROVED_LIDAR_MASKS`: id → (id, frame, min_abs_az_deg) 정규 JSON의 SHA256을 **코드에 고정한 값**(f70b1746…). 같은 id 변조·미등록 id·미지원 frame(base_scan 외) → `lidar_mask_unapproved` 정지. beams frame ≠ mask frame → `lidar_frame_mismatch`.
- 공통 검사 `check_beams()`: 그림자 밖 빔이 하나도 없거나(빈 스캔·그림자만), 그림자 밖 구간(−150°~150°)에 각 간격 > MAX_BEAM_GAP_DEG(2°, 명목) → `lidar_scan_incomplete` 정지. 그림자 밖 invalid → `lidar_scan_invalid` 정지. **검사 실패 시 scan 신선도를 갱신하지 않는다**(lidar_scan 호출 전 정지).
- `look_around_rules_v1.reverse_tick`도 같은 결함(빈 빔 허용)이라 같은 `check_beams`로 바꿈(같은 이유, Lv3 승인 29bcda3e에서 변경 → 이 재검토 대상에 포함).
- 시험 `test_carry_rules_v2.py`(b139d1661be6), `test_look_around_rules_v1.py`(da1611bf67f0): Codex 반례 2개(빈 빔·같은 id 넓힌 마스크), 그림자만·불완전·frame 불일치·미등록 마스크, 완전 스캔 정상. 기존 시험은 그림자 밖 전체 커버리지 빔(1° 간격)을 붙여 갱신.

## 확인
- 반례 검증 `artifacts/codex_fix_20261206b/verify_s1_s2.py` 통과(4개 모두 차단, carry 불허, scan 미갱신). Codex 원본 `reproduce.py`는 첫 assert(결함 존재)에서 실패 = 반례 차단.
- 관련 시험 151 통과(vla_core·approach_r6·r6_ready·drive v1/v2·carry v2·ledger·depth gate v1/v2·look_around·d5 v1), PC 회귀 38 통과(71.2 s).
- 변경 전 사본: 세션 scratchpad(arm_task_ledger·carry_rules_v2·look_around_rules_v1 .orig). 되돌림 = 이전 SHA 파일로 교체(ledger 49e9ffd7, carry e0ef6404, look 29bcda3e).
