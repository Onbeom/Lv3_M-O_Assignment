# L3-45 요청 — run8 진행 보고 + 15번 경량화 실행 도구 + 16번 통합 모의 범위 + 14번 실제 맵 ROS 모의 범위 (2026-12-07)

사용자 지시(12-06): "백그라운드 작업과 1~3번(run8·통합 모의·실제 맵 모의)과 5번 경량화부터 진행". 이번 요청은 실행 승인 단위를 나눠 묻는다.
장치·Pi·도메인 23·GPU 실행 0, 추적 파일 수정 0, 커밋 0.

## 1. run8 (L3-44 R3 AA1~AA5) — 진행 중, 결과 아님
- 규칙 `d5_drop_contract_run8.py`(c5165d6e) + 시험 `test_d5_drop_contract_run8.py`(85b339e5, 8 통과), run7 시험 11 회귀 통과.
  prereg `artifacts/d5_drop_contract_v1_run8/prereg.json`(e4abc0b3, 00:46) → m3 완료(00:49) → z2 진행 중. 로그 `artifacts/run8_pipeline.log`.
- dz 모형: C1.item_local을 메모리에서 감쌈(C1 파일 불변) — 눕힘 조합의 frac = 100+dz 표지일 때 물품을 그리퍼 좌표에서 rot_y(g)ᵀ(0,0,−dz)만큼 옮김.
  모든 C1/C2/L5/R6 함수가 호출 시점에 이 모형을 씀(시험: 회전 불변·world z −dz·grip_z = 기존+dz).
- 단계: m3(Z1·Z4, dz마다 F4′·E1v2′·K2′ 0/5/10 mm) → z2(하강 +.06·.005 간격·잡기·들기·복귀 + AA2 접촉: 두 손가락 닫힘 범위 안 접촉·패치 높이 ≥.005, "잡기 안정성 미검증" 표기)
  → z2t(AA4: coke·pokeball 눕힘 g 1.0/1.2 가운데 높이, 원기둥 접촉 단면 일반화) → q2 → ik → fcl → look → robust → path → verdict(AA3).
- **prereg 전 개발 시범(공개, 근거 아님):** g .98 dz .010 r .255 한 점 Z2 통과(옆 간격 .0125, 패치 30 mm). 같은 조합 r ≥ .26은 수직 하강(+.06) IK 실패 → 창이 L3-44 §4 참고값(.245~.27)보다 좁아질 것으로 보임. coke g1.0 r .245/.263은 하강 IK 실패.
- m3 첫 값(g .94 dz 7.5): F4′ 0, E1 .0403, K2′ .0257/.0217/.0176 — 전부 결과 보고(L3-46)에서 정리.

## 2. 15번 경량화 실행 도구 — 실행 승인 요청(조건부)
- `llm_light_bench.py`(f8b29534) + 시험 `test_llm_light_bench.py`(7cd3c306, 8 통과) + router_eval 3 통과. 계획 갱신 `LLM_LIGHTWEIGHT_PLAN.md` 끝 절(340a20ee).
- 격리: 임시 OLLAMA_MODELS(manifest 복사·blob 심볼릭 링크·없으면 거부·NOPRUNE), 자기 포트 11534(11434·사용 중이면 거부), setsid serve·PGID 기록·그 그룹만 종료·남은 PID 0 확인·임시 폴더 삭제.
  시작 조건: nvidia-smi 정상·GPU compute 0·공유 Ollama 적재 0(내리지 않음)·포트 비어 있음.
- 설정 4개(qwen2.5:1.5b / gemma4:e4b × num_ctx 4096/2048), 24문항 + 긴 문맥 2개(`eval/router_longctx_v1.json` a73d1b0f, B는 2048 잘림 관찰용).
  옵션 temperature 0·seed 42·num_predict 128·format=ROUTER_SCHEMA, gemma think=false·qwen think 미전송. 프롬프트·schema는 pc_all 원문과 AST 대조 시험.
- **현재 막힘:** dry-run에서 nvidia-smi "Driver/library version mismatch(NVML 595.112)" → 시작 조건 불충족. 사용자 재부팅 필요.
- 요청 **Q1:** 재부팅 뒤 dry-run `would_start=true`이고 Isaac·학습 프로세스 0일 때 `--run artifacts/llm_light_v1/<시각>` 1회 실행 승인 여부. 결과로 교체 결정하지 않고 L3로 보고.

## 3. 16번 통합 모의 — 범위 승인 요청 (`INTEGRATION_SIM_PLAN_20261207.md`, 40ef3ed0)
- 반대 의견: TODO 문구의 "production 연결"은 C6 차단 항목(정지 근거 Pi 실측·잠금 해제 gate, 잡기 코드 손가락–바닥 미검사, grip 임계값 None, drive 계약 v3 미등록) 때문에 지금 하지 않음.
- 제안: `--mock --mission`일 때만 새 `mission_sim_adapter.py`로 RecycleMission·MockIO·carry_rules_v2·look_around_rules_v1·grip_monitor 연결(실행/그림자 경로 불변, `--execute`와 같이 쓰면 거부).
  시나리오 S1 정상 흐름 / S2 운반 중 취소 / S3 새 지시 덮어쓰기 / S4 통신 끊김 / S5 잡기 실패 복구 / S6 증거 계약 변경 / S7 라이다 막힘 우회·정지 대기. 금지 사건 자동 판정, R1~R3·PC38·offline_checks 재실행.
- **Q2:** 범위·분기 방식 승인 여부(pc_all.py는 추적 파일 → TRACKED_CHANGES 기록).

## 4. 14번 실제 맵 ROS 모의 — 범위 승인 요청 (`REALMAP_ROS_SIM_PLAN_20261207.md`, c429b3fa)
- A 세계 생성(p3 지도 파생본 .02 격자 → 모의 벽, 명목 tape·수거함 3개, ±1칸 검사), C 운반 경로 게이트(`carry_route_gate.py`: ComputePathToPose 경로 외곽 칸 전부 seen_clear일 때만 FollowPath, cross-track > 증거 여유면 정지, 반례 시험) — 둘 다 비ROS 구현.
  B Nav2 RPP/DWB(도메인 77/78 격리, /nav_cmd_vel→bridge→/robot_task→모의 Pi, PC /cmd_vel 0) 지도 B·bin 접근 1개 목표·각 1회는 A·C 검토 뒤 별도 실행 승인.
- **Q3:** A·C 구현 승인, B는 그 뒤 따로 받는 순서 승인 여부.

## 5. 기타
- run8 결과 보고는 L3-46. 다음 번호 L3-46.
- Codex 추가 검토 후보(사용자에게 알림 예정): 잡기 코드 손가락–바닥 미검사(C6 차단), 16번 pc_all 분기.
