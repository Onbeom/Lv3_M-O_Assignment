# 16번 통합 모의 계획 (2026-12-07, Lv3 L3-45 요청, 코드 0)

## 0. 반대 의견 — "production 연결"은 지금 하지 않는다
NEXT_SESSION_TODO 16번 문구는 "새 모듈을 pc_all·ROS에 production으로 연결"이지만, C6(운영 연결 보류)이 유지 중이고
차단 항목이 남아 있다: Codex S1/S2 뒤 "Pi 실측 정지 근거·실제 잠금 해제 gate 별도", 잡기 코드(approach_r6·pick_r6_guard·
recycle_grasp_candidate)에 손가락–바닥 검사 없음(L3-44 R2), grip_monitor 임계값 None(실측 전 carry 거부), drive 계약 v3 미등록.
그래서 이번 범위는 **`--mock` 경로 안에서만** 새 모듈을 연결해 흐름을 검증하는 것이다. 실행·그림자 경로(FakeIO 아닌 io)는 바꾸지 않는다.

## 1. 현재 상태 (읽기 확인)
- pc_all `--mock`: voice_bridge_mock + mock_ask + FakeIO + MockExecutor(VLA 단계 흉내). 미션 FSM·증거 규칙은 안 씀.
- 순수 모듈(미연결): recycle_mission.RecycleMission, mission_mock_io.MockIO, verified_carry(v1), carry_rules_v2(EvidenceMap·SetAsidePlanner),
  look_around_rules_v1, grip_monitor, arm_task_ledger(이미 pc_all 연결). offline_checks_v1 95시험·PC38 회귀 기록 있음.

## 2. 제안 범위 (승인 시 구현)
1. 새 파일 `mission_sim_adapter.py`: RecycleMission이 내는 추상 intent → MockIO 모의 결과 → 미션 상태 전이.
   carry 허가는 carry_rules_v2(EvidenceMap seen_clear + 현재 자세 불확실도)와 grip_monitor.carry_allowed 둘 다 통과할 때만.
   grip 임계값은 시험 fixture에서만 명시 주입(운영 기본 None 유지 → 실제 경로에선 carry 거부 그대로).
2. pc_all: `--mock --mission` 일 때만 `make`가 MissionSimExecutor(GuardedIO(FakeIO…))를 쓰게 분기. `--mission` 단독·`--execute`와 같이 쓰면 시작 거부.
   arm_task_ledger 공유 원장·취소 후 stop 규칙(R3-A/B)은 그대로 통과해야 함.
3. 시나리오(voice_bridge_mock JSON, 고정 시각):
   S1 정상: "캔을 수거해" → 확인 "네" → 탐색 → 인식 → 접근 → 잡기 → 운반 → 놓기 → 완료 보고.
   S2 취소: 운반 중 "그만" → stop 1회·팔 pending 유지·미확인 작업 잠금.
   S3 새 지시: 접근 중 "페트병 먼저" → 기존 즉시 덮어씀(규칙) → 새 확인.
   S4 통신 끊김: bridge close_stdout / FakeIO 응답 끊김(watchdog stale) → 정지·재연결 전 재개 금지.
   S5 실패 복구: 잡기 'missed' → 재관측 1회 → 실패 시 보고·정지(무한 재시도 없음).
   S6 증거 무효: 운반 중 evidence contract 변경 → seen_clear 전부 무효·정지.
   S7 경로 막힘: 라이다 벽 → 확인 칸 안 우회, 없으면 정지 대기(사용자 결정 0-CW ③).
4. 검사: 시나리오별 기대 사건 순서·금지 사건(/cmd_vel 발행 0, 확인 전 움직임 0, stop 뒤 새 명령 0) 자동 판정.
   이어서 R1~R3 회귀·PC38·offline_checks 재실행, 결과 `artifacts/integration_sim_v1/`.

## 3. 범위 밖
ROS/Nav2 프로세스(14번에서 따로), 실제 Pi·도메인 23, GPU 모델, 운영 경로 활성화, 임계값 실측값 대체.
"모의 흐름 통과"는 운영 준비 완료가 아니다(C6 그대로).

## 4. Lv3에 묻는 것
- 범위 2-1~2-4 승인 여부, pc_all 분기 방식(`--mock --mission`만) 승인 여부, 추적 파일(pc_all.py) 수정은 TRACKED_CHANGES 기록.
