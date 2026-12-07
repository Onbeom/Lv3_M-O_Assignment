# L3-17 검토 요청 — 단계1 정지 복구: 점증 처짐 보상 v13g (2026-12-04, Claude)

실물 실행 0. 팔은 v13d 정지 상태 그대로(토크 ON, goal [2558,693,3519,2510], present ≈[2558,692,3524,2509], state 잠금).

## 1. 구현 (`r6_capture_move.py`, SHA ea0b0bf1…)
| 요구(Lv3 회신) | 구현 |
|---|---|
| 점증 보상 | stall(1 s <2 tick) 때만 4 tick 단계, 관절별 누적 ≤40, 한 회차 단계 ≤120. 각 단계 = 기존 commit(heartbeat 창·222 확인)·전류 감시 그대로 |
| 처짐 모양 | 보정량을 **키우는** 단계는 P서보 서명 필수: 전류 부호 = sign(goal−present), \|I\|≥20 mA. 줄이는 단계(계획 쪽으로 복귀)는 항상 허용 |
| 응답 확인 | 1.2 s 안에 ≥2 tick(50 %) 따라옴 → 계속, <1 tick이면서 전류 증가 → `jam` hold, 그 외 `weak` hold |
| 도착 | 계획 목표 ±12 유지. 운동 방향으로 목표를 12 넘게 지나치면 hold. 최종 B는 LIM_CAPTURE_V2 안(보정 포함 goal로 검사) |
| 경계 정착(추가) | 각 waypoint 도착 뒤 정지 대기(≤1.5 s) → 모든 관절 계획 ±6 tick 안으로(같은 4 tick 단계). 부하가 경로를 따라 천천히 변하므로 bias를 따라감. 정지 관절 ±12 이탈 hold 유지 |
| 접기 받침 구간 | 접힌 자세 각 관절 120 tick 안 = 받침 구간: 움직이는 관절 bias 0, 보상·정착 없음. `arrived_on_support` = 운동 방향으로 목표 앞에서 정지 + \|I\|≤250 mA + 모든 관절이 접힌 자세 ±23 → goal=present, `folded_on_support`. 그 밖의 정지는 hold |
| 기록 (b) | 단계마다 goal/present/전류/따라온 tick/판정, hold 직전 0.5 s 전류(마지막·최대) |
| 속도 검사 | 읽기 간격 ≥40 ms 창에서만 계산(연속 읽기 ±1 tick 흔들림 오판 방지) |

## 2. preflight 처짐 허용(제안)
- 기록된 goal이 없으면: \|goal−present\| ≤12, P서보 서명·≥20 mA인 관절만.
- 기록된 goal과 **정확히 같을 때만**(state 파일 직전 회차 `final_goal`, 또는 영수증 `initial_state.held_goal_ticks`): ≤ 40+6 tick 허용(이전 회차가 bias를 남기고 끝나므로). goal이 다르면 쓰기 전에 거부.
- 이때 처진 관절의 계획 위치 = present, bias = goal−present로 시작한다. 지금 실물: j3 gap 5(전류 −80 mA, 서명 일치)이므로 기록 goal 없이도 통과.

## 3. 영수증·state (F1)
- `initial_state = stopped_recovery`, start_ticks = unfold 계획 시작(15c6a3f6 그대로), **held_goal_ticks [2558,693,3519,2510]**(±23 안이어야 함, v13d 보고서 held_at_present).
- 새 폴더 `~/p3_capture_release_v13g`에 v13d의 `reports/capture_move_state.json`을 **cp -p로 바이트 동일 복사**(SHA 대조) 후 첫 명령. 원본은 그대로. 새 epoch의 이전 기록 = v13d stopped → stopped_recovery 일치.
- 예산 unfold 1·fold 1/부팅, 900 mA, 프로파일 8/3, 계획 SHA 고정(unfold 15c6a3f6, fold d36ae6d1).

## 4. 시험 (433 통과, 6 skip)
- 신규: 4 tick 보상 성공, 상한 40 초과 hold, jam hold, 처짐 모양 preflight 수락/거부(방향 반대·13 tick·서명 없음), 받침 도착, **중력 모형 왕복**(계획 기대전류−100 mA를 부하로, K=16 mA/tick(정지 때 −80 mA/5 tick), j2·j4 최소점에서 부호 반전): 펴기 보상 20단계·접기 14단계, 최대 bias 20, 펴기 ≈66 s. **실제 정지 자세 복구**: held goal 일치 시 B 도착, goal 1 tick 달라지면 쓰기 전 거부.

## 5. 처짐 기하 (필수 항목) — `capture_sag_geometry.py` fde628dd, `artifacts/capture_pose_v2/sag_geometry_v2/report.json` d89f2616
- 도구가 막는 실제 범위로 다시 계산: 정지 관절은 계획 ±12 넘으면 hold, 움직이는 관절은 자기 경로 위 지연(이미 검사한 자세) + 12 이내 지나침. 그래서 j2/j3 ±12 8조합 × 라이다 75/83/91(±40 일부 결과는 `sag_geometry_v1_partial`에 보존).
- 결과 **all_ok False.** 위반은 모두 접힘 근처(표본 5~18, 105~127 / 전체 경로)에서만 나옴:
  - 승인된 라이다 시작 예외 3쌍(base_scan~link5·gripper_left·gripper_right): 최소 6.0 mm(j3 +12 = 실제 처짐 방향). 모형 라이다는 read6에서 이미 겹치는 것으로 나와 실물과 다름.
  - 자기 쌍 link2~link5 8.2, link2~link4 8.9, base_link~link3 9.1, base_link~link4 9.3(이 쌍은 계획 시작 자세에서 이미 9.51 mm), link3~link5 9.6 mm. 접힌 받침 근처에서 떨어져 가는 쌍들.
  - 접힘에서 떨어진 구간(나머지 표본)은 ±12에서도 전부 ≥10 mm, B 근처 최소 11.6 mm.
- 추가로 ±6(경계 정착 허용)도 돌리는 중: `sag_geometry_v2_d6`. 회신 전에 끝나면 결과를 덧붙임.

## 6. 판단 요청
1. 보상 설계(1절), 특히 bias 줄이는 단계 무조건 허용·경계 정착 ±6·회차 상한 120.
2. preflight 처짐 허용(2절).
3. 기하: 접힘 근처 ±12 위반을 (a) 라이다 3쌍은 승인된 예외·모형 불일치로 보고 사용자 육안 확인, 자기 쌍은 받침 근처 해제 중인 쌍으로 수용할지, (b) 접힘 근처(받침 구간 120 tick)에서 정지 관절 허용을 12→6으로 줄여야 할지(±6 결과 첨부 예정), (c) 계획 변경이 필요한지.
4. v13g(38파일, SHA256SUMS **596ad2c5…**, CHECKS 실패 0, /cmd_vel pi_exec_cont 1개) + 영수증 초안 `artifacts/pi_capture_release_v13g_records_draft`(manifest 669a7368…, approval 010f9a5d…, review_turn 미정).
5. 실행 순서: v13g 복사·검증 → v13d state 파일 cp -p·SHA 대조 → inspect → execute unfold(복구) → 라이다 간격 육안 → fold.

## 7. 한계
중력 모형은 기대전류 크기와 추정 부호(반전 위치 가정)로 만든 것, K=16은 정지 1회 관측. 실물 마찰·걸림은 응답 확인으로만 잡는다.
