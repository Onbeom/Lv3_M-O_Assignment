# CODEX_FIX_20261207b — MISSION-SIM 재검토 잔여 S1~S3 반영

근거: `ToClaude.md` 맨 위 Codex 재검토(turn 01a24d85-3117-7e12-94dd-c22d2be06f36). CPU·모의만, 로봇·Pi·ROS·GPU 0(경량화 측정은 별도), 커밋 0, git 추적 파일 0.
C6 운영 연결과 손가락–바닥 검증 보류는 그대로다.

| 파일 | 수정 전(1차 수정본) | 수정 후 |
|---|---|---|
| `carry_evidence_v3.py` | 3af6fee9 | 3a8e37be |
| `carry_route_gate.py` | 45b631a0 | f723bf45 |
| `mission_sim_adapter.py` | 43a2da20 | 44ea6d0f |
| `test_carry_route_gate.py` | d8dfe087 | 6d0c987f |
| `test_mission_sim.py` | 6781bde5 | 4c149136 |

바뀌지 않은 파일: carry_planner a171243b, carry_rules_v2 31c4485c, look_around_rules_v1 3a699386, pc_all 638759d1.
원본은 `artifacts/codex_fix_20261207b/pre/`, 수정본은 `post/`에 있다. 되돌릴 때는 pre/를 복사한다.

## 수정
- **S1:** 방향 항은 이번 프레임이 실제로 채택한 칸에만, 그 칸의 **유효한** slant로만 쓴다(v2와 같은 거름: 유한, 0 < slant ≤ 1.0). 거부된 항목(음수, 0, 너무 먼 값, NaN, 문자열)은 메타데이터를 바꾸지 못한다. 같은 칸이 한 프레임에 여러 번 나오면 유효한 것 중 가장 큰 값을 쓴다(보수적). v2가 True를 1.0으로 받으므로 방향 항도 1.0으로 계산한다. 출처 `seen_src`(프레임 시각, yaw, slant)를 함께 저장한다. `obs_heading_term`은 값이 음수거나 유한하지 않거나, 출처와 맞지 않거나, seen 항목과 시각이 다르면 unknown으로 보고, 그러면 게이트가 멈춘다.
- **S2:** 정착 창은 **지금 차단 구간의 첫 blocked tick부터** 시작한다. 차단 전의 정지나 이전 차단 구간은 쓰지 않고, 차단이 풀렸다가 다시 막히면 새 창을 연다. 창 길이 ≥ .2 s에 더해, 창 안의 **평균 이동 속도 ≤ .005 m/s, 회전 ≤ .5°/s**(명목)여야 한다. 이 조건으로 STOP_EPS 안에서 기어가는 경우를 거른다. 이름은 `pose_settled_proxy`, 사유는 `base_not_pose_settled`로 바꿨다. **바퀴가 멈췄다는 근거가 아니라 pose 기반 대리값**이라고 코드 설명에 적었다. 실제 정지 근거(측정 출처, 시각, 세대, 연속성, 정지 명령 뒤 이동)는 C6 아래에서 따로 연결한다.
- **S3:** 판정기에 채널별 허용 action과 필수·허용 필드 형식표(`COMMANDS`)를 넣었다. 범위는 모의 미션이 실제로 내보내는 명령뿐이고, 운영 프로토콜 전체 정의는 아니다. 알 수 없는 채널·action·필드, 형식 오류는 `command_invalid`로 기록한다. NaN·Inf는 중첩된 list·dict 안까지 찾는다. 형식이 틀린 stop은 정지로 치지 않는다.
- **음성 회귀(Codex 요청):** `N1`은 중간 둘러보기 없이 집기 전에 멈추는 경우(금지 사건 0)를 확인한다. `N2_F1`은 미해결 F1을 판정기가 잡는지(item_collision) 확인하고, F1을 고치면 금지 사건 0을 기대하도록 바꾼다.

## 시험(`artifacts/codex_fix_20261207b/`)
- gate + 모의: **67 통과**(`tests.txt`, gate 36·모의 31). 시나리오 21건 중 N2_F1(의도한 263건)을 뺀 20건은 금지 사건 0.
- PC38 통과(`pc38.txt`), 순수 115 통과(`pure.txt`).
- 회신 반례 재실행: `verify_recheck_counterexamples.json`. S1 항 .00873 유지, S2 차단 전 정지는 wait, 기어가는 25 tick은 모두 wait, S3 세 형식 모두 사건으로 잡힘.
- Codex `reproduce.py`는 S2 결함이 있다는 가정에서 assert하다 실패한다(`codex_recheck_reproduce_after.txt`). 결함이 고쳐졌다는 뜻이다.

## 남은 것(이번 범위 밖)
F1: 빈 손 이동까지 공통 출력 경계에서 차체 sweep 검사(설계 → Lv3). F2: 넓힘 때문에 둘러보기가 필요함. 외곽 넓힘 공식의 운영 전제(회전 중심과 거리 원점, 실측 .08/.20·정지 지연, epoch로 묶인 방향 오차 상한)는 C6 요청 때 다룬다.
