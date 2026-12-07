# 시연용 별도 테스트 — 현재 시작점 (2026-12-07)

최신: 코어 **59시험**의 잔여 지적 해소를 「체크」에서 확인했다(로컬·격리모의 범위). 후속owner계약은 O1/O2·mode/신선도 보완 후 **별도19시험** 통과·재검토 대기. 아래58/53/35 및 owner12는 단계별 이력이다. 실제 어댑터·실물 실행은 아직 없다. 다음 세션용 요약은 SESSION_HANDOVER.md.

**사용자 최신 결정: 원주 촬영은 다른 에이전트 담당. 이 담당은 원주에서 손 떼고 시연용 테스트만 만든다.** 원주 코드를 추가 수정·배포·구동하지 않는다. 폴더 안 과거 원주 후보/근거는 미실행 상태로 보존한다.

목표: **텍스트 지시 → 실제 LLM 계획 → 로봇 위치 찾기·물품 위치 찾기 → Nav2 이동(장거리 포함) → 집기 시도**. 성공/실패를 숨기지 않는다. 구현 방식은 LLM 계획+Nav2+해석적 IK이며, 학습한 VLA가 동작했다고 표시하지 않는다.

사용자 제한: 새 테스트 코드만 허용. 기존 launch·실사용 코드·영점·설정·Pi 배포본·기존 데이터는 변경하지 않는다. 이 폴더의 새 파일만 작성했다. 다른 담당이 같은 저장소를 사용하므로 보호 스냅샷 후 다른 담당의 문서 변경은 복원/덮어쓰지 않는다. AGENTS/STATUS/ToCodex/ToClaude는 이 담당이 쓰지 않았다. 검토 담당은 사용자가 지정한 Codex **「체크」**.

## 확인된 결과

- `mission_test.py`: 명령 계획은 target(can/pet/pack), 미리 등록한 탐색 구역 이름, 집기 의도만 받는다. LLM이 모터값/속도/임의 좌표를 만들지 않는다. 목표가 있던 곳을 미리 경유점에 넣지 않고, 구역 도착 후 관측으로 위치를 찾도록 분리했다.
- 실제 `gemma4:e4b` 텍스트 계획: `llm_text_plan_result.json`, 5.386초, 입구→먼 쪽 탐색→초코에몽/pack 집기 의도를 올바르게 해석했다. 새 모델 다운로드 없음. 이미지까지 포함한 첫 계획 호출은60초 시간초과였고 성공으로 처리하지 않았다. 텍스트 계획에는 이미지가 필요하지 않아 단계에서 분리했다. 새로운 CLI는 계획 오류를 robot_commands_sent=0으로 파일에 기록한다.
- 실제 LLM+실제 Nav2+모의 차체 연결: `runs/20261207-144004_231e7f82/mission_result.json`. LLM5.013초, 탐색3.125m/42.1초, 물품 쪽 접근.432m/8.25초, Nav2 목표3개 모두 성공, 소유 프로세스 정리 후 remaining=[](`cleanup.json`). **물품 위치·집기 ACK는 명시적 합성값**, 최종 missed. 실물 증거 아님.
- 계획 fixture+실제 Nav2 연결은 별도 `runs/20261207-143536_e63bad39/`에 보존. 이것은 LLM 호출 결과로 세지 않는다.
- `perception_test.py`: 기존 `recycle_geometry`가 잰 depth component의 영역/3D 위치를 쓰고, LLM에는 그 crop의 종류만 묻는 방식으로 변경했다. 처음 whole-image VLM bbox 시험은 실제로 그리퍼 쪽을 지목해 **제어용 채택을 거부**했다(`llm_visual_result.json`: [217,356,503,456], 실제 물품은 약[232,105,295,241]). 이전 `visual_box()`는 진단용으로만 남긴다. 기존 `recycle_grasp_candidate`를 읽기 import해 정렬 depth·K·TF·바닥평면·로봇 제외 마스크로 map 좌표 후보를 계산한다. 잘못된 ROI/미확인 보정/오래된 영상/깊이 누락/unknown 자세는 hold/reobserve. 후보를 집기 인증으로 표시하지 않는다.
- 실제 crop 분류 진단 `llm_crop_diagnostic.json`: 그리퍼=other, 초코에몽=pack, .605초. **수동 주석한2개crop만 분류한 진단**이며 자동 검출·실제depth 위치·일반 정확도 시험이 아니다. 자동 crop은 depth component에서 만들도록 코드/시험으로 분리했다. LLM 지연 뒤 새 depth를 다시 받아, 바퀴/카메라 정지와 유일한3D/bbox 대응을 확인하며 옛 stamp를now로 바꾸지 않는다.
- `pick_plan_test.py`: 기존 IK/프레임/`pick_r6_guard`를 읽기 import해 pregrasp→grasp→close→lift 후보를 계산. 현재 촬영 B 자세를 R6 집기 시작 상태로 위장하지 않으며 밖이면not_ready. 전체 팔 충돌/실제 경로가 아직 확인되지 않아 **항상 actual_arm_command_allowed=false**.
- `demo_nav2_test.launch.py`: bridge=false만으로 실제 graph의 다른 bridge와 단절되지 않는다는 검토R1을 반영했다. 이제 **빈77/78·LOCALHOST·loopback·remote peers없음**을 자식 launch 전에 강제하는 모의 preview뿐이다. 실제domain shadow launch가 아니다. 실행검증 `runs/20261207-150357_5192bda8/preview_result.json`: /nav_cmd_vel발행1/소비0, /cmd_vel·/robot_task발행0, cleanup남음0. 검사기 자체가 선입장해 빈도메인 거부가 발생한 시도와 임시 ROScontext 오류 이력도 runs에 보존, 순서/실행기를 수정한 뒤 위 실행 통과. 원본 Nav2 launch는 불변이다.
- 검토R2: goal UUID·pending 수락future·취소 응답·terminal result·실제0측정을 각각 추적한다. 늦은 수락도 자기goal을취소하며, stop5회만으로종료를주장하지않는다. 미확인은stop_unconfirmed, 다음goal금지. 독립client실행은 거부하고 Nav2server를소유한Supervisor의token/PID/starttime/domain을초기화전확인한다. 미확인 종료 뒤 소유server 정리는 action정상ACK와 별도로 기록한다.
- 검토R3: 요청/카메라/프레임/clock/owner·motion generation/sequence/stamp/후보를SHA로묶고, 추론종료뒤생성된새sequence만재관측으로받는다. 추론구간의연속관측·명령generation·최대.2초간격을확인하는StillWindow가필요하며두끝점만같으면거부한다. 이것이실물구동허가는아니다.
- 현재 순수 시험: mission15 + perception19 + IK계획6 + ownergoal/격리13 = **53개 통과**(`demo_recheck_tests.log`). 원주11개와 합산해 시연 시험 수를 부풀리지 않는다. 최초35개는수정전이력이다.
- R2 수정후실제Nav2 모의 재검증 `runs/20261207-150455_53dfa1ca/`: fixture계획(LLM재호출아님), 탐색3.158m+접근.414m, 목표3개성공,미확인정지없음,cleanup남음0. 원본Nav2/제품불변.

최신 재검토2: S1 zero-window 연속성/source stamp/sequence와 S2 probe instance 중복 검사를 보완했다. **기존코어58시험통과**(`demo_recheck2_tests.log`), preview domain77은 `runs/20261207-151541_7b147b3e/`, Nav2fixture domain78은 `runs/20261207-151542_1703437a/`. 이전53/35는이력이다. 허용된후속순수owner계약 `demo_owner_contract.py`는별도12시험통과·`OWNER_REVIEW_REQUEST.md`로별도검토하며모든결과physical publish불허. 이58/12를실제시연성공이나실물승인으로쓰지않는다.

## 아직 실물 시연 명령을 주지 않는 이유와 다음 구현

실제 Nav2 테스트는 지금 도메인77/78·LOCALHOST로만 실행할 수 있다. 도메인23/원격 peers는 초기화 전에 거부한다. `Nav2SimPort`의 인식/집기는 합성이라는 사실을 결과에 명시한다. `--execute`로 실물 전체 미션을 실행하는 어댑터는 아직 없다.

원래검토turn은app wait_threads에서 `01a24f0b-b365-7421-84a1-519532eadac5`로확인했다. R1/R2/R3수정후같은ID재검토를요청한다. 승인으로추정하거나실물실행을시작하지않는다.

남은 핵심:

1. **실물 테스트 전용 주행·집기 자세 전환 계약/경로.** 기존 촬영 overlay는 촬영 자세를 위한 것이고, 현 B를 주행/집기 자세로 간주할 수 없다. drive_v2→R6 전환·FCL/장착 팔 외곽·실제 Pi ACK를 먼저 검토한다. 기존 `r6_ready`/R6 gate를 false에서true로 고치거나 `ARM_IK_LIM=classic`으로 우회하지 않는다. 기존 launch/driver를 덮어쓰지 않고 새 테스트 경로만 허용된다.
2. **실제 관측 어댑터.** 로봇 자기 위치는 AMCL/Cartographer의 현재 map→base와 scan 정합으로 확인한다. 쓰레기 위치는 카메라 bbox+동기화 depth+실제 TF로 찾는다. LLM 시각 응답은.5초보다 느릴 수 있으므로, 예전 frame의 stamp를 now로 바꾸지 않는다. LLM 선택 뒤 최신 깊이에서 같은 물체를 재연결하고, Nav2 장거리 이동 후 다시 관측해야 한다. semantic/TF 보정은 실제 확인 전 인증되지 않는다.
3. **Nav2 마지막 접근과 실제 IK 집기 연결.** 모의의 Nav2 도착 오차 약.12m는 팔 집기에 충분하지 않다. 현재.4m standoff를 실제 도달 위치라고 가정하면 안 된다. 마지막 구간은 새로운 관측과 IK 도달성/물품·차체 여유로 판단하는 정밀 접근이 필요하다. 실제 arm 명령은 현재값·offset·한계·전체 경로·Pi command ID/측정 도착 확인이 모두 맞아야 한다. 실패/응답 미확인 후 추가 주행·open/home/자동 재시도 없음.

사용자 지도 결정: p3_A/B/C는 같은 경기장 구조이고 당시 수거함 유무가 다르다. 현재 흰 수거함3개. 원래3개가 지도에서 관측됐다고 위장하지 않고, 현재scan/costmap에 추가 상자를 장애물로 반영한다. 지도와 실제scan 정합을 먼저 확인한다. 시작 위치를 과거 SLAM 끝 위치로 자동 간주하지 않는다. 운반은 이번 집기 시도에서 끝내며 물체를 든 후 일반 Nav2 이동을 추가하지 않는다.

## 로봇 없는 재현 명령

아래 명령은 새 테스트 폴더에서만 결과를 만든다. 실제 로봇 명령이 아니다.

```bash
cd /home/pa4/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207
PYTHONDONTWRITEBYTECODE=1 python3 -B -m unittest test_mission test_perception test_pick_plan -v
python3 -B mission_test.py --mode plan-only --text '초코에몽을 찾아 이동해서 집기를 시도해' --scene scene_SIMULATION_ONLY.json --out text_plan.json
```

모의 실제 Nav2 연결(도메인78이 비어 있어야 하며 기존 프로세스는 정리하지 않음):

```bash
cd /home/pa4/waffle-mpx-lyrical
source tools/lyrical_env.bash
PYTHONDONTWRITEBYTECODE=1 python3 -B lessons/13-react/demo_nav_pick_test_20261207/run_nav2_sim_test.py
```

`DEMO_REVIEW_REQUEST.md`로 「체크」 검토 후 다음 단계로 진행한다. 실물 실행 승인과 실행 명령은 아직 없다.
