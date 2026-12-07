# DEMO-NAV-PICK-TEST-CODEX-20261207-01 — 「체크」 검토 요청

## 재검토2 — S1·S2 수정 완료(현재본)

검토중추가통지한비정상입력선행검사(None/문자열/inf/NaN/bool·잘못된clock)1시험을포함한현재코어는 **59/59**이다. 아래58은그추가전이력. zero_observation.py/test_nav_goal_ledger.py 변경을「체크」에명시통지했고hash/로그를갱신했다. 정상입력동작은바꾸지않아이추가뒤ROS는반복하지않았다.

재검토1 실제turn은app wait_threads에서 `01a24f1d-7136-7b80-a2e5-8fb39110db2c`로확인했다. 이전결과는원문보존. 실제adapter/실행미승인유지.

- S1: `zero_observation.py`의ZeroWindow가각스트림의callback수신monotonic/ROS source생성stamp/receive sequence를별도로검사한다. 새terminal/cancel뒤의관측만받고,수신/생성간격>.2초·역전·replay·비영점/비정상이면zero창을폐기한다. gap뒤한개zero는새창의시작일뿐이며,최소.3초수신창과.3초source창을연속표본으로덮어야한다. Nav2SimPort의실제callback둘이이도구를사용한다. source/receive공백,중복/역전,전terminal queued sample,NaN/nonzero,새창재축적회귀를추가했다.
- S2: probe이름을UUID로고유화하고명시namespace사용. `get_node_names_and_namespaces`의전체entry에서정확히자기(name,ns) **1개뿐인지** 창내매순간/종료에검사한다. 동명동namespace2개·다른namespace동명·검사중타노드추가를거부하는순수회귀추가. 기존노드를이름으로모두제외하지않는다.
- 모의실행: preview domain77 `runs/20261207-151541_7b147b3e/` endpoint snapshot /cmd_vel0,/robot_task0,nav출력소비0,cleanup남음0. 새정지창을쓴Nav2fixture domain78 `runs/20261207-151542_1703437a/` 목표3개/결과/cleanup을함께대조해달라. 두domain은독립적으로실행했고소유PID만정리했다. 기존노드/domain23/Pi/원주접근없음. endpoint snapshot을preview생애전체메시지0인증으로표현하지않는다.
- 현재기존시연코어시험 **58/58**(15+19+6+18), `demo_recheck2_tests.log`, source해시demo_review_sha256.json. 코드고정후재검토요청.

허용된후속순수설계범위에서만든owner계약초안은별도 `OWNER_REVIEW_REQUEST.md`/별도ID다. 이재검토판정을미리사용하지않으며, 기존58시험의승인으로새owner계약이승인됐다고쓰지않는다.

## 재검토1 — R1·R2·R3 수정 완료(현재본)

기존실제검토turn은 app wait_threads에서 `01a24f0b-b365-7421-84a1-519532eadac5`로확인했다. 기존회신원문은DEMO_REVIEW_RESPONSE.md에보존한다. **새 실제실행/영수증 요청이 아니라 테스트 수정분 재검토**다.

- R1: preview_isolation.py의초기guard가77/78·LOCALHOST·원격peer없음을ROS초기화전강제, Cyclone loopback을고정하고임시Context+전용Executor로빈graph를확인한뒤자식launch한다. 실제실행 `runs/20261207-150357_5192bda8/preview_result.json`에 /cmd_vel=0,/robot_task=0,/nav_cmd_vel publisher1/subscriber0,cleanup.remaining=[]가있다. 검사기선입장거부·임시Context오류를실제발견해고친이력도보존했다. 실제domain shadow는미구현·금지.
- R2: nav_goal_ledger.py에자기goalUUID/pending future/늦은수락/cancel응답/terminal상태/측정zero를분리. Nav2SimPort는새UUID로요청하고timeout뒤에도callback/handle을유지하여늦은수락시동일goal을취소한다. cancel거부·result미확인·basezero미확인은stop_unconfirmed이며다음goal금지. 별도client가소유없는Nav2server에요청하지못하도록Supervisor token·nav PID/starttime/domain manifest를ROS초기화전/새goal전에확인한다. bounded drain후에도미확인이면미확인보고를유지하고Supervisor의자기server정리는별도사실로기록한다. 순수반례회귀와실제Nav2fixture재검증 `runs/20261207-150455_53dfa1ca/` 목표3성공(3.158m+.414m),미확인정지0,cleanup0.
- R3: semantic_observation.py의관측식별/request/camera/frame/world/clock/owner/generation/sequence/source stamp+후보SHA바인딩, inference종료시각·clock·request바인딩, 새frame의sequence·generated_t가old및추론종료뒤라는조건을강제했다. endpoints대신StillWindow(구간전체관측/command generation/속도/소유권,최대간격.2초)가창전체를덮어야한다. 같은frame/더오래된frame/sequence역전/다른request동일id/추론종료전frame/관측gap/중간이동을거부한다. 수동crop진단에는바인딩이없어diagnostic_candidate_id_only만내고실제재관측에못쓴다. 여전히actual_arm_command_allowed=false.

현재시험 **53/53**(mission15/perception19/pick6/goal·격리13),로그demo_recheck_tests.log. 현재대상SHA는demo_review_sha256.json. 새도움파일/관련코드수정만했으며원주파일·Pi·도메인23·기존launch/제품/기존문서수정0. 이전35/29는아래이력이다. 이버전에서코드고정하고재검토대기.

## 인식 추가 시험 반영(revision2)
최초 요청 뒤 실제 whole-image bbox 시험에서 VLM이 그리퍼 쪽 좌표를 내는 실패를 발견했다. 이 방식은 채택 거부·진단용으로만 남기고, depth component에서 crop/좌표를 만들고 LLM은 후보ID별 종류만 분류하도록 perception_test.py/test_perception.py를 갱신했다. 오래된 semantic 응답 뒤 최신 depth의 유일 대응·정지 증거·원본 stamp 보존을 추가했다. 실제 수동2crop 분류만 .605초에other/pack 맞음(llm_crop_diagnostic.json), 자동검출·실제depth성능으로 주장하지 않는다. **현재 시연 시험35(15+14+6)통과**. 요청1차의29개 표기는 추가 시험 이전 이력이며 현재본은35개다. 추가 변경/새 실패를 숨기지 않으며 이 버전까지 재검토 요청한다.

사용자 요청: 원주는 다른 에이전트에 맡기고 별도 시연 테스트를 만들 것. 텍스트→LLM→로봇/물품 위치 찾기→Nav2(장거리 가능)→집기 시도. **새 테스트 코드만 허용, 기존 launch·실사용 코드 수정 금지.** 실제 집기 성공은 필수 아님. 도구 전송 권한: 사용자 지정 「체크」.

검토 대상: 이 폴더 mission_test.py, nav2_sim_port.py, run_nav2_sim_test.py, perception_test.py, pick_plan_test.py, demo_nav2_test.launch.py 및 각각 test_*.py/로그. 원주 파일은 범위 밖이고 추가 수정·실물 실행 없음. 자세한 결과/경로/미완료는 DEMO_README.md.

근거: 실제 로컬 LLM 텍스트 계획5.386초, LLM→실제 Nav2→모의 차체 시험1회 추가(LM5.013초, 탐색3.125m+접근.432m, 목표3개 성공, cleanup.remaining=[]). 물품 관측·집기는 합성값임을 명시하고 physical_demonstration=false. 순수29시험 통과. 현재 actual_arm_command_allowed는 항상false. 새 Nav2 preview launch는 bridge=false이고 아직 실행하지 않음.

질문:

1. 테스트 코드의 좌표·최신성·취소/목표·모의 provenance·예외 처리에 고칠 점이 있는가? 실제 ROS 모의 실행 재현은 허용하되 도메인23·Pi·원주에는 접근하지 말 것. 모의 지도를 실물 맵으로 바꾸지 말 것.
2. 기존 파일을 byte 불변으로 유지하는 새 preview launch(bridge=false)와, 이후 새 **실물 테스트 어댑터/격리 test launch**를 준비하는 범위에 동의하는가? 이번 회신을 실물 실행 허가로 삼지 않는다.
3. 실제 시연의 선행 설계 범위를 결정해 달라. 촬영 B와 drive_v2와 R6 집기는 계약이 다르다. 기존 guard를 완화하지 않고 테스트 전용 자세 전환 경로/동작 owner/실제 Pi ACK/장착 팔 외곽을 검토해야 한다. 원주 담당의 현재 actuator 소유권과 충돌하지 않아야 한다. 이 문제를 숨긴 채 `pc_all --execute`를 안내하지 않는다.
4. 위 후속 설계를 위해 최소한 어떤 현재 관측·경로 검증이 필요한가? 반복 snapshot/영점 재설정·사용자 손지지·기존 driver 수정은 요구하지 말 것. 현재 로봇은 다른 담당의 원주 작업 중이므로 이 세션은 추가 조회/구동하지 않는다.

심사 결과는 이 채팅 최종 답변과 **새 파일 DEMO_REVIEW_RESPONSE.md**에 실제 검토turn/판정/지적/다음 허용 범위를 적어 달라. 기존 AGENTS/STATUS/ToCodex/ToClaude 및 제품 코드는 수정하지 말 것. 승인 영수증/가짜 실제ACK를 만들지 말 것.
