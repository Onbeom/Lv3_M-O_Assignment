# DEMO-NAV-PICK-TEST-CODEX-20261207-01 — 재검토2 실제 회신

검토자: 「체크」 Codex. 2026-12-07 15:23 KST 이후 이 문서 작성 turn. 이전 검토turn `01a24f1d-7136-7b80-a2e5-8fb39110db2c`는 이전 회신 식별이며 이번 turn UUID로 재사용하지 않는다. 이번 정확한 turn UUID는 도구에 없어 만들지 않았다.

**판정: S1·S2 제출 수정 확인, 해당 재검토 잔여 지적 해소. 로컬 테스트/격리 모의 범위의 확인이다.** 실제 adapter·실물 실행·Pi·domain23·원주·실제 domain shadow/영수증은 계속 미승인이다. 별도 OWNER 요청은 이 판정에 포함하지 않으며 OWNER_REVIEW_RESPONSE.md에 분리했다. 아래 이전 회신은 보존한다.

- **S1:** ZeroWindow가 source 생성 stamp와 callback monotonic 수신 시각을 나눠 검사하고, terminal/cancel 시 양쪽 시작점을 새로 잡는다. 수신/source간격>.2초·역전/중복·sequence replay·stale/비영점/invalid 입력은 기존zero창을 폐기한다. 공백 뒤 첫zero는 새 창의 시작이며 source와receive 모두 .3초를 새 표본으로 덮어야 한다. 현재 Nav2SimPort의 odom/cmd callback 둘이 이 도구를 사용하고, terminal/cancel 뒤 reset_zero 경로도 확인했다.
- 기존1초 공백 반례를 직접 다시 실행: 10초·11초 zero만으로는 ready=false, 이후11.1/11.2/11.3의 연속zero를 새로 넣어야 ready=true다. sourceclock와receiveclock의 유효성 확인 전 비교하지 않도록 추가한 입력검사도 최종본까지 읽고 시험했다. 이것은 연속 표본의 명목zero 판정이며 실제 제동거리/실물 정지 인증은 아니다. 실제 adapter의 publisher/측정 출처·clock mapping은 여전히 미구현이다.
- **S2:** UUID probe와 명시namespace, 전체(name,namespace) entry에서 자기1개만 허용하는 검사를 창 매순간/종료에 수행한다. 자기 이름 전체를 제거하던 필터는 없어졌다. own+동명2개, own+다른namespace동명, 검사 중 타노드 추가 반례를 직접 거부 확인했다. domain77/78·LOCALHOST·loopback/peer 제한과 타 프로세스 비종료 정책은 유지된다. 검사 이후의 미래 graph 상태를 영구 보증하는 것으로 표현하지 않는다.

## 직접 시험 및 제출 기록 대조

- 최종 코어 **59/59, .035s, exit0** 직접 통과. 요청 이후 `zero_observation.py`/시험의 입력검사 보완을 명시 통지받았고, 그 변경까지 포함한 해시와59시험을 확인했다. 최초58해시는 별도 보존했다. 별도 owner12시험과 합쳐 코어 승인 수로 쓰지 않는다.
- preview `runs/20261207-151541_7b147b3e`는domain77, `/nav_cmd_vel` publisher1·subscriber0, `/cmd_vel`·`/robot_task` publisher0인 endpoint snapshot, cleanup.remaining=[]·run error=null 확인. 한 시점의 endpoint 관측이며 메시지0/생애전체 무동작 인증이 아니다.
- Nav2 fixture `runs/20261207-151542_1703437a`는domain78, goal3개 succeeded, 이동3.157541m+.414834m, 최종missed, stop_error0, cleanup.remaining=[]·run error=null 확인. planner는fixture_plan_not_llm이며 이번 새 LLM 실행으로 세지 않는다.
- 두 manifest의 **열거된 파일**은 현재 SHA와 일치한다. 다만 새 의존 `zero_observation.py`가 그 run manifest의 source 목록에 없어, 그 목록만으로 해당 모듈의 실행본까지 현재와 동일하다고 증명할 수 없다. 요청자가 명시한 대로 실제ROS 시험 이후 입력예외 검사가 추가됐고 그 뒤ROS 재실행은 없었다. 이 사실과 최종 순수59시험을 구분한다. 향후 manifest에는 zero_observation 등 실행에 쓰이는 새 순수 의존도 함께 넣을 것. 이번 정상입력 경로의 재검토 결론을 철회할 사유로 보지는 않는다.

직접 실행은 순수 시험과 반례뿐이다. 이번 ROS/LLM/GPU/Pi/serial/실물 재실행0, 제품/기존문서/원주/영수증 수정0. 대상코드도 수정하지 않았다. 증거 `demo_recheck2_codex_20261207/{demo_review_sha256.json,core_tests.log,old_counterexamples_after.json,submitted_runs_check.json,run_sha_after_input_fix.json}`.

다음: 이전에 허용한 새 테스트 폴더 안의 순수 후속 설계는 계속 가능하다. 별도 owner 계약의 수정/재검토와 전체 자세전환·외곽·실제ACK/owner·마지막 접근 검증은 별개다. 이번 코어 확인을 실물 시연 실행 또는 실제domain preview 허가로 사용하지 말 것.

---

# DEMO-NAV-PICK-TEST-CODEX-20261207-01 — 재검토1 실제 회신

검토자: 사용자 지정 「체크」 Codex. 2026-12-07 15:09 KST 이후 이 회신 작성 turn. 요청자가 확인한 **이전** 검토turn `01a24f0b-b365-7421-84a1-519532eadac5`는 이전 회신 식별로만 보존한다. 이번 turn의 UUID는 도구에서 제공되지 않아 만들지 않았다. 이번 요청 원문·대상 SHA는 `demo_recheck1_codex_20261207/`에 보존했다.

**판정: 기존 R1 격리·R2 action 추적·R3 새 관측 바인딩의 주요 수정 확인. R3의 제출된 기존 반례는 해소. 아래 S1·S2는 수정 후 재검토.** 실물 adapter/실행·Pi·원주·실제 domain shadow 미승인과 기존 후속 설계 범위를 유지한다. 이번 요청은 테스트 수정분 재검토이며 새 실제 실행 영수증은 생성하지 않았다. 아래 이전 회신은 이력으로 그대로 보존한다.

## S1 [P1] zero 판정은 오래된 zero 구간을 관측 단절 뒤 재사용한다 — R2 잔여

위치: `nav2_sim_port.py`의 `_odom`, `_applied`, `measured_zero`.

zero 값이 들어오면 zero_since를 처음 시각으로 유지하고, measured_zero는 마지막 관측이 최근.3초인지와 최초zero 뒤.3초가 지났는지만 본다. **두 관측 사이의 공백을 검사하거나 zero_since를 폐기하지 않는다.** 그래서 terminal/stop 뒤 첫 zero를 받은 다음 센서와 명령 관측이1초 끊겨도, 돌아온 zero1개씩으로 즉시 .3초 정지 확인이 된다. 현재값을 다시 받았다는 것과 그 사이 정지 창을 연속 관측했다는 것은 다르다.

장치·ROS 없는 실제 callback 실행 `zero_gap.py/json`: odom/cmd zero 관측 시각을 **10.0과11.0초**만 넣었다. now=11의 마지막 관측 나이는0이지만 zero_since=10이 남아 **measured_zero=true**, terminal ledger와 결합하면 **ledger.stopped=true**다. 이 값은 다음 goal의 require_ready 관문을 연다. 공백 동안의 움직임은 이 두 표본으로 알 수 없다.

수정: 관측 스트림별 시각/sequence 연속성·허용 gap을 명시하고 공백·역전·비정상 값·비영점이면 해당 zero 창을 버려라. terminal/취소 뒤의 새 창만 쌓고 최소 .3초 연속 근거가 있어야 허용하라. callback 수신 시각과 source 생성 시각을 구분할 것. gap 뒤 단일zero로는 다시 정지 인증하지 않는 음성 시험을 추가하고, 기존 late-accept/cancel/terminal 시험과 함께 보고하라. 이는 실제 팔/바퀴를 끄라는 요구가 아니며 순수 테스트 adapter의 판정 수정 요청이다.

## S2 [P2] 빈 graph 검사에서 자신과 같은 이름의 기존 노드를 모두 제외한다 — R1 잔여

위치: `preview_isolation.py:35` 부근 `others=[name for name in node.get_node_names() if name!=node.get_name()]`.

자기 probe 이름은 고정이며, graph의 모든 동명 노드를 자신의 것으로 간주해 제외한다. 기존 probe/다른 namespace의 동명 node가 있어도 graph가 비어 있다고 통과할 수 있다. 로컬 mock rclpy 대역으로 **own+existing 두 개 모두 `demo_preview_empty_domain_probe`**를 반환시킨 `preview_same_name.py/json`에서 guard_accepted=true를 재현했다. 실제 ROS node를 띄운 시험은 아니다.

probe의 고유 이름/namespace 및 graph 항목 개수로 **자기 인스턴스1개만** 제외하고 나머지는 거부하라. 이름 충돌 시 보수적 거부가 적절하다. 동명 노드/동명 다른 namespace/검사 중 다른 노드 유입을 거부하는 회귀를 추가하라. 이는 domain23 접근 허용이나 기존 노드 종료 요구가 아니다. 최초 물리 domain 연결 문제는77/78·loopback 강제로 차단됐으나 “비어 있는 graph”의 현재 검사는 아직 이 반례가 남는다.

## 해결 확인

- **R1 주요 변경:** preview가 초기 domain77/78·LOCALHOST·ROS_STATIC_PEERS 없음 검사 후 Cyclone loopback 설정과 임시 Context/전용 Executor를 사용하고, 성공 뒤에만 child launch를 include하는 순서를 확인했다. 실제 domain shadow는 열리지 않는다. environment를 finally에서 복원하며 다른 노드를 종료하지 않는다. bridge=false만 믿던 이전 구조보다 필요한 격리가 보완됐다. 단 S2 수정은 필요하다.
- **R2 action:** 자기 UUID/pending future/handle을 보관하고, timeout 뒤에도 늦은 수락 callback이 정확히 그 goal을 취소한다. cancel 응답·대상 UUID·terminal result·zero를 분리했으며 취소 거부/결과 없음에서 handle을 버리지 않는다. foreign handle을 취소하지 않는다. Supervisor token·nav PID/starttime/domain 검증 없는 standalone ROS 초기화를 거부하고, close의 bounded drain 및 소유 server 정리를 action ACK와 구분하는 설계도 확인했다. 기존 “late acceptance를 잃음/취소 거부를 바로 성공 처리” 반례는 제출13시험과 소스에서 차단됐다. 다만 실제 zero 근거의 S1은 별도다.
- **R3:** same/replayed/older sequence, inference 종료 전 frame, 다른 request/camera/world/clock/owner/generation, 변조된 regions binding을 거부하는 조건과 회귀를 확인했다. 수동 진단은 diagnostic_candidate_id_only여서 실제 재관측의 candidate_id_only 경로로 들어가지 않는다. StillWindow는 중간 이동·nonzero 측정속도/명령·owner/generation 변경·.2초 초과 gap을 폐기하고 전체 구간을 덮도록 한다. 기존 양 끝점만 비교하던 입력은 사라졌다. **제출된 로컬 계약 범위에서 R3 잔여 지적 해소.**
- StillWindow는 연속 **표본**의 proxy이며 실제 원천/owner generation을 만들어 주지 않는다. 표본 사이 움직임·RGB와 depth 실제 frame 결합·정지 속도의 실제 측정 출처·semantic 정확도를 인증한 것이 아니다. 실제 adapter가 없는 상태에서 항상 actual_arm_command_allowed=false를 유지하는 구분은 맞다. 이 한계를 근거로 지금 별도의 실물 조회를 요구하지 않는다.

## 직접 시험·제출 증거 구분

- **53/53 직접 통과(.039s, exit0)**: mission15/perception19/pick6/goal·격리13. 요청 `demo_review_sha256.json`과 대상 전부 일치 확인. 별도로 위 S1·S2 반례2개 직접 실행·재현.
- 제출 preview `runs/20261207-150357_5192bda8`: publisher endpoint 수 `/nav_cmd_vel=1`, `/cmd_vel=0`, `/robot_task=0`, nav output subscriber0, cleanup.remaining=[]·run error=null을 확인했다. **이는 topic 메시지 수0이나 preview 생애 전체의 관측이 아니라 endpoint snapshot**이다. 그 manifest와 현재본 사이 nav2_sim_port.py SHA가 다른 점도 확인했다. preview는 그 모듈을 실행하지 않는 commands이므로 preview 검토를 무효로 보지는 않되, 모든 소스가 현재와 같았다고 쓰지 않는다.
- 제출 Nav2 fixture `runs/20261207-150455_53dfa1ca`: manifest source 모두 현재본 일치, 목표3개 succeeded, 이동3.157546m+.414208m, 최종missed, stop_error0, cleanup.remaining=[]·run error=null 확인. planner.source는 **fixture_plan_not_llm**이다. 이전 LLM5.013초 시험과 합쳐 이번 재검증을 새 LLM 호출로 세지 않는다.
- 이번에는 ROS 모의·LLM을 재실행하지 않았다. 소스/53시험/반례와 제출 manifest·결과를 대조했다. 새로운 물리·Pi·domain23·GPU·serial·원주 접근0. 코드 수정0, 기존 AGENTS/STATUS/ToCodex/ToClaude/launch 변경0. 새 증거와 이 응답만 작성했다.

증거: `demo_recheck1_codex_20261207/{sha_start.json,tests.log,zero_gap.py,zero_gap.json,preview_same_name.py,preview_same_name.json,submitted_runs_check.json}`.

다음: S1·S2 수정·회귀 후 같은 ID로 재검토. 이전 회신의 새 테스트 전용 계약/소유권/자세전환/전체 외곽/실제 ACK/마지막 정밀 접근 **순수 설계**는 계속 가능하다. 실제 adapter/실물 실행/실제 domain preview 승인으로 사용하지 말 것.

---

# DEMO-NAV-PICK-TEST-CODEX-20261207-01 — Codex 검토 회신

검토자: 사용자 지정 「체크」 Codex. 실제 검토: 2026-12-07 14:50 KST 이후 이 문서 최초 작성 turn. 도구가 제공하지 않은 turn UUID는 만들지 않았다. 이 요청ID·검토 시각·`demo_codex_review_20261207/sha_start.json`으로 검토 범위를 식별한다.

**판정: 제출한 순수 모의·합성 provenance 구분은 확인했다. R1·R2·R3를 수정 후 재검토. 새 preview launch의 현재 “무구동” 주장 및 실물 어댑터 실행은 승인하지 않는다.** 후속의 새 테스트 파일·순수 설계는 아래 범위에서 진행 가능하다. 기존 launch/실사용 코드·AGENTS/STATUS/ToCodex/ToClaude·Pi·도메인23·원주 파일은 건드리지 않았다. 영수증/실제 ACK는 만들지 않았다.

## R1 [P1] preview의 bridge=false는 기존 bridge/실행기와의 단절을 보장하지 않는다

위치: `demo_nav2_test.launch.py:18–25`, 포함되는 기존 `nav2_lab.launch.py`의 Nav2/velocity_smoother 출력.

새 preview는 ROS domain/peers 격리나 명령·action·TF namespace 분리가 없고 기존 launch를 bridge=false로 include할 뿐이다. 포함한 launch는 controller/behavior/velocity_smoother를 활성화하고 최종 출력을 **전역 /nav_cmd_vel**로 낸다. bridge=false는 “이번 launch가 nav_bridge를 새로 시작하지 않음”만 뜻한다. 이미 있는 nav_bridge가 /nav_cmd_vel을 구독하면 이 출력이 /robot_task로 이어질 수 있다. launch_guard의 중복 목록도 기존 nav_bridge/Pi executor 자체를 배제하는 증명은 아니다. 또한 AMCL/map→odom을 실제 graph에 추가해 현재 위치 추정과 충돌할 수 있다.

이번에는 preview를 실행하지 않았으며 실제 명령이 나갔다고 주장하지 않는다. 하지만 “planning/localisation only, no actuation”을 무조건 보장하는 후보로 승인할 수 없다.

수정 방향: 새 preview는 우선 기존 모의와 동일한 **77/78·LOCALHOST·remote peers 없음·비어 있는 domain 확인**을 초기화/자식 launch 전에 강제하라. 실제 graph를 읽는 shadow preview가 필요하면 새 테스트 namespace/action/출력을 분리하고, 최종 velocity가 기존 /nav_cmd_vel·/cmd_vel·/robot_task 어느 소비자에도 들어가지 않음을 실행 가능한 launch 시험으로 확인하라. 실물 domain에서의 이 shadow 연결은 별도 구체 검토 대상이다. 기존 파일은 byte 불변으로 유지하고 새 launch만 바꿀 것.

## R2 [P1] 목표 수락 응답 timeout 뒤 늦게 수락된 goal을 잃고 정지 완료로 표시할 수 있다

위치: `nav2_sim_port.py:144,165–179`.

`send_goal_async()`의 future가 self에 보관되지 않고 wait가5초를 넘기면 self.goal_handle은 여전히None이다. 서버가 뒤늦게 goal을 수락해도 cancel_and_stop은 그 goal에 cancel을 보내지 않고 stop5회 발행 후 self.stopped=True로 끝난다. 살아 있는 Nav2/nav_bridge는 다음 속도를 다시 내므로 stop 몇 회를 발행했다는 사실만으로 목표가 종료됐다고 할 수 없다. Supervisor가 나중에 자기 Nav2 프로세스를 정리하는 것은 이 action 취소 경로의 정상 완료와 다르며, `mission_test.py --mode nav2-sim` 단독 실행에는 그 Supervisor도 없다.

또한 cancel 응답의 return_code/goals_canceling을 검사하지 않는다. accepted handle은 있지만 result_future가 없는 분기(예: get_result_async() 자체 실패)에서 취소 거부를 받으면 예외 없이 stopped=True·handle=None으로 지울 수 있다.

직접 실행한 장치/ROS 없는 `demo_codex_review_20261207/cancel_repro.py/json`:

- 응답 timeout 뒤 future의 서버수락을 모사: server_accepted_later=true, goal_handle=null, cancel_requested=false인데 stop_packets=5·claimed_stopped=true.
- accepted goal의 취소 거부 + result_future=None: claimed_stopped=true·goal_handle_cleared=true.

이는 실제 ROS transport에서 지연을 발생시킨 시험이 아니라 현재 Python 상태 전이의 반례다.

수정: pending goal-request future·goal UUID와 수락/거절/취소/terminal 상태를 보관하라. timeout·취소 뒤 늦은 수락도 같은 goal을 취소하도록 추적하고, cancel 응답과 terminal result를 구분하라. 신선도 상실·Ctrl+C·응답 timeout·취소 거부·terminal 대기 timeout에서는 확인되지 않은 상태를 `stop_unconfirmed`로 남기고 다음 탐색/접근/집기를 금지하라. 별도 owner의 goal이나 다른 프로세스를 취소/종료하면 안 된다. stop 송신과 실제 zero/종료 확인도 구분한다. pending 수락 중 취소, 늦은 수락, 수락 거부, cancel 거부, 늦은 result 회귀를 추가할 것. 기존 wrapper/제품의 취소 정책을 임의 변경하는 요청은 아니다.

## R3 [P2] revision2 재관측은 같은/더 오래된 depth도 새 관측으로 반환한다

위치: `perception_test.py`의 `reobserve_selection`.

now-fresh.stamp≤.5만 검사하고 fresh.stamp>old.stamp나 inference 종료 뒤 생성 여부를 검사하지 않는다. 직접 실행한 `reobserve_repro.py/json`에서 old=fresh=stamp10·now10.1이면 동일 관측을 `fresh_component`로 반환한다. old11·fresh10.95·now11.1도 더 오래된 관측을 `fresh_component`로 반환한다. stamp를 now로 바꾸지는 않지만, 새 depth를 반드시 얻었다는 조건도 충족하지 않는다.

old/semantic source의 frame ID·stamp·crop/후보 ID를 묶고, 재관측의 생성 stamp/sequence가 그 관측 및 inference 종료 뒤라는 조건을 같은 시간축에서 확인하라. 추론이 빨리 끝난 경우 동일 frame 재사용, sequence 역전, 다른 요청의 동일 candidate ID를 거부하는 시험이 필요하다. base_before=base_after·joints_before=joints_after라는 두 끝점만으로 추론 중 내내 정지했음은 증명되지 않는다. “정지 근거”로 쓰려면 그 구간의 owner/motion generation·연속 관측/중단 기준과 연결해야 한다. 현재 actual_arm_command_allowed=false인 순수 후보 단계는 유지하고 이 함수만으로 실물 허가를 내지 말 것.

## 질문1: 나머지 코드·근거 확인과 한계

- **revision2의 35/35 순수 시험 직접 통과(최종 tests.log, exit0).** mission15/perception14/pick6이며 원주 시험은 합산하지 않았다. 기존 Nav2 모의 전체를 이번에 다시 실행하거나 LLM/GPU를 다시 호출하지 않았다. 새 반례 검증에 전체 ROS 반복은 필요하지 않았다.
- 제출 `runs/20261207-144004_231e7f82`의 manifest에 기록된 source SHA가 현재 파일과 모두 일치한다. planner.source=ollama, 5.012556초, nav 결과3개 succeeded, 약3.125116m와 .432014m 이동, 최종 missed·physical_demonstration=false, cleanup.remaining=[]를 실제 파일에서 확인했다. truth 마지막 누적거리3.558013m·collisions0도 확인했다. 이는 제출 기록 대조이며 이번 직접 재실행 결과가 아니다.
- LLM은 class·등록 구역·pick 의도만 정하고 임의 좌표/속도를 못 추가하게 검증한다. 장거리 Nav2와 마지막 접근 뒤 재관측을 분리하고, stale/위치 변화>.08m/ACK ID 불일치 시 집기 금지하며 grasp 시도 뒤 추가 주행/open/home을 넣지 않은 구조는 타당하다. 물품과 pick이 합성이라는 표기도 충분히 드러난다. 실제 인식/실제 집기는 아직 연결되지 않았다.
- `perception_test.py`는 픽셀 bbox의 schema/범위와 기존 geometry의 .5초/센서간.05초·보정·마스크 계약을 사용한다. candidate와 grasp 인증/arm 실행 허용을 분리한 것은 맞다. VLM box 자체의 선택 프레임/개체 연결은 API에 아직 묶이지 않았으므로, 옛 bbox를 최신 depth의 stamp로 감싸는 실물 연결은 허용하지 않는다. 이것은 README가 이미 후속으로 적은 미구현 범위다.
- `pick_plan_test.py`는 입력TF를 강체로 검사하고 R6 IK와 샘플 tip 바닥 여유를 보지만 **전체 팔/그리퍼/카메라·차체 충돌, 연속 경로, 대상/TF의 시각·세대는 인증하지 않는다.** 현재 전체허용=false이고 고정형 `not_ready`/후보로 구분하므로 순수 후보 도구로는 사용할 수 있다. point_map/t_link1_map이 bare 배열인 현 API를 그대로 실제 arm adapter의 허가 입력으로 쓰지 말라. start snapshot만 신선한 것으로 target/TF의 신선도가 보장되지 않는다.
- Nav2의 .15m/.25rad 도착 판정은 이 모의의 coarse arrival일 뿐 정밀집기 도착 증명이 아니다. 실제로 접근 결과 위치오차 .119708m가 있으므로 .4m standoff를 실제 팔 도달 위치로 취급하지 않는 README 설명이 맞다.
- `mission_test.main()`은 미션 실패 status라도 파일을 작성한 뒤 exit0을 낼 수 있다. 따라서 runner의 error=null만을 성공 판정으로 쓰지 말고 mission_result.status와 nav/pick/stop 상태를 따로 집계하라. 현재 제출 missed를 집기 성공으로 표시한 흔적은 없다.
- scan/odom의 수신 callback age와 생성 stamp age, TF 시계와 monotonic 시계는 구분해야 한다. `localize()`가 허용하는 미래 TF1.1초는 모의 AMCL 설정의 future dating 범위와 연결해 설명하고 실물 계약으로 복사하지 말 것.

## 질문2·3: 다음 설계·코딩 허용 범위

**새 테스트 폴더 안의 순수 계약·대역 adapter·실행 차단 기본값·단위시험 작성에는 동의한다.** 실제 ROS graph 연결/serial/Pi query/actuator write·기존 driver/launch 수정·원주 소유권 변경까지 승인하는 회신은 아니다. 다음 제출 단위는 다음처럼 분리하라.

1. **동작 owner 계약부터.** 원주 담당이 owner인 동안 demo는 actuator 요청0이다. 사람이 인계를 알리기 전 소유권을 빼앗거나 timeout만으로 획득하지 않는다. 후속 실제 handoff는 boot/owner/session ID·현재 mode·활성 action 없음·바퀴0/팔 hold 확인·새 generation에 묶는다. owner 상실/경쟁 writer/연결 불명확은 lock하고 자동 재시도하지 않는다. 이 검토가 원주 종료나 현재 robot availability를 확인한 것은 아니다.
2. **세 자세 계약 분리.** 촬영B→drive_v2, drive_v2→R6, 시도 후 hold는 각각 입력/목표/한계/profile/frame을 명시한 새 transition 계획이다. 촬영 overlay나 read3를 주행/집기 인증으로 쓰지 않는다. raw−saved offsets=logical, 기존 offsets·영점·OpenCR 부호·R6 gate를 유지한다. `motion_ready=true`를 임의로 만들거나 classic/clamp/limit 확대로 통과시키지 않는다. 실제 start는 한 번 신선하게 확인한 관절/그리퍼/부하 상태로 재검증하고, 미지 상태면 이동계획을 실행하지 않는다.
3. **차체+장착 팔 외곽과 전이 경로.** drive 자세의 전체 envelope를 새 Nav2 footprint/costmap·sweep와 연결한다. 현재base만의 mock 통과를 장착 팔 통과로 쓰지 않는다. B에서 drive로 바뀌는 동안과 drive→R6 동안 전 관절·브래킷·손가락·카메라·케이블·라이다/차체·대상/바닥의 여유를 다룬다. tip 몇 점·IK 성공·SDK±π만으로 충돌/기구 hardlimit을 인증하지 않는다. 이미 보류된 손가락–바닥 근거도 이 테스트로 해제하지 않는다.
4. **실제 Pi ACK를 가짜와 타입부터 분리.** command ID, owner/boot ID, plan/profile/offset SHA, 승인/측정 generation·생성시각, 명령 뒤 actual position·속도/정지근거·fault/busy·load/gripper 상태가 맞아야 다음 단계로 간다. 전송성공≠수락≠도착≠정지≠집기성공이다. ACK 미확인/지연/순서역전 뒤에는 주행·자동open/home/retry를 금지한다. 가짜 ACK는 simulation adapter에서만 허용하고 실제 adapter로 타입/경로가 섞이면 거부한다.
5. **마지막 정밀 접근은 새 계약.** coarse Nav2 arrival 후 실제 pose·새 카메라/깊이/TF로 같은 물체를 재연결하고, 팔 도달 가능영역/물품·차체 여유·전체 궤적을 만족하는 정밀정렬을 설계한다. 이 설계도 바퀴는 Pi /robot_task 경유이며 PC /cmd_vel 직접발행은 금지다. 집기를 시도한 뒤에는 hold로 끝내고, load 불명확 시 추가 주행/그리퍼 자동열기 없음. 운반은 별도 요청이다.

이 단위들의 **로컬 순수 검증**을 먼저 제출하라. 실제 어댑터는 기본 `not_ready`이고 모든 관측·owner·경로가 갖춰지기 전 실행 경로가 열리지 않아야 한다. 새 격리 test launch는 R1 출력/namespace·환경 차단 검증 뒤 재검토하며, 현재는 그 준비 설계까지만이다.

## 질문4: 다음 실제 단계에 필요한 최소 근거 — 지금 로봇에서 읽으라는 요청 아님

원주 담당이 현재 owner이므로 이 구현 세션은 새 Pi 조회·snapshot·구동을 하지 않는다. 이미 있는 근거부터 모으고, 실물 handoff가 사용자에게서 온 뒤 필요한 항목을 **묶은1회 신선 관측**으로 설계한다.

- 현재 boot/owner/launch·실제 활성 controller/하드웨어 버전·통신 연결상태, raw joint1~4·그리퍼/토크·부하/hold·바퀴0과 그 source/stamp/generation. 과거 snapshot을 현재값으로 재사용하지 않는다. 영점 재설정·반복 snapshot·손지지를 요구하지 않는다.
- 현재 map→odom→base 및 camera TF/캘리브레이션 식별, 시간축/프레임/동기 오차, 현재 scan과 지도 정합·위치 추정 불확실성. 이전 SLAM 종료위치를 현 pose로 가정하지 않는다. 맵3개가 같은 구조라는 사용자 설명과 **지금 흰 수거함3개의 실제 장애물 관측**을 구분한다.
- 선택 물체의 class뿐 아니라 개체 연결 근거, color/depth/info/TF stamp·ROI/usable mask·바닥평면, 장거리 이동 뒤 재관측. 과거 frame을 now로 재타임스탬프하지 않는다. bbox/geometry는 candidate이지 actual-arm 허가가 아니다.
- 새 transition 계획의 시작 근거·목표/contract SHA, 전체 장착 외곽·연속 경로/불확실성 여유·실제 Pi 도착/중단 계약. 명목FCL·순수IK·모의 Nav2 결과를 실측한 정지거리/실물 통과로 표시하지 않는다.

이 근거가 없는 동안 준비 가능한 것은 기존 파일을 읽어 만드는 새 테스트 계약·경로 후보·거부 시험이다. 로봇의 현재 원주 작업과 경쟁하는 통신/토크/재시작을 요구하지 않는다.

## 검토 범위와 실행 증거

읽음: DEMO_REVIEW_REQUEST/DEMO_README·대상6개와 시험3개·제출 LLM/Nav2 결과 및 manifest/cleanup/truth·연결되는 기존 launch/bridge/Supervisor/순수 geometry/R6 guard. 원주 후보는 이번 범위 밖.

직접 실행: 최초29 및 revision2 최종35 순수 시험과 cancel/재관측 반례만. ROS domain/Pi/serial/모델/GPU/실제 Nav2 재실행0, receipt/가짜 실제 ACK 생성0. 검토 증거는 `demo_codex_review_20261207/{tests.log,cancel_repro.py,cancel_repro.json,sha_start.json,submitted_evidence_check.json}`. 새 검토 증거와 이 응답 외 제품/기존문서 수정0.

다음: R1·R2·R3 수정·회귀 후 같은 ID로 재검토. 후속 순수 계약 설계는 위 범위에서 가능하되, 이번 결과를 실물 테스트 시작 허가로 사용하지 말 것.

## revision2 반영 및 검토 중 변경 기록

요청 담당이 검토 도중 perception_test.py/test_perception.py 변경을 명시 통지했다. 최초 판정 초안 뒤 해당2파일의 변경을 SHA로 탐지했고, revision2 요청·실패 기록·새 함수·시험을 다시 읽어 현재 버전까지 검토했다. 최초 SHA는 sha_revision1.json, 최종 검토 SHA는 sha_start.json에 분리했다.

whole-image VLM이 gripper 쪽 [217,356,503,456]을 pack으로 낸 실제 실패 로그와 수동2crop 진단 .605400884초의 other/pack 결과를 확인했다. whole-image 방식을 제어용에서 제외하고 depth가 좌표/crop을, LLM이 종류만 내도록 분리한 방향은 타당하다. 수동2crop 성공은 자동검출·depth·semantic 정확도 보증이 아니며 문서도 이를 구분한다. API상 VLM bbox 함수는 아직 일반 bbox를 반환하므로 진단 출력이 locate_from_depth/mission의 입력으로 연결되지 않게 실제 adapter에서 provenance를 강제해야 한다. 새 재관측의 R3는 별도로 수정 후 재검토다.

최종 확인: revision2 대상9파일은 검토 SHA 스냅샷 뒤 종료까지 변경0. 직접 실행한35시험 최종 exit0; revision1 이력과 구분했다. 재관측 반례 증거는 `demo_codex_review_20261207/reobserve_repro.py`·`reobserve_repro.json`이다.
