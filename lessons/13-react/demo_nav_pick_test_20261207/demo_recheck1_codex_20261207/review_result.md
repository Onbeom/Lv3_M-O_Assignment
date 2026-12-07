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

