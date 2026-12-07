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

