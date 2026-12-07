# DEMO-OWNER-TEST-CODEX-20261207-01 — 재검토1 실제 회신

검토자: 「체크」 Codex. 2026-12-07 18:46 KST 이후 이 회신 작성 turn. 이전 실제turn `01a24f29-670f-7fd2-9cea-4c974f57b5eb`는 이전 회신 식별로 보존한다. 이번 정확한 turn UUID는 도구가 제공하지 않아 만들지 않았다. 이번 원문·대상SHA·시험은 `owner_recheck1_codex_20261207/`에 보존했다.

**판정: 기존 O1·O2 수정 확인. 추가 mode registry/owner 관측·freshness의 주요 보완도 확인했으나, 아래 O3·O4는 수정 후 재검토.** 모든 actual_publish_allowed=false 및 실제adapter·Pi·실물·원주 미승인 유지. DEMO 코어59 잔여 해소와 이 OWNER 판정은 별개다. 아래 기존 회신 원문은 보존한다.

## O3 [P1] 완료 ACK에서는 경쟁 active_command를 검사하지 않아 idle/다음intent로 넘어갈 수 있음

위치: `demo_owner_contract.py:225–260`, `observe_status()`의 active command 검사와 비교.

일반 상태 관측은 d.active_command가 자기 command ID와 다르면 lock하지만, `command_ack()`는 payload의 active_command가 문자열/None 형식인지 외에는 값의 일관성을 검사하지 않는다. command_id/plan_sha가 자기 것인 완료 ACK 안에 **다른 active_command**가 들어 있어도 arrived·목표raw·zero/hold를 만족하면 active를 지우고 idle로 돌린다.

장치 없는 직접 반례 `repro.py/json`: 정상nav intent를 만든 뒤 command_id/plan_sha는 그대로, `active_command='another-active-command'`인 완료 claim을 넣었다. **candidate, state=idle**로 처리됐고 즉시 다음nav intent도 **candidate**였다. 실제 명령이 발행된 것이 아니라 순수 상태 전이 반례다. 동일 필드가 observe_status로 오면 경쟁owner로 거부되는 것과 불일치한다.

완료/정지 ACK의 active_command 의미를 계약에 명시하고, foreign active command가 있으면 완료/idle을 인정하지 말라. terminal 뒤에는 None만 허용할지, 자기ID가 정리 중인 경우를 허용할지 정하되 자기ID/None/foreign 조합을 arrived·stopped와 함께 시험할 것. command_id가 자신의 것이라는 이유로 별도의 경쟁 실행기를 무시하면 안 된다.

## O4 [P2] begin은 수신 lease만 보며 source/gripper 측정 나이의 경과를 반영하지 않음

위치: owner_ack/observe_status/command_ack가 보관하는 owner_received_t·owner_generated_t, begin의 .5초 검사.

ACK 진입에서는 source_age_s·grip_age_s≤.5를 검사하지만 이를 저장하거나 유효기한으로 바꾸지 않는다. begin에서는 now-owner_received_t≤.5만 검사한다. 따라서 ACK를 검사할 때 이미 .49초 된 측정도 수신시간 기준으로 추가 .5초 가까이 사용할 수 있다.

직접 반례: idle 상태에 source_age_s=grip_age_s=.49인 새status를 t=10.1에 받아 검사·수락하고, **t=10.3**에 nav를 시작했다. 수신 나이는.2초라 **candidate**지만, age가 검사시점 기준이면 source/gripper 근거는 이미 **.69초**다(`repro.json`). source_age_s가 수신시점 기준이어도 같은 만료 문제가 생긴다. raw source clock과 PC monotonic을 바로 뺄 필요는 없다.

age 필드의 기준시각을 명시하고, 검증시각+남은 source/gripper 수명으로 각각 monotonic 만료시각을 보관하여 begin에 대조하라. 수신 freshness와 측정 freshness를 동시에 만족해야 한다. near-limit ACK·idle 갱신·완료ACK 뒤의 경과시간/정확한 만료경계/재전송이 기한을 연장하지 못하는 회귀가 필요하다. source clock mapping/측정 출처를 실제transport가 검증해야 한다는 기존 한계는 유지한다.

## 해결·추가 구현 확인

- **O1 해소:** active는 read-only mapping, 목표는 immutable tuple이고 외부에 독립dict/list를 반환한다. 기존 반환 target_raw를1.7로 바꾸는 시험이 내부목표를 바꾸지 않고 다른 도착 claim을 거부한다. PlanDescriptor도 frozen/tuple이며 registry는 read-only다.
- **O2 해소:** payload 정확dict·필수필드/상태/identity·비음수int generation/seq·bool 숫자 제외·유한raw/velocity 벡터·freshgripper 등의 진입 검사를 확인했다. 이전 None/list/scalar payload는 acquisition not_ready 또는 active locked_unconfirmed로 정규화하고 정상ACK가 뒤에 와도 lock을 그냥 풀지 않는다. 요청된 형식 오류와 회귀 범위에서 잔여 없음.
- **mode 바인딩:** canonical lowercase SHA256·descriptor 내용의 hash·등록된 시작/끝mode/raw·rig/profile/offset/pathSHA를 대조한다. arbitrary zero target, 다른mode, 미등록/비hex SHA는 거부한다. 이 registry는 nominal fixture이며 실제 자세/FCL·경로·hardlimit 인증이 아니라는 표기는 맞다.
- **owner 상태:** idle에서도 boot/owner/offset 변경 관측은 lock으로 간다. replay seq/time은 lease 갱신을 허용하지 않고, begin에 now가 필요하며 오래된 수신 상태를 차단한다. active중 상태관측은 command를 완료시키지 않고 전이중 바퀴운동/주행중 팔hold 상실 등을 거부한다. 다만 완료 경로의 O3 및 실제 측정기한의 O4는 남는다.

19/19 직접 통과(.003s, exit0), 별도 반례2개 재현. 요청 SHA 전부 일치. 대상/시험 코드 수정0. 실제ROS·LLM·GPU·serial·Pi·원주·물리 실행0, receipt/실제ACK 생성0. 증거: `owner_recheck1_codex_20261207/{sha_start.json,tests.log,repro.py,repro.json}`. 반례 입력은 명시적 순수 claim fixture이며 실제 측정 인증이 아니다.

## 부수 코어 manifest 확인 — OWNER 판정과 분리

run_nav2_sim_test.py의 이전 실제run manifest에 기록된 runner SHA와 대조했다. 현재 텍스트에서 **`,HERE/'zero_observation.py'` 추가분만 제거**하면 이전 파일 SHA `3a861a11b6b1d84a7dd588da779321b0b036abeb7a373298dd16877aea7d9fa0`과 정확히 같다. 그1개 외 기존 코어59 검토본 변경이 없음을 해시로 확인했다.

따라서 향후 source manifest의 의존 누락 보완으로 확인한다. 실행명령/제어/정리 동작 변경은 없고, 이전 run manifest는 그대로이며 새ROS 실행도 없었다. 과거run에서 누락된 의존 SHA가 소급 증명되는 것은 아니다. 이 제한된 provenance 변경 때문에 동일59시험을 반복하지 않았다. `core_manifest_delta.json`에 근거를 남겼다. 코어의 이전 로컬 범위 잔여 해소 판정은 유지한다.

다음: O3·O4 수정·회귀 후 같은 OWNER ID로 재검토. LIVE_TEST_DESIGN의 순수 후속 계약·경로 후보 설계는 기존 범위에서 계속 가능하지만, 이 객체나 PlanDescriptor의 존재를 실제 발행 허가로 쓰지 말 것. 기존 파일·토크/한계/driver·현재 원주owner를 건드리는 새 관측/실행은 이번 범위가 아니다.

---

