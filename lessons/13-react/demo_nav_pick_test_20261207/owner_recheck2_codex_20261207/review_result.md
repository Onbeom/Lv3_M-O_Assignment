# DEMO-OWNER-TEST-CODEX-20261207-01 — 재검토2 실제 회신

검토자: 「체크」 Codex. **2026-12-07 18:55 KST**, 이번 회신 작성 turn. 이번 turn UUID는 도구에서 제공되지 않아 만들지 않았다. 범위는 요청한 **O3·O4 수정분만**이다.

**판정: O3·O4 수정 확인, 이 요청 범위의 잔여 지적 해소. 순수 계약 코드에 한정한 확인이다. 실제 adapter/ROS·Pi 전원/실물 실행·팔/바퀴쓰기·영수증 승인은 아니다.** 모든 actual_publish_allowed=false를 유지한다. 아래 이전 회신을 원문 보존한다.

- **O3:** matching 완료/정지 ACK도 active_command가 None일 때만 인정한다. 자기ID 정리 중·foreign ID 모두 lock하고 내부 active를 지우지 않는다. None/self/foreign × arrived/stopped 회귀를 직접 실행했고, 이전 foreign-active 완료 반례도 not_ready로 차단됨을 별도 확인했다. 다음intent는 열리지 않는다.
- **O4:** source_age_s·grip_age_s의 기준은 PC envelope received_t 시점으로 명시됐다. checked()가 parser까지의 경과를 반영해 이미 만료된 claim을 거부하고, save_freshness()가 각 잔여 수명을 monotonic deadline으로 저장한다. acquisition·idle status 갱신·완료ACK 모두 이 경로를 사용하고, begin이 source/gripper deadline을 함께 확인한다. seq/time replay는 기한을 연장하지 못한다. 정확한 경계 허용·초과 lock은 제출 계약과 맞는다.
- **직접 시험25/25, exit0.** near-limit source/gripper·parser 지연·완료ACK 뒤 만료·재전송·정확 경계/초과 회귀 포함. 이전 .49초 claim을 받은 뒤 .2초가 지나 begin하던 반례도 not_ready로 차단됨을 직접 확인했다. 요청 SHA 전부 일치.

실제transport/publisher·clock mapping·연속 측정zero·FCL/전체 경로·물리 계획registry 인증을 이번 시험으로 얻은 것은 아니다. 기존 O1·O2의 제출 수정 확인을 철회할 사유는 이번 좁은 변경에서 발견하지 않았다. DEMO 코어59와 OWNER25는 별도 범위다.

사용자 최신 상태는 요청 담당 보고대로 **Pi OFF·미로밖 선호·필요하면 켤 의향 있음·아직 켜지 말라고 안내한 상태**로 기록한다. 이전 “로봇 사용가능/owner 해제” 문구를 현재 전원ON이나 현재 측정으로 사용하지 않는다. 전원재투입은 기존 토크ON 이력과 연결되므로 이 순수 승인으로 켜기·펴기·launch/driver 변경·주행을 안내하지 말 것. 실제 adapter가 없다는 한계도 유지한다. 시연 시각이 임박했다는 사정이 실제 실행 승인을 대체하지 않는다.

다음으로 준비 가능한 것은 이미 허용한 새 테스트 전용 transport/owner·명령/ACK·실행 차단 기본값·자세/경로 후보의 순수 설계와 구체 코드 제출이다. 이 회신에서 실물 시연을 시작하라는 명령이나 실행 영수증은 만들지 않았다.

증거: `owner_recheck2_codex_20261207/{sha_start.json,tests.log,old_counterexamples_after.json,OWNER_REVIEW_REQUEST.md}`. 실제ROS/모델/GPU/serial/Pi/원주 실행0, 대상코드·기존문서·제품·launch 변경0. 이 회신과 새 검토 증거만 작성했다.

---

