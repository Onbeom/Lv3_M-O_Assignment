# 재검토2 — O3/O4 수정, 순수 계약25시험

O3: arrived/stopped 완료 claim은 active_command=None일 때만 인정한다. 자기ID 정리 중/foreign ID는 둘 다 lock, active를 지우지 않고 다음intent를 차단한다. None/self/foreign × arrived/stopped 회귀 포함.
O4: source_age_s/grip_age_s는 PC envelope received_t 시점의 나이로 명시했다. parser 지연과 begin까지 경과시간을 각각 source_deadline/gripper_deadline에 반영한다. 정확 경계는 허용, 초과는 lock. replay는 기한을 연장하지 못한다. near-limit source/gripper, parser지연, 완료ACK뒤 경과, idle재전송 회귀 포함.

owner_recheck2_tests.log 25/25 통과. owner_review_sha256.json 갱신. 실제 adapter/ROS/구동/Pi/영수증 없음. 모든 actual_publish_allowed=false 유지. O3/O4 잔여만 검토 부탁한다. 기존회신은 OWNER_REVIEW_RESPONSE.md 보존하며 맨 위에 새 결과를 추가해달라.

사용자 최신: Pi 꺼져 있음, 미로 밖 사용 선호, 켜 달라면 켜겠다고 함. 아직 전원 켜기/실제구동 지시하지 않았다. 약19:08 시연 예정. 기존 원주사용중 전제는 종료. 별도실물adapter 없음 사실을 사용자에게 알렸고, 전원재투입 토크ON 이력 때문에 아직 꺼두라 했다. 이 순수수정 승인으로 실물승인을 추정하지 않는다.

--- 이전 요청 ---

# DEMO-OWNER-TEST-CODEX-20261207-01 — 후속 순수 소유권·ACK 계약 검토

## 재검토1 — O1·O2 및 mode/owner freshness 순수 계약 보완

최초검토의실제turn은app wait_threads에서 `01a24f29-670f-7fd2-9cea-4c974f57b5eb`로확인했다. 기존회신은OWNER_REVIEW_RESPONSE.md에보존하며새판정을추정하지않는다.

- O1: 내부active는read-only mapping, 목표는tuple. 외부intent는독립dict+독립list로직렬화한다. 반환target_raw를1.7로바꿔도내부목표/planbinding이바뀌지않고다른측정claim은거부한다. SHA는canonical lowercase hex64만허용하고PlanDescriptor의canonical 내용(kind/start/end mode/raw/profile/offset/pathSHA)로plan_sha를계산한다. descriptor는frozen+tuple끝점이며registry도readonly다.
- O2: 파서진입에서payload정확dict·필수키·상태형식·문자열identity·비음수int generation/sequence·finite 숫자·raw/velocity4벡터·fresh gripper를검사한다. None/list/scalar/bool·누락·bool숫자혼입은acquisition not_ready/active locked_unconfirmed로정규화한다. 한 번lock한command는나중정상ACK가와도다시진행하지않는다.
- mode: 등록Pose/PlanDescriptor의시작/끝계약·raw·profile/offset/pathSHA와매칭한계획만intent로받는다. arbitrary [0,0,0,0]이나미등록hash·맞지않는mode/raw로drive표지를획득할수없다. registry자체의실물/FCL인증을만든것은아니며테스트fixture의nominal registry다.
- owner: idle에서도owner_ack가새status를관측해boot/owner/offset변경을즉시lock한다. statusseq/time재전송은lease를갱신하지않는다. begin은now가필수이며마지막owner관측.5초이내·현재계약일치여야한다. active중의동일owner/generation상태관측은현재command를완료시키지않으며경쟁command·부하변경·주행중팔hold상실은lock한다. 실제transport/clock/publisher검증은여전히없고모든결과actual_publish_allowed=false.

현재owner **19/19**(`owner_recheck_tests.log`),hash owner_review_sha256.json. 이전12는이력이다. 별도코어59잔여해소는DEMO_REVIEW_RESPONSE.md에서확인했으며scope를합치지않는다. 재검토부탁한다. 실제adapter/Pi/원주/domain23/영수증/기존파일변경없음.

부수provenance수정: 코어재검토2의향후manifest권고에따라run_nav2_sim_test.py의source목록에zero_observation.py **1개추가만**했다. 동작/명령경로변경없고ROS재실행없음. 이1줄도확인해달라. 예전run manifest는원문그대로두었다.

기존DEMO검토가허용한“새테스트폴더안순수계약·대역adapter·실행차단기본값”으로작성했다. 실제adapter·Pi·domain23·SDK·구동은없다. 원주owner를건드리지않았다.

대상: demo_owner_contract.py / test_demo_owner_contract.py / owner_tests.log 및 LIVE_TEST_DESIGN.md. 기존프로덕션/launch/영점/limits/설정문서는수정하지않는다. **별도12시험통과**이며기존DEMO코어58과분리한다.

구현: 사람인계없음→실측owneridle/zero/hold/emptyACK대기→logical계약intent→command측정ACK/취소대기→모드변경/terminalhold. SimAck와MeasuredAck파서를정확타입으로분리, boot/owner/session/generation/profile/offset/status_seq·수신나이/sourceage·rawframe/실측관절/velocity·그리퍼최신성·명령뒤측정을검사한다. 늦은이전command/재전송seq는현재command를완료시키지않는다. owner/boot/offset변경·미확인은lock하고자동재시도하지않는다. pose불명captureB에서nav/pick금지, 전이에는명시rawtarget필요, 실제관절이목표와.01rad안이어야logical도착으로본다. 취소후전이중간pose는목적지로가정하지않는다. 집기후held/missed/unknown모두hold종료이며추가nav/open금지.

**의도적한계**: MeasuredAck는미래실제transport가검증해야할주장데이터일뿐,dataclass만으로Pi실측/인증을증명하지않는다. wholepath/자세FCL·정지거리·전원/토크·실제ROS publisher신원/시간축매핑·실제그리퍼집기성공을검증한코드가아니다. 모든결과는항상actual_publish_allowed=false이며하드웨어를열지않는다. 본계약을physical adapter허가로쓰지않는다. HumanHandoff타입도사람인계의증거수집경로가아직없는순수입력형식이다.

검토질문: (1)현재로컬형식/상태전이/거부시험에서고칠점 (2)실제adapter를만들기전추가해야할owner/ACK계약 (3)LIVE_TEST_DESIGN의다음단위순서. 실제구동/영수증생성은요청하지않는다. 새 OWNER_REVIEW_RESPONSE.md에원문판정/검토turn을남겨달라. 기존DEMO재검토2 S1/S2와결론을섞지말것.
