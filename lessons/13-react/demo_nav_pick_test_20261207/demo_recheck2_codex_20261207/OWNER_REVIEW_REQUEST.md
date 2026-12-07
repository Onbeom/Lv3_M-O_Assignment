# DEMO-OWNER-TEST-CODEX-20261207-01 — 후속 순수 소유권·ACK 계약 검토

기존DEMO검토가허용한“새테스트폴더안순수계약·대역adapter·실행차단기본값”으로작성했다. 실제adapter·Pi·domain23·SDK·구동은없다. 원주owner를건드리지않았다.

대상: demo_owner_contract.py / test_demo_owner_contract.py / owner_tests.log 및 LIVE_TEST_DESIGN.md. 기존프로덕션/launch/영점/limits/설정문서는수정하지않는다. **별도12시험통과**이며기존DEMO코어58과분리한다.

구현: 사람인계없음→실측owneridle/zero/hold/emptyACK대기→logical계약intent→command측정ACK/취소대기→모드변경/terminalhold. SimAck와MeasuredAck파서를정확타입으로분리, boot/owner/session/generation/profile/offset/status_seq·수신나이/sourceage·rawframe/실측관절/velocity·그리퍼최신성·명령뒤측정을검사한다. 늦은이전command/재전송seq는현재command를완료시키지않는다. owner/boot/offset변경·미확인은lock하고자동재시도하지않는다. pose불명captureB에서nav/pick금지, 전이에는명시rawtarget필요, 실제관절이목표와.01rad안이어야logical도착으로본다. 취소후전이중간pose는목적지로가정하지않는다. 집기후held/missed/unknown모두hold종료이며추가nav/open금지.

**의도적한계**: MeasuredAck는미래실제transport가검증해야할주장데이터일뿐,dataclass만으로Pi실측/인증을증명하지않는다. wholepath/자세FCL·정지거리·전원/토크·실제ROS publisher신원/시간축매핑·실제그리퍼집기성공을검증한코드가아니다. 모든결과는항상actual_publish_allowed=false이며하드웨어를열지않는다. 본계약을physical adapter허가로쓰지않는다. HumanHandoff타입도사람인계의증거수집경로가아직없는순수입력형식이다.

검토질문: (1)현재로컬형식/상태전이/거부시험에서고칠점 (2)실제adapter를만들기전추가해야할owner/ACK계약 (3)LIVE_TEST_DESIGN의다음단위순서. 실제구동/영수증생성은요청하지않는다. 새 OWNER_REVIEW_RESPONSE.md에원문판정/검토turn을남겨달라. 기존DEMO재검토2 S1/S2와결론을섞지말것.
