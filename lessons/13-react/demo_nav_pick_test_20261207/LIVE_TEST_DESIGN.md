# 실물 시연 연결 후속 설계 — 새 테스트 경로만 사용

이 문서는 순수 설계다. 실물 어댑터·Pi 배포·실행 승인이나 성공 기록이 아니다. 원주 담당이 현재 로봇 owner이므로 이 담당은 새 Pi 조회·토크·구동·재시작을 하지 않는다. 기존 launch/driver/영점/limits/운영 코드를 바꾸지 않는다. 사용자 지정 「체크」의 DEMO_REVIEW_RESPONSE 질문3·4를 후속 설계에 반영했다.

## 이어야 하는 실제 경로

텍스트 지시 → LLM이 물품 종류·탐색 순서 선택 → 실제 위치 추정 → 관측 위치까지 Nav2 → depth 영역+LLM crop 종류 → 새 depth 재대응 → Nav2 coarse 접근 → 새 관측 기반 마지막 정밀 접근/도달성 확인 → 승인된 주행→집기 자세 전이 → IK 집기 시도 → 결과/미확인 상태 기록·hold 종료.

현재 구현은 LLM·Nav2 모의 연결, 영상/깊이·IK 후보와 검증기다. 실제 physical adapter는 구현하지 않았다. coarse Nav2 오차 약.12m나 IK 성공만으로 집기 도착·전체 충돌 여유를 인증하지 않는다.

## 단일 owner와 실물 packet 계약 초안

원주 완료와 사용자의 인계 알림 뒤에만, 묶은1회 신선 관측을 설계한다. 현재 boot/owner·활성 launch/controller·통신 상태·raw4관절/그리퍼·부하·바퀴0·map/odom/camera TF·calibration ID·scan 정합을 같은 시간대 근거로 받는다. 과거 snapshot을 현재값으로 쓰지 않는다. 영점 재설정·반복 snapshot·손지지를 요구하지 않는다.

새 테스트의 명령은 request_id/command_id/owner_id/boot_id/lease_nonce/sequence, kind, source frame, plan/profile/offset/map SHA, 유효기간을 포함한다. 실제 Pi 측 새 테스트 endpoint가 이 owner를 수락하고, 다른 명령 owner가 없는지 확인하기 전 PC에서는 비영점 /robot_task·arm 명령을 내지 않는다. 바퀴는 항상 Pi /robot_task 경유다. PC /cmd_vel 발행은 없다.

실제 ACK는 simulation ACK와 다른 타입/파서를 사용한다. 필수값 누락·boot/owner/nonce·source/frame·SHA·sequence 불일치, 명령 전 측정값, 오래된 측정, busy/fault, 부하 미확인은 전부not_ready/stop_unconfirmed다. “전송·수락·관측 도착·정지·집기 성공”을 별개로 기록한다. 취소는 같은 command ID의 실제 terminal/측정 정지가 와야 끝난다. source/version을 임의로 붙이거나 mock ACK를 실제로 바꾸지 않는다. 새 지시가 오면 늦은 이전 결과/명령은 무효로 하고 실제 취소 확인 전 새 동작을 내지 않는다.

## 자세와 경로: 현재 가장 큰 종속 조건

- 촬영 B / drive_v2 / R6 집기는 다른 계약이다. 기존 촬영 overlay에 새 목표만 보내거나 기존 R6 readiness를true로 만들면 안 된다. read3·classic·clamp·임의 limit 완화로 우회하지 않는다.
- 새 테스트 전이를 시작할 때의 신선raw와 기존saved offsets, 각 waypoint의 logical/raw, floor·전체장착외곽·camera/라이다/브래킷·손가락/패드·케이블 여유, 측정 불확실성, 명령 뒤 Pi 도착/정지 조건이 필요하다. 순수 FK/tip/FCL 명목값을 실측 인증으로 말하지 않는다.
- 기존의 손가락–바닥/실물구동 보류는 해제되지 않았다. 현재캡처전용 command envelope에서 drive/pick을받을수없는문제도검토해야한다. 필요하면 **별도이름·별도경로의새test overlay/launch**를설계하되기존설치/설정을덮지않고, 부팅목표동기화·통신실패/late-response 처리의기존검토결과를종속근거로삼는다. 알려진SDK결함을무시한새driver를만들지않는다.
- 현재시점의ARM-SMOOTH/SDK교정검토나실물owner상태를확인하지않은채새드라이버를선택하지않는다. 그담당의결과와검토회신을사용하고경쟁수정하지않는다.

이전/복귀경로와중단시hold도같이설계해야한다. 테스트launch를끝내고원래capturelaunch를다시켜면자동으로안전복귀할것이라고가정하지않는다. 별도test에서자세가달라지면기존capture시작조건을만족하지않을수있다.

## 위치 찾기·Nav2·최종 접근

현재사용자설명: p3_A/B/C는같은구조·수거함관측차이,현재흰수거함3개. 시험지도와실제scan을맞춰야하며새상자는현재costmap장애물로보아야한다. 과거SLAM끝pose나모의fixture좌표는실제로봇pose가아니다. 실제테스트위치추정은현재map→odom→base·scan정합/불확실성이확인돼야한다. 초기seed가필요하면그때현장현재값만1회받는다.

실제shadow/실물Nav2는현재모의preview를domain23으로풀어쓰지않는다. 새test namespace/action/velocity출력을분리하고모든전역소비자와의연결을시험해야한다. 이후비영점중계는단일owner·drive자세/전체외곽·센서최신성/장애물조건·자기activegoal조건이동시에맞을때만열리는새test bridge다. 이bridge와Pi측owner endpoint는아직없다.

물품종류와좌표는분리한다. depth component가위치/crop을정하고LLM은종류만선택한다. 추론중robot/camera정지근거와같은request/clock/관측identity, 추론완료뒤새depth sequence/stamp의유일대응이필요하다. 이동뒤에는새위치에서다시분류/깊이측정한다. 초코에몽사진에서whole-image VLM이그리퍼좌표를낸실패를기억하고그경로를물리명령에연결하지않는다.

마지막접근은새로운관측으로팔도달가능영역과차체–물품최소여유를동시에만족시켜야한다. Nav2최종오차나목표standoff설정값을실제거리로쓰지않는다. 실제주행자세계약을구현하기전기존approach_r6의구형drive_read3 가정을새drive_v2계약으로묵시대체하지않는다.

집기시도뒤에는hold로끝낸다. 놓침/부하미확인이면추가주행·자동open/home·자동재시도없음. 운반·수거함투입을현재집기시도에몰래추가하지않는다. 나중에운반을추가하면카메라로확인한기주행경로조건을별도적용한다.

## 다음 산출물 순서

1. 현재코드R1~R3재검토회신반영.
2. 실제transport/owner·ACK파서와상태기계의순수시험(누락·다른boot·오래된ACK·지연취소·다른owner·부하미확인).
3. 현재자료로만들수있는drive_v2/R6 test전이경로후보·전체외곽/시뮬검증과거부조건. 실물값은새인계때묶어서검증하며아직Pi접근안함.
4. 새test namespace/bridge/Pi endpoint·격리test launch코드를구체검토. 기존파일불변과startup/종료/중단/복귀경로검증.
5. 원주담당종료·사용자인계·실제검토범위가확정된뒤에만실물시연명령작성.

현재문서를기반으로새실물동작승인영수증을만들거나기존launch를재시작하지않는다.
