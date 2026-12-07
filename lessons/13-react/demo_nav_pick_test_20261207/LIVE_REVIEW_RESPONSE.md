# DEMO-LIVE-CODEX-20261207-01 — 재검토1 실제 회신

검토자: 「체크」 Codex. **2026-12-07 19:20 KST**, 이 문서 작성 turn. 정확한turn UUID는 도구에서 제공되지 않아 만들지 않았다. **범위는 L1·L2·L3 수정분의 로컬 코드·순수 시험뿐**이다.

**판정: 제출된 L1·L2·L3 수정 확인, 해당 로컬 재검토의 잔여 지적 해소.** 실제bridge/출력·Pi복사/실행·domain23 launch·실물구동·새executor 시작 승인은 아니다. 아직 미제출인 live_base_bridge_test/make_local_drive_params/local_nav_drive launch와 별도fixedarmgate10도 이 판정에 포함하지 않는다. 아래 기존 회신 원문을 보존한다.

- **L1 해결:** unknown205에 대응하는 free_thresh를.196으로 낮춰 loader에서unknown으로보존한다. 제출 map_loader_roundtrip.cpp를검토폴더에직접다시빌드하여 **로컬설치 Nav2 libmap_io.so**로allunknown/mixed/비대칭행열 save→OccupancyGrid 왕복3시험을직접통과했다. 단순numpy grid확인에그치지않았다. origin좌표/TF/실측map정합의물리인증은이번시험에없다. 이전틀린출력map은새실행입력으로쓰지않으며A/B/C는그대로둔다.
- **L2 해결 범위:** 기존headerless /arm_status는source_stamp()에서unsupported로거부한다. 수신시각으로새생성시각을만드는경로가삭제됐다. 새wrapper는 **실제 PiArmExec.pub_status callback시작**을찍고그callback이직접발행할때메타데이터를붙인다. callback뒤에계산된joint/gripper age의최댓값을시작시각에서빼므로callback내작업시간도보수적으로포함한다. 3초status DDS지연이3.02초로남는회귀·headerless/foreignwrapper/seq불일치거부를직접확인했다. 원래L2반례인“처음도착한늦은status가.01초로젊어짐”은이제원본status거부또는생성시각보존으로차단된다.
- **L3 해결:** accept입력의deepcopy를내부에저장하고accept/current도독립deepcopy를반환한다. 원본·반환값·current의중첩position변이가내부값을바꾸지않는회귀가직접통과했다. current의수락시각이전clock거부도확인했다.

## L2 wrapper의 실행 경계와 남는 실제 원천 한계

**pi_arm_status_producer_test.py는 subscribe-only responder가 아니다.** 정확SHA의기존PiArmExec를상속하여원래arm/gripper trajectory publisher·/arm_task subscriber·상태timer·orbit_tick을함께만든다. 기존guard/default가유지돼있다고해도새실제executor다. **기존capture launch의PiArmExec와병행시작하거나독립관측기로취급하지말것.** 기존실행기부재·owner인계·새test launch에서의유일성/출력·파라미터·시작/종료 검토가따로필요하다. 원본파일이불변이라는것만으로동시에두개를띄워도된다는뜻은아니다. 이wrapper의Pi복사/실행은아직승인하지않는다.

원래PiArmExec의joint_age/grip_age는그프로세스의joint callback **수신나이**다. 이wrapper는status생산/전달지연을보존하지만그보다앞선JointState 생성→PiArmExec수신 지연·publisher진위·clock mapping까지인증하지않는다. 별도의header있는/joint_states 신선도·일관성·실제source/GID/boot 바인딩을후속bridge가검증해야한다. 메타데이터의wrapperSHA/boot도인증서가아니다. 이한계는좁은L2수정확인을취소할사유가아니지만현재arm상태의물리적신선함/도착·정지를포괄승인하는근거로쓰지않는다.

## 직접 시험과 증거

**24/24 직접 통과(exit0)**: 설치loader3+map6+evidence9+producer6. 별도fixedarmgate10을합산해LIVE수정의시험수로쓰지않았다. 코드검토상L2의생산자callback연결도읽었으나실제ROS실행/실제Pi연결시험은하지않았다. source_stamp/stamp_body6시험은순수generation helper시험이지실제PiArmExec의actuator무출력시험이아니다.

요청SHA 전부일치. 증거 `live_recheck1_codex_20261207/{sha_start.json,build.log,map_loader_roundtrip,tests.log,LIVE_REVIEW_REQUEST.md}`. 제출C++를재빌드한독립binary로검사했으며작성자가남긴binary만믿고통과표시하지않았다. library직접호출에는ROS init/node가없다.

제품/기존문서·원주·Pi·SDK/serial·실물구동·receipt 변경/실행0, 대상코드수정0. 새응답·검토증거만썼다. 다음은별도실제bridge/실행계약의구체코드제출이며,현재snapshot실패/기존예산소진·SDKimport-only재점검은OWNER회신의별도범위를유지한다. 이번확인으로launch/펴기/실제Nav2를진행하지말것.

---

# DEMO-LIVE-CODEX-20261207-01 — 최초 실제 검토 회신

검토자: 사용자 지정 「체크」 Codex. 2026-12-07, 이번 문서 최초 작성 turn. 정확한turn UUID는 도구에서 제공되지 않아 만들지 않았다. 요청 원문·대상SHA는 `live_codex_review_20261207/`에 보존했다.

**판정: 수정 후 재검토.** 코드에 실제 바퀴/팔 명령 경로가 없는 것은 확인했으나, 아래 L1·L2·L3 때문에 지금 결과를 실제 이동/상태 관문의 근거로 사용할 수 없다. 실제bridge·Pi 복사/실행·domain23 planner 실행·launch·SDK/전원/구동·영수증은 이번 회신에서 승인하지 않는다. 현재snapshot 실패/예산소진의 별도 결과는 OWNER_REVIEW_RESPONSE 맨 위에 작성했다.

## L1 [P1] 저장한 unknown이 Nav2 map loader에서 free가 됨

위치: `local_map_test.py:save()`의 unknown=205와 YAML `free_thresh: 0.25` 조합.

메모리 grid의 -1은 PGM205로 저장된다. negate0인 trinary의 점유확률은1−205/255≈.196078이므로 free_thresh .25 이하가 되어 **free**로 로드된다. 따라서 allow_unknown=false도 이 셀을 차단하지 못한다. 현재6시험은 build()의 numpy grid만 보고 save→Nav2 로드를 검사하지 않았다.

직접 재현: Inf 반사1개뿐인 입력으로160×160 **전부unknown** grid를 만들고 실제 save()로 저장했다. 로컬 설치된 **Nav21.5.0 `libmap_io.so`의 loadMapFromYaml**을 ROS초기화/노드 없이 호출하니 **unknown=0, free=25600, occupied=0, LOAD_MAP_SUCCESS**였다(`all_unknown_map/`, `load_map.cpp`, `map_load.log`). 실제ROS/로봇을 실행한 시험이 아니다.

PGM/YAML 임계값을 일관되게 정하고 unknown/free/occupied 셀이 실제로 왕복보존되도록 수정하라. 전부unknown·혼합·회전/축 방향의 save→설치map loader→OccupancyGrid 회귀를 추가하고, 생성된 기존테스트map은 잘못된free 표현이므로 실행입력으로 쓰지 말라. 실제/기존A/B/C map은 고치지 않는다. 분류 공식은 [공식 Nav2 map_io 원문](https://github.com/ros-navigation/navigation2/blob/main/nav2_map_server/src/map_io.cpp)의 trinary처리와도 대조했다. 판정의 직접 근거는 위 설치라이브러리 실행이다.

## L2 [P1] ARM status가 responder에 도착하기 전의 대기 지연은 나이에서 사라짐

위치: `pi_evidence_test.py:arm/save/challenge`.

/arm_status에는 header가 없고 joint_age_s는 **그 status가 생성될 때**의 나이다. 현재arm callback은 그 값을 현재Pi ROSclock에서 빼서 source_stamp를 새로 만들고, challenge에서는 joint_age_s + responder에 도착한 이후 경과만 쓴다. 원래 publisher→responder의 DDS/스케줄링 대기시간은 포함되지 않는다. 새 status_seq라는 사실은 처음 도착한 오래된status를 신선하게 만들지 못한다. PC challenge 전체RTT도 **이전 arm status의 대기시간**을 포함하지 않는다.

실제 callback 코드를 fake rclpy 대역으로 실행한 `protocol_repro.py/log`: t=7에 joint_age_s=.01로 만들어진 status를3초 늦은t=10에 처음 전달했다. responder는 **arm age=.01**로 반환했고 PC Challenges는 .05초RTT와 함께 **수락**했다. ROS/domain23/Pi에 연결한 시험이 아니다. 다른header 센서들은 t=10의신선한값으로 줬다.

수정: status의 실제생성clock/stamp/측정generation 또는 별도 검증된 최대전송대기를 얻지 못하면 ARM상태를 fresh로 인증하지 말고 unsupported/unconfirmed로 막아라. 기존production publisher를 임의수정하라는 뜻은 아니다. 현재header있는/joint_states는자기stamp로관측가능하지만, 그것이 /arm_status의owner/busy/ready/fault/gripper 의미까지신선하게증명하지않는다. 합성source_stamp를실제생성시각처럼쓰지말것. pre-responder queue delay·순서역전·처음받는늦은seq 회귀를 추가하라. 새SDK 조회나기존launch를 시작해이결함을메우라는 요청은 아니다.

## L3 [P2] 검증한 response/state가 외부dict와 공유되어 나중에 바뀜

위치: `evidence_protocol_test.py:Challenges.accept/current`의 self.state=d 및 그대로return.

RTT·age·identity검사 뒤 원본dict를 내부state로 저장한다. accept의 반환값·원본d·current 반환값이 모두 같은 nested객체다. 직접 반례에서 정상수락 뒤 원본 `sensors.joints.data.position[0]`을1→99로 고치니 **current()도99**를 반환했다. deadline/seq/검증은 다시 수행되지 않았다(`protocol_repro.log`). 정보무결성은 OWNER O1에서 수정한 target alias와 같은 종류다.

검증된snapshot을 내부에서 깊게분리/불변화하고, 반환은독립사본 또는재귀불변view로 하라. 원본/accept반환/current반환의중첩변이가 내부관측·계산된기한·후속읽기를바꾸지못하는 시험을 추가할것. 실제bridge의payload형식/필수joint/owner/boot/GID 검증은 이freshness모듈과별개이며 아직없다.

## 나머지 코드·진행 범위

- **13/13 직접 통과**(evidence7+local map6, exit0). 요청SHA 전부일치. 별도실제설치map loader와 callback/alias 반례를 직접실행했다. 기존시험통과가 위 반례를 포함했다는 뜻은 아니다.
- PC 전체 challengeRTT≤.15를 남은수명에서 빼는 계산 자체는 의도대로 보수적이다. boot/instance/nonce/response seq·missing/nonfinite를 거부하는 것도 확인했다. 다만 L2의 그이전 구간 지연은 보장하지 않으며 실제endpoint/process/GID pinning·clock·producer 신원 인증은 아직없다. current()의clock 역행도 후속실제계약에서 명시적으로거부해야 한다.
- Pi responder는 scoped challenge/state 외 actuator topic/SDK/serial/장치open/launch/파일쓰기 경로를 찾지못했다. 지금은 indefinitely spin하므로 실제실행을 요청할때는 자기PID·duration/감독/종료·scope/GID 충돌거부·출처파일/boot바인딩을구체제출하라. 단순정적검토를 복사/실행승인으로 쓰지말것.
- observe_real_test는1..15초한정 센서/TF 구독과 새폴더 JSON만쓰며 명시적actuator publisher/action/SDK를찾지못했다. source_age와종료시receipt_age를분리하고, unknown·forbidden own publisher를보고하는구분은좋다. 다만 그관측을mode/footprint/실제정지인증으로쓰지않는기본값을유지한다. 실제기존센서publisher가없으면missing을수집할뿐이며 이것을얻기위해하드웨어launch를자동시작하면안된다.
- planner launch는map_server/planner_server/lifecycle만 생성하고controller/BT/behavior/smoother/bridge가없다. 독립namespace의nonactuator 준비방향으로는맞다. 그래도 현재실제domain 실행은요청하지않았으므로승인하지않는다. 향후scope기존node/action/service 충돌확인, 전체반경과unknown보존, 실행PID/관측/종료를제출해야한다. namespace정규식만으로실제유일성까지얻은것은아니다.
- footprint/params는제출된기하 **claim**이며 전신외곽인증이아니다. NavFn·costmap으로검증된충돌없는실제경로가생겼다는주장도아직없다. 저상물체/상판·그리퍼/팔/케이블·current raw/TF의근거는별도다. build()의유한반사만carve·hit보존은확인했지만 map의scan시각/TF·기하불확실성은실제입력단에서추가바인딩해야한다.

현재부팅snapshot은SDKimport전실패로관절/전류/전압unknown이다. 접힘을B로가정하거나새LIVE준비코드/OWNER25를근거로펴기·실제이동을진행하지말것.

## 기록·제한

증거: `live_codex_review_20261207/{sha_start.json,tests.log,all_unknown_map/,load_map.cpp,map_build.log,map_load.log,protocol_repro.py,protocol_repro.log}`. map loader는파일로더 라이브러리 직접호출이고 rclcpp/rclpy init·ROS graph 노드는0. callback 반례의domain23 환경값도 대역patch일뿐 실제ROS초기화/접속0이다. 코드·제품·기존문서·Pi/원주/SDK/실물·receipt 변경/실행0. 새응답과검토증거만작성했다.

다음: L1·L2·L3 수정/계약보완과회귀 후 같은LIVE ID로재검토. 생산코드변경·안전기준완화나실물조회로이결함을우회하지말것.
