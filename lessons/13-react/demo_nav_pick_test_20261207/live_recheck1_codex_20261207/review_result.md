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

