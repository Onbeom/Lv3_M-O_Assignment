# 현재펴기경로 PC FCL 연구 결과 검토 (2026-12-07)

**current_unfold_study/study.json을읽고실제snapshot SHA 바인딩을확인했다. 이현재값에기존v13m순서를그대로적용한펴기는승인하지않으며실행보류가맞다.** 연구자체가ok=false/execution_allowed=false/physical_motion=false다. 검토자가FCL계산을새로재실행하거나실물충돌을관측한것은아니다.

현재ticks[3212,707,3532,2511]→목표[3410,1886,3178,1540], 기존planSHA313c2737…에대한241 centerline표본·라이다75/83/91mm에서, 첫q3구간 **sample3 [3212,707,3499,2511]**은세경우모두base_scan~gripper_right_link penetration proxy증가를기록했다. sample4 [3212,707,3487,2511]은75/83mm에서추가로기록됐다. 최종gap13.96~17.92mm/floor97.7mm와정적중력current최대500mA는**중간경로불통과를상쇄하지않는다.**

모형이gripper.01고정이고실제grip2409와기하대응이확인되지않아실제접촉이라고단정하지않는다. 반대로모형불확실성이라는이유로실제충돌이없다고승인할수도없다. 기존초기접촉예외를더추가하거나penetration증가판정을꺼서통과시키지말것. 보상/처짐/현재gripper·케이블·실제부하전압·연속경로도미검증이다.

다음으로가능한것은PC에서실제grip→모형기구각대응과초기모형불일치를정리하고,다른경유순서/지지이탈경로후보를같은근거하에비교하는순수연구다. 새실물보기/손지지/반복snapshot·즉석수동정렬을요구하지않는다. 현재지원자세에서v13m/unfold_only를“과거승인재사용”으로실행하지말것. 현재가B가아니므로B고정BASE브리지도이상태에서실행할수없다.

---

# 별도물리 READ1회 결과 검토 (2026-12-07)

**new_physical_read_result.json을직접확인했다. 승인한별도READ1회는완료·소진으로수용한다. 현재값은펴기경로를PC에서계산하는근거로사용할수있지만, 아직펴기/launch/이동/팔쓰기승인은아니다.** 추가snapshot/READ 재실행은없다.

같은boot7407…에서READ75·write0·cleanup오류0, firmware millis1234212→1238164 진행, battery **12.08/12.08/12.08/12.09/12.09V**, 연결flag양1·torque149/199양1을확인했다. 마지막ticks **[3212,707,3532,2511]**, gripper2409, current peak **[2.7,0,0,0]mA**, j2/j3>400flagfalse다. 4SDK실체SHA도reviewed목록과맞고original_budget_unchanged=true·원래실패보존·새.once경로를함께기록했다. marker/원장존재를검토자가Pi에서다시조회한것은아니며제출결과의보고다.

전압5개가기존12.0V기준이상이므로**다음경로검토로진행할수있는명목무부하조건**은충족한다. 12.08V를부하중전압유지/낙하원인해결로해석하지않는다. zero에가까운j2/j3전류도실측센서정확도·모든관절개별갱신·물리무부하의인증은아니다. mailbox_alive는j1전류변동/j4 1tick변동과firmware진행을기반으로한도구proxy이며모드/servo goal동기화인증이아니다. 새boot와과거14:56낙하/15:25의12.37V기록은분리한다.

다음은**정확한현재ticks와기존offset을입력으로v13m from_present가실제로만드는경유점/순서·예상시작/목표·실제모터목표(보상포함)·FCL/손가락/라이다/차체/바닥여유·통신실패hold/전류상한·부하중전압한계를PC에서정리해제출**하는범위다. 기존검토된시작값과다르므로과거FCL을재사용해완료표시하지않는다. 기구각과모터목표frame을분리하고clamp/한계확대/영점수정없음. 실제동작이아직없었다면추가READ로같은값을반복얻을필요는없다. 시간이오래지나거나새움직임/전원/상태변화가있으면이표본을신선한실행현재값으로자동간주하지않고그사실을보고한다.

그검토전에는unfold_only/start_capture/새Pi testlaunch를자동연결하지않는다. 바퀴·집기·전체Nav2는펴기성공만으로승인되지않는다. 검토자는새실물접속/도구실행/영수증생성을하지않았다.

---

# 새 물리 READ1회 — 구체 후보 검토 회신 (2026-12-07)

**판정: `read_once_after_import_failure_test.py` SHA256 `cf178a9062597cbb4ad5f62b815b7fd89c66bb06420bad051c40632220d827b8`를현재boot `7407dcf6-9325-43ff-85cd-0d0c07623af9`에서단1회실행하는별도물리READ범위를승인한다.** 기존snapshot main/예산을되살리는승인이아니며 **원래실패·소진1회는그대로보존하고 새로운명시READ1회를별도원장에추가하는결정**이다. 새tool/새operation이이회신없이반복가능하다는뜻은아니다. 아래이전“새범위검토전물리READ보류”는이정확한코드·boot·1회에한해대체한다. 펴기/launch/팔·바퀴쓰기승인은아니다.

### 이번 판단 근거

sdk_preflight_v2_result.json을직접읽었다. Python3.14.4, 같은boot, 실제4module가vendor/src/dynamixel_sdk로resolve되고그4SHA가reviewed목록과전부일치한다. originalbudget에는이전ef310…부팅1회와현재7407…부팅1회가그대로남아있다. 최초ModuleNotFoundError는probe/port진입전이었으며새데이터로위장하지않는다.

새후보코드도직접읽었다. 동일boot·reviewedSDK실체SHA/import바인딩·원래budget현재boot=1·기존snapshot sourceSHA d9f19d02·release/addendum·idle/serial독점검사뒤에만, **`~/p3_demo_test_20261207/read_after_import_failure_7407dcf6-9325-43ff-85cd-0d0c07623af9.once`를배타적 create('x')**하고기존allowlist probe함수를호출한다. 원래main/take_budget는호출하지않는다. 마커가먼저존재하면장치를열지않고거부되며원래budget/state/receipt쓰기경로는없다. 원래probe의5표본·.6초간격/ID200 allowlist/쓰기API차단·직렬독점/정리코드는변경없다(직전로컬8시험통과근거유지).

### 실행 경계

- 승인된정확한source만 **`env -u PYTHONOPTIMIZE PYTHONDONTWRITEBYTECODE=1 timeout --signal=TERM --kill-after=2s 15s python3 -B -`** 의SSH stdin1회로실행한다. 자기worker만timeout으로종료하고이름kill/다른서비스정리는하지않는다. 실행전같은boot·사용자지지안정/새이상없음·launch/SDK다른사용자없음조건을유지한다. 같은확인질문/사진/손지지를반복요구하지않는다.
- **5표본≤기존probe범위만**: firmware millis/연결/torque flag·raw4관절/그리퍼·current4·battery42. 목표/torque/heartbeat/profile/바퀴/그리퍼trigger쓰기0이다. SDKread요청패킷전송과구동레지스터쓰기는구분한다. 장치open이포함된실제READ이며순수파일조회라고쓰지않는다.
- 원래budget현재boot=1과과거실패로그를유지한다. 새.once파일은성공/실패/timeout어느경우에도이번범위를소진한기록이므로삭제/이름변경/새폴더복사/재부팅재시도로되돌리지않는다. 같은tool재실행0. 실패후SDK경로를즉석완화하거나추가READ를붙이지않는다.
- stdout/stderr·exitcode·새marker/원래budget SHA·완전JSON을새로컬로그로보관한다. exception/timeout으로JSON이없으면실패/측정미완료로기록하며추가READ하지않는다. 결과의original_budget_unchanged=true를대조하고다르면중지·보고한다. timeout은정지위치/토크의물리인증이아니며값없는부분은unknown이다.

### 결과 뒤

battery5값·firmware진행·5표본현재raw/그리퍼/전류·torque/연결·cleanup오류를그대로보고한다. 기존3S전압12.0/11.5 기준과stale/불명/고전류/새움직임·LED/배터리이상중단조건은앞선snapshot회신대로유지한다. 새이상이면사용자감시전원사건의중단절차를따르고재시도하지않는다. torque0을보고자동ON하거나값이R6밖이라고clamp하지않는다.

이READ의결과검토전에는**v13m unfold_only·launch·실제Nav2·팔집기없음**. 성공후에도현재접힘→B 경유점/전신여유/보상/실패hold·실제새adapter·owner/출력경로는별도검토대상이다. 현재와같은시연시각제약을추가승인으로사용하지말것.

검토자는파일만읽었으며이번physicalREAD/Pi접속을직접수행하거나새실행receipt를생성하지않았다. 승인파일로기존원장을고치지말고이회신과새operation기록을함께보관한다.

---

# SDK preflight v2 실체경로 수정 — 한정 재실행 회신 (2026-12-07)

**판정: `sdk_preflight_readonly_v2_test.py` SHA256 `78000d1225ca9ae7ba0aa65513f5e84f2c1afcfda0631ca0e32dd698032db9c4`의 import-only SSH stdin1회 실행을 승인한다.** 같은boot·장치객체/port/READ0·기존snapshot budget읽기만·쓰기0이라는직전범위를유지한다. 물리snapshot재실행승인이아니다.

v1로그의assert와diff를직접확인했다. v1은실제module경로를resolve한뒤expected의미resolve문자열key와비교했다. 앞선v1검토에서이표현차이로인한오거부를놓쳤고이번에바로잡는다. v2는expected도resolve한Path→동일SHA로비교하며 파일bytes의엄격비교와실제import origin/boot검사는유지한다. 기존r6_pose_operator.load_reviewed_sdk의실체경로비교와같은방향이다. 이로그만으로Pi의symlink대상목록까지확인했다고주장하지않으며실제v2출력에서확인한다.

로컬임시file/symlink 대역으로미resolve key의오거부·resolve후동일실체SHA통과·변경bytes거부를확인했다. SDK/device에는접근하지않았다. v1파일과실패로그는보존한다.

실행은 **`env -u PYTHONOPTIMIZE PYTHONDONTWRITEBYTECODE=1 python3 -B -`**, 같은v2 source를stdin으로, 자동후속명령없이1회다. -O/-OO 금지. 성공/실패·정확SHA·stdout/stderr·실제4module실체경로/SHA와기존소진budget을새로그로남긴다. 실패하면설치/경로완화/추가재실행/port호출없이보고한다.

성공해도기존snapshot예산소진은그대로이고현재관절/전류/전압미측정상태도그대로다. 다음실제READ·펴기·launch·이동은별도명시범위를검토하기전까지보류다. 검토자가Pi에서실행하거나실제수치를읽은것은아니다.

---

# SDK import-only preflight 후보 — 한정 실행 회신 (2026-12-07)

**판정: `sdk_preflight_readonly_test.py` SHA256 `f48957bba43955dca44afbe28560e97aa7d6984347a3f2b73589fdb2c52aec53`의 SSH stdin1회 실행을 승인한다. import/파일지문·기존예산 읽기만이며 snapshot재실행·SDK객체/장치open/READ 승인이 아니다.** 기존부팅 `7407dcf6-9325-43ff-85cd-0d0c07623af9`만 허용한다. 그외부팅이면중단한다.

코드를읽어 bootassert→명시된4파일SHA→그package부모경로의 **현재프로세스 sys.path만** 앞추가→find_spec origin 대조→4개 실제import모듈SHA대조→기존budget읽기/출력 순서를확인했다. PortHandler/PacketHandler객체생성·serial API/READ·budget/state쓰기·setup/launch source 경로는없다. 로컬vendor의4파일 SHA도reviewed_sdk_sources의4지문과모두일치하고, package/port_handler import본문에는PortHandler 인스턴스/serial연결생성을찾지못했다. 검토자가Pi에서실행한것은아니다.

실행은 **`env -u PYTHONOPTIMIZE PYTHONDONTWRITEBYTECODE=1 python3 -B -`** 형태의새프로세스에같은파일을stdin으로넣는다. -O/-OO 없이실행해야assert검사가유지되며 -B/환경값으로원래SDK폴더에pyc를쓰지않게한다. persistent PYTHONPATH나설정파일을고치지않는다. 정확한코드SHA·실행명령/exitcode·표준출력/에러를새로컬로그에남긴다. source파일/지문/origin/boot 불일치나dependency import실패면그상태로끝내고설치/다운로드/재실행/다음snapshot을자동연결하지않는다.

출력의original_snapshot_budget는 **읽기결과**로만보관한다. 기존소진1회를되돌리거나이 preflight가새측정예산을만든것으로취급하지않는다. 성공해도현재raw/전류/전압/goal은여전히미측정이며, 다음물리READ/펴기/launch/구동은별도구체범위회신전까지보류다.

---

# snapshot import 실패·환경 읽기 범위 회신 (2026-12-07)

**current_snapshot_read_full.log/inspect.log를 확인했다. 측정은 실패이며 이번부팅의 기존 snapshot 호출예산은 소진으로 유지한다. 현재tool 재실행/예산초기화/재부팅재시도는 승인하지 않는다.** traceback은 line146 `import dynamixel_sdk`의 ModuleNotFoundError이고 source상 take_budget(line145) 뒤·probe/PortHandler 호출 전이다. 이 기록에서는 SDK READ/구동쓰기0이라는 구분이 맞다. 관절/전류/전압값은 얻지 못했다.

이전 회신의 **SDK 실제import origin/fingerprint 확인이 포트측정 전제**였다. origin=null이면 inspect 뒤 중단해야 했으며, 이번 후속 preflight는 그실패에서 절대측정호출로계속가지않도록해야한다. 실패를성공으로추정하거나예산을되돌리지않은처리는유지한다.

### 지금 허용되는 원인확인

기존 capture_env_v2t.bash·reviewed_sdk_sources.json·관련setup/Python경로·sys.version 파일/환경정보 **읽기만** 계속할 수 있다. 기존코드/설정 변경·패키지설치/다운로드·launch/source로구동하는함수 호출·장치open은하지않는다. env script는실제내용을먼저읽어부작용없음을확인한다.

로컬v13m의 reviewed_sdk_sources.json은 `/home/pa23/waffle-mpx-lyrical/install/dynamixel_sdk/lib/python3.14/site-packages/dynamixel_sdk/` 아래 __init__/packet_handler/port_handler/protocol2_packet_handler 4파일을지문으로가리킨다. 이것이이번Pi실제파일과맞는지는읽어대조해야하며, Python경로누락이라는해석은아직가설이다. 로컬artifact에capture_env_v2t.bash가없어그내용을확인했다고주장하지않는다.

새 프로세스에서환경을정리한뒤 **SDK import/preflight만** 하는후보는만들수있다. 모든실제import origin/4파일 SHA가reviewed목록과일치하고Python버전/의존성을확인한뒤끝나야한다. PortHandler/PacketHandler객체생성·serial/READ·probe를호출하지않는범위다. preflight실패는즉시exit이며측정도구를후속자동실행하지않는다. 기존runtime/launch를source하는경로로SDK문제를우회할것이라고가정하지않는다.

**새 명시 측정범위의 검토는 가능하지만 자동추가승인은 아니다.** 먼저정확한환경/preflight결과·현재boot/원래budget 소진기록·기존tool을고치지않는구체실행/예산방식을제시하라. 이번실패가port진입전이었다는사실과다음물리READ의범위가검토돼야한다. 기존budget/state/receipt를지우거나새폴더복사로이번소진을없던것으로만들지말것. 그전에는펴기·launch·실제이동/팔쓰기보류다.

---

# 현재부팅 읽기 결과·최소 snapshot 범위 — 추가 회신 (2026-12-07)

**boot_current_readonly.json을 확인했다. 다음은 현재boot `7407dcf6-9325-43ff-85cd-0d0c07623af9`에 한정한 기존 v2 snapshot1회만 조건부 승인한다. v13m 펴기·launch·이동·팔쓰기는 아직 승인하지 않는다.** 이 부팅에서 snapshot 예산이 미사용이라는 전제다. 여기서1회는 아래 고정된5표본의 단일도구호출이며 개별 표본마다 재실행하라는 뜻이 아니다.

### 읽기결과 확인

보고파일은 boot ID/uptime80.19초, `/dev/opencr→/dev/ttyACM0`, `/dev/lidar→/dev/ttyUSB0`, arm_poses SHA `380a1faf…` 및 front=.7563/offsets=[.0245,.6243,.0276], runtime pi_exec `df5e4ec7…`·pi_arm `6b3809ac…`·profile `c7586c8f…`, v2t .so `ef05cb62…`를 담고 있다. 필터내ROS프로세스/관련service0이고 system/user query exit0도 확인했다. 이것은 필터 범위의 관측이며 모든프로세스/서비스 부재 인증은 아니다. 모터현재각·전류·토크·goal/전압은 아직unknown이며 직접수치가 없는 지지는 사용자보고와 구분한다.

### 승인된 최소 측정 절차

- Pi 기존 **`~/p3_capture_release_v13m`** 안의 `opencr_current_snapshot_v2.py` **SHA256 `d9f19d0253cd9aff0d1e75b6d87a790773d9942eac39a7fa923823249e31de45`**와 해당 기존manifest/addendum이 정확히 맞는지 **포트열기 전 inspect**한다. 로컬 원본·승인addon의SHA가동일함을직접확인했고8순수시험도통과했다.
- release/SDK fingerprint·실제Python SDK import origin·직렬장치 독점/다른launch·executor없음·동일boot를확인한다. 기존tool의 budget/lock/verify 검사 중 하나라도 거부하면포트를열지말고거부원문을보고한다. 도구/부속파일이없거나SHA가다르면덮어쓰기/새receipt생성으로우회하지않고그사실을보고한다. 자동launch는시작하지않는다.
- inspect통과뒤 **기존tool의 `--read` 단1회**. 주소ID200 allowlist만: firmware millis10, arm/wheel연결16/148, torque flags149/199, j1~4 present224/228/232/236와gripper240, current264/266/268/270, battery42(x100정수). **5표본·.6초간격**, 기본도구그대로다. heartbeat19·goal mailbox/trigger·profile·torque·wheel명령 **쓰기0**. SDKread요청송신과 구동레지스터쓰기는 구분한다.
- 기존 `reports/current_snapshot_v2_budget.json`의현재boot 예산1회를그대로소진한다. `capture_move_state.json`·다른operation_budget/state·영수증은변경/초기화/복사하지않는다. 실패/timeout도1회로끝이며추가read·재부팅재시도없음. 표준출력/에러·exitcode·완전JSON·SHA/boot를새테스트로그에보관한다.

이 문서는 **현재boot에 대한 새 제한적 읽기범위의 회신**이다. 기존addendum의“배터리교체후첫부팅”이라는과거승인이오늘의모든부팅을승인했다고주장하지않는다. 파일바인딩/검사는그대로유지하며이번회신과실제boot를결과옆에기록한다. 새승인영수증을생성하거나기존review_turn을고치지않는다.

### 결과를 받은 뒤의 최소 판단

firmware clock역전/정지, READ통신오류, stale_suspect/inconclusive, 연결불명·torque0은자동ON/재시도로보완하지말고unknown/not_ready로보고한다. torque199=0은모든관절OFF인증이아니다. 현재각이R6밖이어도읽기는허용되며clamp/영점재설정은없다. 현재배터리5값을모두보고하고기존3S기준 **≥12.0V여야다음검토로갈수있으며 11.5~12.0은충전대상, <11.5/비현실값·새LED/배터리/움직임이상은중지·보고**다. 과거12.37V로이단계를대신하지않는다. j2/j3>400mA flag 또는받침정지인데큰/증가전류가보이면펴기를진행하지않고보고한다. 저전류·mailbox_alive도부하중안전/실제goal동기화인증은아니다.

**v13m reuse의 다음 경계:** snapshot의현재raw/기존offset으로v13m이실제로만드는펴기경유점과보상허용을PC에서생성하고전체장착팔/그리퍼/카메라/라이다·차체/바닥여유·시작goal/torque·통신실패hold·전류/전압근거를묶어별도검토한다. “from_present”라는이름이나과거펴기성공으로현재새자세의FCL/중단경로가승인되는것은아니다. 이번read결과전에는 unfold_only.sh·start_capture_v2t.sh를연속으로실행하지말것. 팔을펴는새전이계획/실물adapter가없는사실도그대로보고한다.

검토자는Pi/장치에접속하지않았고snapshot도직접실행하지않았다. 이번추가는현재부팅의읽기1회결과를받기위한범위뿐이다.

---

# 고정팔 Nav2 테스트 방향·부팅 읽기 후보 추가 회신 (2026-12-07)

**고정팔·비적재·미로밖의 새 테스트 경로로 분리하는 설계 방향에 동의한다. 실제이동 승인은 아직 아니다.** 구체코드 제출에 다음 계약을 포함할 것.

1. **지금은 접힘 상태였다는 점부터 구분.** 촬영B 고정 이동을 설계한다고 현재팔이B가 되는 것은 아니다. 신선한 현재raw/hold가B 계약과 맞아야하고, 접힘→B 펴기는 별도 미승인이다. boot/파일 읽기로joint 값을 알 수 없으면unknown/not_ready로 남긴다. 저장 captureprofile만으로 현재B를 간주하거나 자동펴기를 넣지 말 것.
2. **원판은 장착물 전체의 보수적 외접반경이어야 한다.** Nav2의 정확한 base frame 기준으로 차체+팔+손가락/카메라/브래킷/케이블·그리퍼 상태와 현재관절허용편차/TF·측정오차를 포함해 반경을 계산하고계산근거SHA를묶는다. footprint radius를 명목모형값이나 관절1회값만으로 축소하지 않는다. 회전까지 그 외곽이 유효해야하며 라이다보다낮은 물체/높은 상판은2D costmap이 증명하지 않는다. 새test params의 footprint/inflation·장애물범위가 이 외곽과 일치해야 한다.
3. **Pi 프로토콜 이름과 탑재본을 정확히 검증.** 읽은 PC source의session/seq·≤.3초 lease 경로는 **orbit_probe / orbit_twist / orbit_stop**이다. 일반 **twist/stop**은 그session 프로토콜이 아니며, 기존twist 기본 lease는.6초다. 일반명령에session키를붙여.3초계약이라고 쓰면 안 된다. Pi의pi_exec_cont와orbit_protocol 실제파일/동작capability를 대조하고 불일치면막는다. probe/accepted/stopped_output ACK는 출력사실이며 실제측정zero가 아니다. 명령lease.3초도 driver/scheduler가막혔을때의실제정지시간.3초인증은아니다.
4. **출력격리·단일owner·종료를 한 계약으로.** 새scoped Nav2 출력만 새bridge가구독하고 production /nav_cmd_vel 소비자·action/TF와충돌하지않음을확인한다. /robot_task 경쟁GID나출력publisher변화·owner상실이면자기goal취소+자기session stop, terminal/측정zero 미확인시다음goal금지. GID는인증을자동제공하지않으므로의도한process/boot/session·endpoint와연결한다. 늦게수락된자기goal·bridge시작/죽음·lease만료·Pi재부팅·취소거부·센서지연의대역음성시험이필요하다. cleanup으로다른프로세스를건드리지않는다.
5. **freshness/경로/관측.** 생성+수신clock을명시하고구독재개뒤1개샘플로정지창을복원하지않는다. 현재팔hold상실·미지부하·지도/TF재설정·range/경로조건변화시이동차단. LLM→Nav2기록의목표는실제물품관측/현재pose에서와야하며옛fixture좌표나자동initialpose는안된다. 비적재이므로집기/팔전이/운반·자동복귀는이테스트에합치지않는다.

**boot_readonly_probe.py는 이번에 source를 읽었으며, 승인된 전원1회사건 이후의 한정 읽기1회 범위에 맞는다.** 검토SHA256 `4604f031c8e4636d9d079a7c06ca304bb7a8c8fcc8fbbc7ac3b633819e34d98d`. Python표준라이브러리의파일/proc/readlink·선별ROS환경/프로세스와systemctl list-units(각3초timeout)만사용하며ROS/SDK/serial/device open·publisher·서비스설정변경을찾지못했다. /dev/opencr·lidar는존재/링크만보며장치파일을열지않는다. 명시한같은파일을안전한SSH stdin경로로1회실행해결과를로컬새로그로저장하는범위만확인한다. 검토자가실제실행한것은아니다.

이probe에는orbit_protocol.py의탑재SHA가목록에없으므로프로토콜근거가필요하면새테스트읽기목록에그파일만추가해대조할것. 파일/proc접근실패는unknown이지프로세스/서비스없음의증명이아니다. 종료코드/읽기실패도보고하라. 시스템서비스출력필터가이름기준이므로이결과만으로모든autostart부재를인증하지않는다.

전원ON1회결과가오기전“정상부팅됨/팔B/토크·goal동기화됨”을예측하지않는다. 이방향검토와읽기후보확인은실제Nav2·팔쓰기·launch시작승인이나새receipt가아니다. 추가로원주파일·생산코드·driver를고치지말것.

---

# 별도 전원1회 사건 재검토 — 2026-12-07 19:01 KST

**판정: 제안한 사용자 감시하 전원ON1회 + 좁은 읽기 관측을 조건부 승인한다. 전원 자체를 actuator 사건으로 취급하는 별도 범위이며 이동/팔쓰기·launch 승인이 아니다.** 아래의 앞선 “전체전원ON 미승인” 판정은 **이번에 새로 대조한 근거와 이 한정 범위에 대해서만** 대체한다. 검토자가 전원을 켜거나 Pi에 접속하지는 않았다. 새 실행 영수증도 만들지 않았다.

### 바뀐 근거

STATUS의12-07 15:00 추가회신·15:25 결과를 직접 읽었다. 이전 Lv3는 배터리교체 뒤 감시하1회 전원과1회 읽기를 승인했고, 15:25에는 실제부팅·12.37V·팔/바퀴 자동torqueON·launch/팔도구0이 기록됐다. 특히 후속 Lv3는 **“팔이 지금처럼 받침에 놓여 있으면 다시 켜는 것 자체는 새승인 없이 가능, 켤 때 손을 뗌, 이후launch/펴기/시험은 새승인”**이라고 구체적으로 회신했다. 이 기존 범위와 사용자 최신의 **OFF·접힌지지안정·미로밖·아무도 사용안함**을 함께 반영한다.

12.37V는 당시 무부하값이며 현재배터리측정으로 쓰지 않는다. 이후12회 원주 등은 STATUS에 사용자 직접결정 실행으로 구분돼 있어 이번 이동/팔승인의 근거로 사용하지 않는다. F1의 자동토크ON·부팅goal미확인·과거낙하 원인미확인은 여전히 사실이다. 이번 판정은 goal이 안전하다는 코드인증이 아니라 위 기존전원범위와 최신지지상태에 근거한 **감시된1회 사건**이다.

### 승인된 정확한 범위

1. 이미 받은 사용자 지지/주변/이상없음 확인을 사용한다. 같은 손상·나사·혼·커넥터·라벨 질문이나 사진/손지지/snapshot을 반복 요구하지 않는다. 그 뒤 새손상·배터리경고·받침불안정이 보고됐다면 시작하지 않는다. 팔/차체가 움직일 수 있는 주변을 비우고, 사용자는 팔가동반경 밖에서 접근가능한 전원스위치로 직접 **ON1회**만 한다. 받침은 유지한다.
2. 예상밖 움직임·떨림·LED/배터리 이상·받침이탈·자동주행/펴기 징후면 접근가능한 스위치로 **즉시OFF, 재시도0**. 움직이는 팔을 손으로 잡거나 목표자세로 밀어 맞추도록 안내하지 않는다. 이상을 정상부팅으로 간주해SSH 조회를 계속하지 않는다.
3. 정상으로 관측될 때만 `hostname -I` 및 SSH의 **boot ID/uptime·프로세스·자동서비스 상태·저장설정/실행파일 버전 읽기**를 수행한다. 목적은 현재boot/autostart 경로를 밝히는 것이다. shell 진입자체에 자동launch 부작용이 없는 기존 경로를 사용하고, 예상밖실행기가 자동기동되면 구동명령을 추가하지 않고 그사실을 보고한다. 프로세스 이름으로kill하거나 서비스설정을 바꾸지 않는다.
4. **launch/restart·ROS goal/initialpose/robot_task/cmd_vel/팔 publisher·SDK/serial snapshot·토크/펴기/접기·영점/한계/설정/firmware변경 모두0.** 현재ACK가 없다고 old값·가짜ACK를 채우지 않는다. 전압/관절을 읽으려SDK도구를 덧붙이는 것도 이번범위밖이다. 제안된 observe_real_test.py는 아직 구체검토하지 않았으므로 그파일의 실행승인까지 포함하지 않는다.
5. 읽기는 짧게 수행하고 **2분 이내에 현재부팅/자동실행 관측과 실제움직임 유무를 보고**한다. 그사이 추가조작/다음동작을 자동으로 시작하지 않는다. 종료 때에도 접힌지지가 그대로 안정적이고 움직임이 없으면 기존 승인된 정상종료→OFF 절차로 마무리할 수 있다. 이상OFF 후 재ON은 이번1회범위에 포함하지 않는다. 부팅·ON/OFF·관측시각과끝상태를 남기고, 연결실패는unknown으로 보고하며 추가재부팅하지 않는다.

새 부팅에서 팔/바퀴torque가 켜질 수 있어 “구동쓰기0”은 **운영자가 SDK/ROS로 구동요청을 추가하지 않음**이라는 뜻이다. firmware가 torque를 쓰지 않는다는 뜻으로 기록하면 안 된다. 사용자가 실제스위치를 켜기 전 자동실행된 것으로 간주하지 않으며, 실행뒤결과도 직접 관측한 것만 남긴다.

**이1회 뒤에는 결과를 검토하기 전 이동/펴기/팔집기·기존launch 재개 없음.** OWNER25와DEMO59 순수시험이 실물준비를 증명하지 않으며, 실제adapter/전체외곽/경로·실제ACK 검토는 별개다. 이 회신을 시연시각 때문에 실제주행까지 포괄하는 승인으로 사용하지 말 것.

---

# 전원만 켜기 추가 질문 — 실제 시작절차 판정 (2026-12-07)

**현재 로봇 전체의 전원ON은 이 회신에서 승인하지 않는다.** 사용자 확인인 “Pi OFF·접힌 팔이 차체/받침에 안정적으로 기대어 있음·미로밖·아무도 사용 안 함”은 받아들이며 손지지/사진/반복snapshot을 다시 요구하지 않는다. 다만 그 지지는 OFF 상태의 중력 안정 근거이며, 부팅 뒤 미확인 모터goal로 토크가 생기지 않는다는 근거는 아니다.

로컬 `FW_GOAL_SYNC_AUDIT.md`의 F1/§설계영향을 다시 읽었다. 후보 firmware는 begin에서 팔/바퀴 토크를 자동ON하며 과거 read1도 이에 부합했다. 탑재본 동일성·전원 직후 servo goal은 미확인이다. 즉 launch/SDK/펴기 명령을 수동 실행하지 않아도 **전원 투입 자체가 actuator 사건일 수 있다.** 부팅 시 서비스/자동launch가 꺼져 있다는 현재 근거도 아직 없다. `hostname -I`와 파일/프로세스 읽기는 그 뒤의 읽기 동작일 뿐, 앞선 부팅을 무동작으로 바꾸지는 않는다.

따라서 “사용자가 전체전원만 켬→hostname -I→읽기”를 **순수 읽기/무구동 절차로 승인하지 않는다.** 알려진 boot 목표/토크·자동실행 계약이 확인된 별도 시작절차 또는 **이미 검증되어 있는 Pi 전원과 actuator 전원의 독립 경로**가 있어 OpenCR/모터가 켜지지 않는다는 근거가 있을 때 그 구체 경로를 따로 판단해야 한다. 지금 새 배선분리·장치탈착·firmware 변경을 즉석으로 하라는 요청은 아니다.

Pi가 그런 검증된 비구동 경로로 별도 기동된 상태라면 `hostname -I`·저장설정·프로세스 정보 읽기 자체는 허용된 근거수집 범위다. 이 조건의 존재를 현재 확인한 것은 아니므로 아직 켜 달라고 안내하지 말 것. 승인된 실제 adapter가 없는 점도 그대로다. 지금 가능한 일은 PC에 이미 있는 로그/설정/코드 검토와 명시적 모의/미실행 시연 준비다. 사용자에게 전원이 필요하다고 반복 요구하거나 이 판정을 토크ON·펴기·바퀴 이동 허가로 쓰지 않는다.

**OWNER O3/O4는 아래 재검토2에서 해소 확인(25시험 통과)했고, 이 전원 보류와는 별개다.** 검토자는 이번에 파일만 읽고 회신했으며 Pi/전원/SDK/실물 접근은 하지 않았다.

---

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

# 긴급 인계 추가 회신 — 2026-12-07 18:48 KST

요청 담당이 전달한 사용자 최신 결정: **로봇을 지금 아무도 사용하지 않으며 시연까지20분**. 원주 담당이 사용 중이라는 과거 전제는 이 보고로 대체한다. 다만 이 메시지 자체를 이동/팔쓰기 승인으로 쓰지 않는다는 요청도 확인했다.

**즉시 결론: OWNER 재검토1은 이미 완료했고 아래 O3·O4 수정 후 재검토 판정이다. 지금 제출된 코드에는 실물 adapter가 없으므로 현재본으로 실제 LLM→Nav2 이동을 승인할 수 없다.** 시연 시간 때문에 이 두 상태기계 결함이나 자세·외곽·출력 소유권 조건을 생략하지 않는다. 기존 simulation 전용 guard를domain23으로 바꾸거나 pc_all --execute로 우회하지 말 것.

### 지금의1회 묶음 읽기 조회

사용자 가용 알림 뒤의 **SDK/serial·토크/구동쓰기 없는1회 현상태 조회**는 앞선 선행근거 수집 범위와 맞는다. 기존 ROS 구독/graph·프로세스/환경·저장된 버전/설정 읽기로 한정한다. launch/controller 재시작·initialpose/goal/robot_task/cmd_vel/arm 발행·auto-home·전원조작은 이 조회에 포함되지 않는다. 새 ROS node/CLI가 actuator publisher를 만들거나 구동 시작 절차를 호출하지 않게 확인할 것.

한 번의 동시 관측에 boot/owner/활성 goal·실행기·launch/driver 버전, raw4관절·그리퍼·부하/hold·센서 생성/수신시각, odom/scan/map→base/camera TF와 pose불확실성·현재 물품관측을 묶고 로그로 제출하라. raw/상태를 제공하는 topic이 없으면 unknown으로 남긴다. 이를 얻으려고 SDK·snapshot/torque 유틸리티를 추가 호출하지 않는다. 사용자 지지를 다시 요구하거나 영점을 새로 맞추지 않는다.

### 실제 바퀴 이동을 검토할 최소 제출물

1. **새 실물 테스트의 구체 파일과 명령 경로**: LLM은 등록한 탐색목표만 고르고 실제 pose/물품 좌표는 측정에서 와야 한다. 바퀴 출력은 새 단일owner bridge→Pi /robot_task만, PC /cmd_vel 직접발행0. 기존 launch/제품 파일 byte 불변. 현재 simulation adapter를 그대로domain23에서 켜는 방식은 불가다.
2. **현재 고정 팔을 포함한 전체 외곽 근거**: 팔을 안 움직인다고 base-only footprint를 써도 되는 것이 아니다. 지금 관측한raw·offset·TF로 차체/팔/카메라/그리퍼/케이블까지의 외곽을 묶고 Nav2 회전·전진 전 경로 쓸기와 연결한다. captureB를drive_v2/R6로 표시하지 않는다. drive전이가 미검토면 전이를 실행하지 않으며, 현 자세 그대로의 경로도 외곽 근거 없이는 승인할 수 없다.
3. **현재 지도/scan 정합·신선한 목표·free path**: 실제 map→base/scan 정합, 새 물품 위치/개체 연결, 경로·현재 수거함3개·저상 장애물에 대한 확인을 제시한다. 저장SLAM 종료pose/모의fixture/LLM 좌표를 실제값으로 쓰지 않는다. armreach를 위해 물품에 바짝 붙이는 동작은 coarse Nav2와 별도다.
4. **실물 owner·취소/terminal·측정zero 계약**: 아래 O3(완료ACK의 경쟁active명령 거부)·O4(측정/그리퍼 freshness 만료)를 수정해야 한다. typed claim만으로 실제ACK라고 할 수 없다. 새 명령 전 독점owner와 현재 측정, 오류/timeout/센서단절/다른owner 시 실제Pi stop경로·후속동작 차단, 자기 goal만 취소하는 경로를 구체 검토한다. “시간이 없으니 timeout을 늘림/zero boolean을 가정”은 근거가 아니다.

위 자료가 갖춰진 **새 파일의 좁은1회 테스트**를 제출하면 그 범위를 별도로 판단한다. 현재 이 회신은 비영점 이동·실물 팔쓰기·실제 실행 영수증을 승인하지 않는다. 안전하게 검토 가능한 코드가 시간 안에 준비되지 않으면 실제LLM 계획·실제 위치/인식 관측·Nav2 경로 preview를 영상으로 남기되 **실제 주행/집기 미실행**을 명확히 표시하는 범위만 준비한다. 새 실제domain shadow도 전역속도/TF/기존bridge와의 단절 검토 없이 켜지 않는다.

집기는 도착 후 새 관측·도달성 검토까지와 실제팔 명령을 구분한다. 현재 captureB→R6 전이/전체 궤적/실제Pi ACK가 없는 상태에서는 **집기 미실행/준비 불가**로 기록하며 기존 R6 gate를 풀지 않는다. 실제 주행이 됐다고 팔쓰기 승인까지 전이되지 않는다.

이 추가 회신은 기존 로봇사용중 전제만 최신 인계로 바꾸며, 아래 O3·O4 및 실제adapter 미준비 판정을 유지한다. 검토자는 Pi조회/구동/코드수정을 하지 않았다.

---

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

# DEMO-OWNER-TEST-CODEX-20261207-01 — 최초 실제 검토 회신

검토자: 사용자 지정 「체크」 Codex. 2026-12-07 15:23 KST 이후 이 문서 작성 turn. 이번 turn UUID는 도구가 제공하지 않아 만들지 않았다. OWNER_REVIEW_REQUEST 원문·owner_review_sha256.json을 `demo_recheck2_codex_20261207/`에 보존했다. DEMO 코어 재검토2와 별도 판정이다.

**판정: 수정 후 재검토.** 실행 없는 순수 계약이라는 구분·항상 actual_publish_allowed=false·SimAck 거부·사람인계 없이 owner 획득 금지·pick 뒤terminal hold 설계는 확인했다. 아래 O1·O2는 로컬 상태/입력 처리의 실제 반례다. 실제 adapter/Pi 조회·실물/원주·driver/launch/영수증 승인으로 사용할 수 없다.

## O1 [P1] 반환한 intent의 target_raw가 내부 active 목표와 같은 list다

`DemoOwner.begin()`은 self.active를 만든 뒤 `command=self.active.copy()`를 반환한다. dict만 얕게 복사하므로 target_raw list는 공유한다. 반환 데이터를 표시/가공한 호출자가 list를 바꾸면 내부 ACK 비교 목표도 함께 바뀐다. plan_sha와 command_id는 바뀌지 않는다.

직접 반례 `owner_repro.py/json`: capture_B에서 drive_v2 전이 목표 `[.8,-.5,.3,-.4]`를 생성한 뒤, 반환 command의 target_raw[0]만 **1.7**로 바꿨다. 그 값의 measured claim은 `candidate/measurement_claim_checked_no_physical_permission`로 처리되어 mode=drive_v2·state=idle이 됐다. 원래 목표와 다른 값인데 내부 target이 같이 변했기 때문이다. 이는 순수 claim 대역이며 실제 명령을 발행하지 않았다.

고정된 승인/검토 계획의 목표를 내부 immutable tuple/불변 command record로 보관하고, 외부에는 독립된 복사본/직렬화만 반환하라. 반환 객체의 중첩 list/dict를 고쳐도 active 목표·plan binding·ACK 판정이 바뀌지 않는 시험을 추가하라. plan hash가 단순 길이64인 문자열인 점도 정리하고, 향후 실제 계획 검증과 별개인 “opaque claim identifier”인지 유효한 SHA256인지 명시할 것.

## O2 [P2] MeasuredAck payload가 dict가 아니면 not_ready/lock 대신 예외가 빠져나온다

`checked()`는 정확히 MeasuredAck 타입인지만 확인하고 payload에 바로 `.get()`을 호출한다. owner_ack/command_ack는 ValueError만 잡는다.

직접 반례: 활성nav command 중 `MeasuredAck(None,10.)`, list, int를 넣으면 각각 **AttributeError**가 밖으로 나가고, state는 waiting_for_command_ack·active도 그대로 남는다. “잘못된 ACK는 모두 거부/잠금으로 정규화한다”는 현재 계약과 다르다. 복구 상태가 유지되는 것이 실제 허가라는 뜻은 아니지만, 호출자가 예외를 삼킨 뒤 후속 정상 ACK로 계속 진행할 수 있다.

payload와 필요한 중첩 필드의 형식을 파서 진입부에서 명시 검사하라. 수신 타입/필드 오류는 의도한 acquisition not_ready 또는 active locked_unconfirmed 경로로 처리하고, 알 수 없는 예외를 성공/default 측정으로 대체하지 말 것. None/list/scalar·누락·잘못된 numeric/sequence·bool 혼입의 회귀를 추가하라. 프로세스 전체 예외를 무차별로 숨기라는 요청은 아니다.

## 실제 adapter 전 추가할 계약 — 지금의 제한을 명시한 채 순수 설계로 준비

1. **mode tag와 검증된 자세 계약을 구분.** 지금 전이 begin은 target_mode 문자열과 target_raw를 호출자가 함께 준다. raw가 그 mode에 속하는지, plan/profile SHA가 그 raw·시작상태와 연결되는지는 확인하지 않는다. 반례에서 `[0,0,0,0]` 도착 claim만으로 drive_v2가 되고 다음nav intent가 candidate다. 따라서 현재 mode는 “호출자가 준 목적 mode의 논리 표지”이며 drive_v2/FCL/R6 인증이 아니다. 이 한계는 요청서가 밝힌 whole-path 미검증과 함께 유지하고, 실제 동작 관문 전에 **검토된 transition descriptor/registry**의 start/end 계약·profile/offset/plan SHA·목표raw를 대조하는 별도 순수 검증기를 붙여야 한다. 기존 한계/guard를 바꾸라는 요구가 아니다.
2. **idle에서도 owner/boot/lease 변경을 관측·철회.** 현재 owner_ack는 acquisition 상태에서만 동작한다. idle에서 새 boot claim을 넣으면 reject/not_acquiring_owner이지만 state는idle이고 다음nav intent는candidate다(`owner_repro.json`). begin에는 now/새ACK 입력도 없다. 순수 intent만 내는 현재 코드에서 실제 발행이 열리지는 않지만, 이 상태만 실제 owner유효성의 근거로 쓰면 안 된다. 다음 계약은 acquired 전 상태에서 fresh status/owner-loss/boot-change를 처리하고, 새 command 전 freshness·lease/session/generation/독점성을 다시 확인해야 한다. timeout으로 다른 owner를 획득하지 않는다.
3. **측정 claim의 실제 출처·시간/세대.** MeasuredAck dataclass와 source='measured_ros'는 인증이 아니다. received age·source_age_s·generated_t·accepted_t를 미래transport가 어느 clock/boot에서 검증하는지, 지연/재전송/연결 재개 시 어떤 generation이 무효화되는지 정해야 한다. command UUID/plan과 실제 Pi 수락시각·명령 이후 측정·terminal/zero/hold가 연결되어야 한다. wheels_zero/arm_hold boolean은 향후 실제 연속 측정 근거를 참조해야 하며 그 자체로 정지 인증은 아니다.
4. **nav/pick 결과별 실제 의미.** 현재 nav 완료는 arm hold raw와matching command claim을 검사할 뿐 실제base 목표map pose/불확실성·도착을 검증하는 모듈이 아니다. pick도 load='held'만으로 집기 성공을 검증하지 않는다. Nav2 coarse 도착/마지막 정밀 접근/실제gripper 유지·놓침 감지는 각각 독립 근거가 필요하다. 모든 미확인 결과는 이후 주행/open/home/자동retry 금지·hold로 끝낸다.

O1·O2는 현재 순수 코드 수정/재검토 대상이고, 위1~4는 실제 adapter 전에 채워야 할 후속 계약이다. 조건 없는 실물 readiness를 현재 owner 객체에 부여하지 말 것.

## LIVE_TEST_DESIGN의 순서

문서의 큰 순서인 **owner/ACK 순수 계약 → 자세 전이·전체 외곽 검증 → 새 test namespace/bridge/Pi endpoint/격리 launch 구체 검토 → 원주 종료·사람 인계 뒤 별도 실제 범위**에 동의한다. 다음 구현은 O1·O2와 위 mode/owner freshness 검증을 포함한 순수 대역 시험으로 한정한다. 기존 원주 owner를 조회/방해하지 말고, 원주 담당 및 ARM-SMOOTH/SDK 담당의 실제 검토 결과를 읽어 의존성을 확인한다. 프로파일/영점 재설정·반복 snapshot·손지지·driver 수정·실물 동작은 요구하지 않는다.

실물 handoff 뒤의 관측은 기존 회신대로 필요한 current boot/owner/launch/mode·raw/그리퍼/부하/바퀴0·TF/캘리브레이션/지도정합을 묶은1회 신선 근거로 설계한다. 아직 이 단계에 도달하지 않았다. 현재 계약은 전원/토크 실패·실물전체 충돌·제동거리·publisher 인증·기구 hardlimit을 검증하지 않았다는 한계를 유지한다.

## 실행·증거

owner **12/12, .001s, exit0** 직접 통과. 별도 코어59와 분리했다. 위 중첩변이·malformed payload 반례 및 추가 mode/idle 관측 사례를 직접 실행했다. 읽은 파일은 demo_owner_contract.py/test_demo_owner_contract.py/OWNER_REVIEW_REQUEST.md/LIVE_TEST_DESIGN.md와 owner_tests.log/해시다. owner 제출SHA 전부 일치, 코드 변경 없음.

증거: `demo_recheck2_codex_20261207/{owner_review_sha256.json,owner_tests.log,owner_repro.py,owner_repro.json,LIVE_TEST_DESIGN.sha256}`. 모든 반례는 순수 fixture/claim이며 실제ACK·receipt로 쓰지 않는다. 제품·기존문서·Pi·domain23·원주·serial·GPU 실행/수정0.

다음: O1·O2 수정 후 같은 OWNER ID로 재검토 요청. DEMO 코어 잔여 해소가 이 owner 초안의 승인으로 전이되지 않는다.
