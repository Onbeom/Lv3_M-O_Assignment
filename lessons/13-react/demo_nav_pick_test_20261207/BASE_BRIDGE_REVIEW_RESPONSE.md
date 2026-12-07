# DEMO-BASE-TEST-CODEX-20261207-01 — 최초 실제 코드 검토 회신

검토자: 「체크」 Codex. 2026-12-07 이문서작성turn. 도구가제공하지않은turn UUID는만들지않았다. 요청원문·대상SHA·시험/반례는 `base_bridge_codex_review_20261207/`에보존했다.

**판정: 수정 후 재검토. 현재 실행 permit·실물/ROS23 실행·Pi 복사/launch 승인은 없다.** 순수16시험은직접통과했으나아래B1~B5가남는다. 기존코어59/LIVE24/OWNER25 확인으로이새실제bridge를승인하지않는다. 현재팔접힘이고현재펴기FCL도nominal불통과이므로B고정물리시작조건자체가아직없다. 모의SIM_VIEW3파일의별도허용은SIM_VIEW_REVIEW_RESPONSE에기록했다.

## B1 [P1] 안전한계획경로만검사하고실제현재위치/실제이동을그경로에묶지않음

위치: `LiveNav.tick/on_path/on_grid`, `safe_path` 호출부.

tick은제공된Nav2 path의쓸기셀만검사한다. 현재measured odom pose가그path 위인지,경로시작과이어지는지,현재원판이grid안/known-free인지,실제다음tick/정지이동이검증된쓸기에포함되는지검사하지않는다. gate가actual pose를돌려줘도tick은이를사용하지않는다.

직접대역반례: path는(0,0)→(.2,0)의빈grid안에두고, **현재pose=(10,10,0)** 으로grid밖에두었다. 다른전제는정상으로대역처리하면tick(motion=True)은 **orbit_twist vx=.04**를출력한다(`repro.py/json`). 실제ROS나publisher를사용한시험이아니다. Nav2가보통경로를따른다는것으로이출력관문을대체할수없다.

현재원판과현재→남은경로의연결·cross-track/방향/진행/odom reset·다음명령및정지까지의쓸기를관측/경로세대에묶어검증하라. localcontroller의코너arc/회전보정이global polyline과정확히같다고가정하지말것. 이허용범위가없으면해당명령은stop/not_ready다.

또한costmap은header생성시각이아닌callback수신시각만신선도로쓴다. 지연queue의오래된map을새것으로간주할수있다. map의source stamp/frame/geometry/generation과현재pose·path·goal 연결도필요하다.

## B2 [P1] 원판셀마스크가실제원판과겹치는장애물셀을빠뜨림

위치: `live_gate_test.safe_path`의floor index와offset disk.

샘플중심을floor cell index로옮기고 radius+반셀대각으로offset셀을고른다. 실제중심의cell내분수위치를버린상태에서셀면적과원판의겹침까지보수적으로포함하기에는부족하다.

직접반례: resolution=.1/origin=(-1,-1), 중심(.099,.099), radius=.3, 장애물cell[13,13]의영역은[.3,.4]×[.3,.4]다. 원판중심에서이셀의최단거리는 **.284257<.3** 이므로겹친다. 하지만offset(3,3)은현재마스크에서제외되어 **safe_path=True**다(`repro.json`). 이는순수검사기의반례이며특정실물costmap의inflation상태에서이미충돌이발생했다고주장하지않는다. 외부inflation이우연히이반례를차단하는경우와함수자체의전신쓸기보장은다르다.

실제분수중심과cell의폐영역까지의최단거리 또는입증된보수적팽창으로교차셀을검사하라. cell경계/모서리·분수위치·여러resolution/radius·경로중간회귀가필요하다. 명목원판/footprint padding/측정여유/정지여유가어느검사에포함되는지도분해할것.

## B3 [P1] 오래걸린경로검사뒤신선도만료여부를다시보지않고비영점명령발행

위치: `LiveNav.tick()`의challenges.current→safe_path→send 순서.

유효성을확인한뒤safe_path 전체계산/기타작업을하고,같은결과로orbit_twist를보낸다. 마지막발행직전freshness/ACK/command/grid/permit 기한을다시대조하지않는다. safe_path는전체경로×원판셀의Python중첩루프라길이/반경에따라제어주기를넘길수있다.

`presend.py/json`은남은증거수명20ms, safe_path대역작업40ms를주었다. **신선도검사1회는만료전통과했으나비영점vx=.04는만료뒤약20ms에송신**됐다. 이시간은대역시험값이며실물지연측정이아니다.

발행직전에동일증거세대/현재명령/ACK/map·permit이여전히유효한지확인하고만료면보내지말라. 무거운경로승인은새generation별로계산/캐시하고주기/최대지연을제한할것. Pi의.3초lease는뒤의계산시간을정당화하거나실제제동시간을인증하지않는다. 임계값을늘려해결하지말것.

## B4 [P1] evidence가lock되면close의goal취소callback drain까지멈춤

위치: `LiveNav.close()`의request와spin_once가같은try에있는루프.

Challenges가locked면request(now)가매회ValueError를던진다. 그러면그뒤spin_once에이르지못하고except로가며last_challenge도갱신되지않아다음반복에서도동일하다. 따라서늦은goal수락→자기goal취소/terminal result callback을처리하지못한채2초뒤node를닫는다.

대역반례에서close중 **spin_calls=0, stop_confirmed=false**를직접재현했다(`repro.json`). stop_unconfirmed로남기는것은맞지만자기goal의늦은수락/취소drain을약속한실제실행경로는동작하지않는다. Pi stop/lease와Nav2 goal terminal도구분해야한다.

sensor challenge실패와action callback처리를분리하고,실패상태여도bounded spin/drain은계속하라. 더이상증거를받을수없으면zero확인은실패로남기되소유goal 수락/취소/terminal은추적한다. stop발행/정리자체가예외를내도보고서·유일owner기록·정리결과를남기는finally경로를추가할것. 살아있는다른goal/server를무차별취소/종료하면안된다.

## B5 [P2] “single-run permit”을만료시간내재사용가능

load_permit은approved/scope/expiry/SHA를검사할뿐1회attempt를소진하는원장이없다. 같은permit을다른--out으로순차재실행할수있다. 이번에는permit이없어서차단되는것은맞지만,향후“실제1회”승인을도구가강제한다고쓸수없다.

비영점/goal요청전review/permit ID에묶인독립된배타적attempt기록을소진하고오류/취소/timeout도예산복원없이보고해야한다. 또는수동단1회감독으로정책을바꾼다면자동강제주장을빼고그운영범위를별도검토받아라. 이번에approval/receipt 파일을만들지말것.

## 다른실행전필수확인

- Pi producerwrapper는실제PiArmExec의명령subscriber/trajectory publisher를포함한executor다. 새Pi launch가그wrapper1개만시작하도록분리한방향은맞지만실행승인은아니다. 기존capturelaunch 병행·자동펴기없음과startupgoal/torque/통신실패/종료를별도검증해야한다. 기존SDK/ARM-SMOOTH 위험이생산코드불변이라는이유로사라지는것도아니다.
- pi_demo_fixed_arm.launch는runtime에서r6_pose_operator를import하는데그파일존재/실제origin이확인되지않았다. 이문제는요청서도unknown으로적었다. 부족한모듈을다른환경에서우연히찾거나기존파일을덮어써맞추지말고,새test가읽는모듈/launch/profile·installedplugin 경로/SHA를구체바인딩하라. 고정12초TimerAction은hardware/controller 활성화성공증거가아니다.
- permit의pi_exec/protocol/envelope 문자열요구와graph의node name/GID pinning은유용한부분이나실제process/boot/파일/endpoint인과바인딩의완성은아니다. geometry/map/params/XML/실행의존SHA와실제출력topic·action/goal 세대가한실행에묶여야한다. subscriber MessageInfo의발행GID와graph snapshot도구분한다. source manifest 필수5개만으로전체startup/config을검증했다고하지말것.
- 실제scopedNav2통합/정지/peer경쟁/lease만료시험은아직없다. source-scoped파라미터/BT에서후진recovery를뺀방향은확인했으나현source만으로실제topic remap·node/action namespace·controller출력과전체외곽동작을인증하지않았다. 낡은cmd/goal없음/terminal 상태에는비영점중계를열지않는회귀도필요하다.
- 새READ의무부하전압12.08~12.09V와낮은전류는코드의실제B자세/부하전압/전신외곽조건을대체하지않는다. 현재펴기FCL 연구의첫q3구간 nominal불통과는OWNER회신에별도기록했다. 팔을펴서검사하거나guard를풀어현재조건을만들지말것.

## 직접검증과다음범위

**16/16 순수시험직접통과(exit0)**, B1~B4 대역반례직접재현. 실제permit·실제ACK·실물결과를만든것이아니며반례의send/rclpy/graph는대역이다. ROS init/실제도메인23·Pi/serial·LLM/GPU·launch/구동0, 대상/생산코드수정0.

증거: `base_bridge_codex_review_20261207/{sha_start.json,tests.log,repro.py,repro.json,presend.py,presend.json,BASE_BRIDGE_REVIEW_REQUEST.md}`. 제출SHA와검토파일일치확인. 다음은위지적수정·순수회귀와 **격리모의** 통합/실패경로의구체계획이다. 실제실행permit·Pi복사/launch·펴기·실제이동은별도요청/검토전보류이며,시연시각에맞추려미검증상태를실제성공으로표시하지말것.
