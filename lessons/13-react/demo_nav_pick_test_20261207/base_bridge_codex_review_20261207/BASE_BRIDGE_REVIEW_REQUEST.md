# DEMO-BASE-TEST-CODEX-20261207-01 — 새 실제 코드 후보, 실행보류

목표: 미로밖·비적재·고정촬영B팔로 **실제LLM → 등록된 실측odom목표1개 → scoped Nav2 → Pi orbit leased protocol → 연속측정정지**. **집기/팔전이/운반은 아직없으며이파일에포함하지않음**. 실제현재는접힘,새READ검토대기다. 코드가있다고현재B/ready로간주하지않는다.

새코드후보:
- live_base_bridge_test.py: 별도reviewer작성source-bound single-run permit없으면ROS생성전거부. actual23만. LLM은실측scene의zone1개만선택,좌표/모터생성없음. scoped action UUID를GoalLedger로보관,late acceptance와정확자기goal취소경로재사용. /robot_task에 **orbit_probe/orbit_twist/orbit_stop**만,.3slease,≤.04/.15,역주행거부. PCcmd_vel/arm publisher없음. Pi responder nonce RTT·boot·instance·wrapperhash·sensor generation/receipt계산+rawhold/offset/grip/fault/idle,응답sourceGID/robot_task유일성·Pi cmdvelsourceGID변경을매loop확인. 처음probe뒤freshsource연속정지창.5s,종료stop뒤생성된표본만정지창인정,terminal/zero미확인시재시도/다음goal없음. 최초실제런타임통합시험없음.
- live_gate_test.py: full circle swept path 각셀known-free 검사, unknown/outside차단,팔.01/그립.001 변화lock. causal source시간구간으로정지창과간격보수적검사. 정지후이전표본/duplicate/센서중단/바퀴움직임이정지창을만들지않도록시험. 정확currentradius/몸/손가락/카메라/케이블/관절허용편차/TF와userlow/highobstacle확인근거는실측permit전필수,현재그근거없음.
- local_nav_drive_test.launch.py + make_local_drive_params_test.py + single_goal_no_recovery_test.xml: 새unique scope의Nav2만. 기존RPPyaml읽기→명시wholearmradius외접16각형+padding.03,전진.04/회전.15,odomframe/mapserver,기존A/B/C와map→odomTF없음. 속도출력모두scope안,bridge자체는launch에없음. BT recovery/후진/자동복귀없고ComputePath→FollowPath1회. scope중복/감독PID/실제liveROS단절검사는아직실행자료없음. actual23 launch미승인.
- pi_demo_fixed_arm_test.launch.py: 별도새Pi launch. 기존runtime/PiArm/PiExec/profile정확SHA·기존v2t패키지해석확인,기존실행기부재를검사한뒤기존capturebringup+originalexec/cam/frames를읽기재사용, **originalPiArm 대신 새생산자wrapper1개**. 기본auto-homefalse,기존motion/calibration스위치와R6/captureguard그대로. 기존launch병행금지,펴기/집기노드없음. 이는실제executor/driver를켜는후보이므로코드불변이실행승인아님. actualsource모듈r6_pose_operator가runtime에없을가능성등도actual읽기확인전unknown으로차단해야함.

시험 bridge_tests.log **16개**(fixedarm12+bridge4)순수대역. 기존LIVE24/OWNER25와별도다. 전체ROS통합/실물에대한시험수아님. permit/실제영수증생성0,Pi새파일복사/launch/구동0. 실제필요근거미확보를감추지않는다. 원본snapshot실패/새READ후보는별도OWNER회신이다.

요청: 이새실제후보의코드·출력·실패경로검토,수정지적을새 BASE_BRIDGE_REVIEW_RESPONSE.md에작성해달라. 지금물리실행허가는아직요청하지않는다. 기존파일/launch/SDK/firmware/영점/원주/데이터변경0. 실제가준비되지않으면사용자에게그대로알리며모의로그재생영상도실물로표시하지않는다.
