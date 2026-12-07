# 사용자 직접 실행: R6 전환 → 촬영 준비 (v12 단계별 승인)

지금 Pi는 꺼져 있고, 이 문서를 만들면서 원격 실행하지 않았다. Lv3 turn01a23b1a-6b24-7e41-9b86-b11905f79550에서 복사·verify·snapshot·release만 승인됐다. start-inspect/launch/토크ON/원주는 아래 승인 명령에서 제외한다.

이번 로그로 확인한 것: audit와170시험·고정home 몸마스크 compare는 성공, v8 inspect는센서수신 성공. 하지만구형팔실행기였고저장namedpose는없다. 구형default home의 q3=.7과측정logical≈.723이거의맞으므로기존영점변경보다구형자동home를배제한다. 직전 별도 SDK READ에서도토크ON관측; Pi전원OFF를팔모터OFF라고간주하지않는다.

실물 선행순서:
1. 팔과차체를받치고Pi전원/WiFi만켠다. 예전 ~/pi_all.launch.py는실행하지않는다.
2. 새배포폴더의 verify로22개코드와SDK sidecar를검사한다. 홈파일/원본repo는덮지않는다.
3. snapshot은토크/영점/목표변경없는읽기다. 결과 raw/logical/그리퍼범위를확인한다.
4. 범위밖이면자동home/jog/zero로복구하지않는다. release는사용자가SUPPORTED를입력한경우에만ID200 주소149·199에0을1회씩쓴다. 시간초과/응답불명확이면다음통신없이정리하고, 두ACK와두OFF flag 모두확인된 `manual_reposition_allowed:true`일때만수동재배치한다. 실패/부분성공이면중단,강제수동이동·재시도하지않는다.
5. 토크OFF가확인된상태에서기존에선택한카메라시야방향(앞바닥부터넓게)에맞게팔을받쳐배치한다. 실제값은snapshot으로재측정하며수치를창작하거나파일에가짜home/ready/reach를써넣지않는다.
6. start-inspect는HOLD확인을받고새READ로범위검사후에만새R6 bringup을시작한다. **하드웨어토크ON·현재위치목표전송이있다.** auto_home=false, arm_motion_enabled/calibration_confirmed=false;팔·집기·원주는미허용. source환경은자식에게만적용하고Pi기존프로파일8/38/설정·OpenCR교정을보존한다.
7. 새 arm_status가frame profile r6-logical-v2와auto_homefalse를보이는지확인. RSP만보정topic/SDK TF·실물카메라시야대조/실측capturepose·새mask·전체팔yaw허용범위와외곽검증자료를수집한다. 필요home는현재실측값만metadata로저장하고변경시승인무효화/중계latch를따라재시작한다.
8. 완성검토된 capture schema v3 profile에는실측capture_pose_logical/그리퍼·joint1허용범위·K/TF·mask/전체외곽·6verified flag·URDF SHA가필요. 사진/측정없이true/반경숫자를채우지않는다. Pi도같은profile SHA와q2~4고정/yaw범위를명령직전에검사한다. 촬영준비orbit_ready와집기motion_ready를분리해ready/reach미저장만으로촬영을막지않되집기gate는유지한다.
9. 이자료확인후정확한 `--execute` 원주명령을발급한다. 지금은프로파일이없어실행불가다. 영상/이미지저장은실제원주에서만진행(사용자정지촬영취소유지).

승인 명령(각 단계 성공을 확인하고 다음 단계 실행):

```bash
# PC, Pi 전원/Wi-Fi 준비 후. 목적지 새 폴더이며 기존 파일 교체 없음.
cd ~/waffle-mpx-lyrical
ssh pa23@pa23.local 'test ! -e ~/p3_capture_release_v12_20261203 && mkdir ~/p3_capture_release_v12_20261203'
scp artifacts/pi_capture_release_v12/*.py artifacts/pi_capture_release_v12/*.json pa23@pa23.local:~/p3_capture_release_v12_20261203/
```

```bash
# Pi 터미널 (직접 SSH 접속)
source ~/waffle-mpx-lyrical/install/setup.bash
cd ~/p3_capture_release_v12_20261203
python3 -B r6_pose_operator.py verify
python3 -B r6_pose_operator.py snapshot
# 필요한 경우에만, 팔을받치고SUPPORTED 직접입력
python3 -B r6_pose_operator.py release
# off확인후손으로배치하고다시측정. 범위실패면여기서멈춘다.
python3 -B r6_pose_operator.py snapshot
```

한덩어리로붙여넣고실패다음단계를자동진행하지않는다. 부팅당읽기상한6회/토크OFF상한1회이며operation_approval.json의단계승인·고정manifestSHA가맞아야실행된다. 각프로그램은reports/에별도영수증을저장하며에러면그결과로검토한다. 이전마스크파일두개는PC에그대로보존한다. 90도실제회전기록없으므로compare합격을새전체yaw스윕증거로과장하지않는다.

진단 한계: 외부 감독이 SIGKILL로 종료한 exit -9는 timed_out:false로 표시될 수 있다. status failed/manualfalse는 유지되며 이 경우 중단한다. 실패 결과를 성공으로 읽지 않는다.
