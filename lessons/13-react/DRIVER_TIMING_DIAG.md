# controller_manager 경고 진단 — 적용 전 검토용

현재 확인: 50Hz 목표(20ms) 대비 약13.8Hz 상태 갱신. 실제 로드된 ELF에 기존 절감 로직 존재.
정지 표본의 arm/gripper reference 변화0, WARN의130ms가 모든 주기를 뜻하지 않음.
소스/바이너리 존재만으로 실제 read/write 분기별 소요시간을 확정할 수 없어, 아래 계측으로 원인을 분리한다.

## 준비된 것

- `pi_driver_timing_probe.patch/json`: 기존 두 소스의 SHA 기준, 명령값/에러반환/HB100ms/refresh1000ms 불변.
- read_all/HB/wheel_write/joint_write/gripper_write/write_total에 calls/failures/mean/max 집계, 5초마다 보고 순번 포함 로그.
- previous_report_us는 직전 집계 로그 출력 소요시간. write_total은 **성공한 write의 로그 이전 구간만**이며 controller_manager 전체 Write와 같지 않다.
- component 실패도 count에 남는다. 하드웨어 오류 뒤 프로세스가 끝나면 집계 로그가 추가로 나오지 않을 수 있고, 기존 ERROR 로그를 함께 본다.
- controller update·스케줄링 전체를 계측하는 패치는 아니다.
- `/tmp/p3-probe-build` 복사본 로컬 빌드 통과:1패키지4.07초. 원래 추적파일에는 적용하지 않았다.
- `prepare_driver_probe.py`: Pi 원본 해시검사·기존5개변경백업·git diff보존→새 폴더에 hardware 소스복사/계측패치→별도build/install.
  컴파일 병렬도는1로제한하고,ros2_control_node가실행중이면제어지연악화를피하려빌드를거부한다(그프로세스는중단하지않음). 현재 실행 라이브러리/원래 checkout/install은 덮어쓰지 않고 OpenCR 오른쪽 바퀴 교정도 Pi 사본 그대로 유지한다.

## 사용자 준비 단계 승인 / 활성화는 미승인

「Lv3 검토」 turn01a2364e-18f2-7553-ba7d-25fe68af33af: 새 진단 폴더 복사·해시일치시 사본/백업/패치/분리빌드까지 승인. 새 overlay 활성화·재시작·토크 활성화·15초 계측은 미승인. 준비 도구는 실행중컨트롤러가있으면더엄격히빌드거부한다.

## 사용자 적용 절차 (1~2 준비만 승인, 3 이후 별도 검토)

1. PC에서 아래3개파일을 Pi의같은새폴더에복사: prepare_driver_probe.py, pi_driver_timing_probe.patch, pi_driver_timing_probe.json.
2. Pi의새터미널에서기존설치환경source후prepare_driver_probe.py실행. **현재pi_all/모터상태는건드리지않음**.
   기준SHA불일치면아무패치도적용하지않고중단한다. 기존수정의동시변경도보호한다. 패키지다운로드없음.
3. 빌드완료뒤에도즉시재시작하지않는다. 사용자팔지지·현재자세확인·검토된시작절차가필요하다.
4. 재시작검토를받으면사용자가팔을받치고기존launch를Ctrl+C로끝낸다(토크OFF).
   기존환경과새overlay를source한새터미널에서 **extras:=false인bringup만** 켠다. 이로써pi_arm_exec 자동home·pi_pick·바퀴실행기를시작하지않는다.
   다만하드웨어초기화자체는현재관절/그리퍼목표와0바퀴명령·토크ON을보내므로무동작을보장한다고말하지않는다.
5. /proc의해당ros2_control_node PID/maps가새overlay 라이브러리를로드했는지확인한다. 기존바이너리를계속쓰면측정하지않는다.
6. 바퀴/팔명령없이정지상태15초간 IO_TIMING과기존경고를수집한다. no status packet(시작IMU원래1회와구분),controller비활성화,예상밖움직임·통신오류면사용자정지/팔지지.
7. 시간/호출수를근거로원인별수정안을재검토한다. 단순loggingOFF는해결로치지않음.

이문서의4~6절은절차설계이며현재사용자실행명령이아니다. 현재구형full pi_all의자동home을그대로재시작하지않는다.

## 복원

원래checkout/install을바꾸지않으므로계측launch를종료한뒤overlay없는새터미널에서기존설치만source하면원래라이브러리를선택한다.
원래full launch 재시작도R6/자동home검토조건을따른다. 기존코드에gitreset/checkout을실행하지않는다. 진단폴더와로그는지우지않고남긴다.

## 다음 수정 후보와 검증

- 실제처리량에맞춘update_rate: 불가능한주기를요구하는문제는바로잡지만odom/제어주기·정지지연에영향. 실측분포로결정하며경고만줄이려임의5Hz등으로내리지않음.
- refresh분산: 같은cycle에팔/그리퍼쓰기가몰리는경우에만효과. 1초갱신/heartbeat여유를보존하고명령변경은지연시키지않아야함.
- serial왕복감소: 각goal과실행트리거가별도왕복이라원인이면통합쓰기/펌웨어설계확인이필요. 오류응답·목표전달보장과OpenCR교정보존이필수.
- 지금은위후보의효과를확정하거나실물해결완료라고주장하지않는다.
