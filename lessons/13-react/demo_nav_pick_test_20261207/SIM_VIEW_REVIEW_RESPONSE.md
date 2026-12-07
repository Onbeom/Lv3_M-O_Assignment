# SIM_VIEW 새3파일 검토 회신 (2026-12-07)

검토자: 「체크」 Codex, 이 문서 작성 turn. 정확한turn UUID는 도구에없어만들지않았다. **판정: 아래SHA의3파일을이용한격리모의1회(선택적RViz포함)실행을승인한다. 실물BASE/팔/전원/SDK승인과무관하다.** 검토자가실제GUI/ROS/LLM을새로실행한것은아니다.

- `run_interactive_simulation_test.py`: `00b7055de0240b522ac5a15b702a12913dcdde9f25ece5ef37a3a4fd167a188a`
- `simulation_robot_view_test.py`: `aa987440809901008ae6e24824582c1fa2e606b70538fb43b380ea985e1b56a9`
- `simulation_view_test.rviz`: `200e51d5dada830723062ec8d50bbbde998246a408ade43f57b387053aebffa5`

## 확인

- 기존Supervisor의77/78·LOCALHOST/loopback·remote peer제거·선입장거부·소유token/PID/starttime/domain 정리를그대로재사용한다. 별도nav root가manifest에등록된뒤visual observer를시작하며, visual도ROS초기화전에simulation_environment/verify_supervisor를통과해야한다. domain23/Pi·기존노드를종료/변경하는코드를찾지못했다.
- 실제cachedLLM의텍스트계획→기존Nav2 mock pipeline에만연결한다. 실제물품위치/집기ACK가합성이라는출력/manifest구분을확인했다. mission worker240초제한/지원process조기종료검사/자기process정리가있고자동반복/모델설치경로는없다.
- visual node는mock/odom을읽어Marker.CUBE만`/demo_visual/robot`에낸다. cmd_vel/robot_task/action/initialpose/arm publisher는없다. RViz설정은Map/Path/Marker/Scan 표시와 **MoveCamera도구1개뿐**이고Goal/InitialPose도구가없다. Python2파일구문compile·RViz YAML파싱/도구목록을직접확인했다. GUI실제구동·시각품질/그래픽의존성은이번에시험하지않았다.

## 정확한 실행/표시 범위

1. **비어있는domain77 또는78 하나에서1회**, 변경없는Supervisor preflight/cleanup을거쳐실행한다. 기존사용중이면거부하고다른사람노드를죽이지않는다. --view는DISPLAY가실제로있을때만쓰며그렇지않으면GUI없이모의로실행한다. 실제domain/peer로바꾸는옵션을추가하지않는다.
2. 기존cached모델/현재환경만사용한다. 새모델/패키지다운로드·Ollama/시스템재설정없음. GPU를쓰는Isaac렌더/학습등과경쟁하면그작업을임의종료하거나병행강행하지않고GUI/모의실행을보류한다.
3. 이프로그램은**실제LLM·실제Nav2가동작하는모의차체데모**이며실물영상이아니다. 런타임GUI와이전로그재생영상도구분한다. Marker는차체단순상자이며팔/외곽/물리주행인증이아니다. 물품/집기ACK 합성표기를영상/발표에서도유지한다.
4. 현재RViz의SIMULATION명칭은Displays패널라벨이고viewport에항상고정된텍스트overlay는아니다. 녹화/공유할때는**모든프레임에 “SIMULATION / 실물 미실행·인식/집기 합성” 표시를확실히남기고**패널을감추거나화면을잘라표시가사라지지않게한다. 별도로그재생MP4에는REPLAY표시도유지한다. 터미널의최초1줄출력만으로영상의상시표시를대신하지않는다.
5. 종료뒤mission_result의status/planner.source·physical_demonstration=false·합성provenance와cleanup.remaining=[]를보관한다. runner error=null만으로집기/미션성공을보고하지않는다. GUI/지원프로세스실패는모의실패로보고하고실물결과로바꾸지않는다.

이3파일이외기존코어의동작을새로승인하는회신은아니다. 실제BASE브리지후보는별도검토중이며이모의승인으로현재접힌팔을펴거나기존launch/Pi를시작하지말것. permit/receipt 생성0·실물구동승인0이다.
