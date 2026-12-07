# DWB / RPP 로컬 비교 계획 — 실행 전 초안

Pi 사용 불가(사용자 2026-12-02). 이번 작업은 읽기·설정·계획만 승인됨
(Lv3 검토 turn 01a23663-ec8f-74f3-9df6-8876caa54ed5). ROS 프로세스 실행·기본 교체·실물 연결 없음.

완성 초안 공개 승인: turn `01a23666-6142-7800-a4ce-6858bb0c89db`. 다음 지도/격리/관측 도구 로컬 구현·비ROS 시험까지 승인됐으며 ROS 실행은 계속 미승인이다. 격리 구현 시 상속 ROS_STATIC_PEERS/Cyclone 설정을 제거하고 실행별 ID+PID 시작시각+도메인 소유권으로 자기 자식만 정리한다.

## 비교 대상과 공통 조건

현재 기본은 RotationShim + RPP, NavFn A*, AMCL이다. MPPI는 별도 실험본이다.
두 새 YAML은 원본 nav2_lab_params.yaml의 독립 사본이다. 원본 SHA256:
`a2929e731abd0924c41962fa81e064d3ff28bfbb82ac34f9ac97bda79e599832`.

- rpp_draft: 현재 RPP 기준 설정 유지. 재현성을 위해 AMCL random_seed만 -1→23.
- dwb_draft: 위 설정에서 FollowPath.primary_controller만 DWB로 대체.
- Shim 회전·시작/종료 방향, 플래너, AMCL, PathHandler, 목표/진행 검사기, 복구 BT,
  비용지도·센서·footprint·smoother·bridge는 두 설정이 동일하다.
- 전진 0~0.08m/s, 회전 최대 0.20rad/s, 가속 0.5m/s²·각가속 1.0rad/s², controller 10Hz.
  후진 허용 여부는 둘 다 주 제어기에서 비허용. 복구 동작의 후진은 공통 BT 설정으로 별도 기록.
- DWB는 사각형 차체를 검사하는 ObstacleFootprint critic 사용. 설치 XML에서 존재 확인.
  critics/표본20×1×20/예측2초는 프로젝트에 맞춘 **초기 초안**이며 최적화 완료가 아님.
- 이는 같은 외부 스택 아래 주 제어기 교체 비교다. 내부 샘플링·충돌 평가·회전/목표 접근은
  서로 다른 알고리즘이므로 완전히 동일하지 않다. RPP 자체와 DWB 자체만 격리한 미세 벤치마크도 아니다.
- 설치 /opt/ros/lyrical/share/{dwb_core,dwb_plugins,dwb_critics}의 XML 확인 완료.
  실제 plugin load/파라미터 지원 여부는 이후 lifecycle configure 시험으로 확인해야 함.

## 실행 전에 발견한 차단 사항

1. 기존 mock/make_mock_map.py는 RES=.02에서 round(.05/RES)=2칸 합침 → 실제 .04m 셀을
   YAML resolution .05로 기록한다. 지도가 세계보다 25% 커져 위치추정·충돌 비교가 왜곡된다.
   기존 생성기/기존 결과는 보존. 새 비교 전용 생성기로 원래 .02 격자를 그대로 PNG/PGM에
   내보내고 resolution .02로 선언하는 수정안을 **별도 검토 후 구현**한다.
   외곽 폭/벽 좌표가 세계 격자와 ±1셀 이내인지 검사한다. 과거 성공률을 새 결과와 합산하지 않는다.
2. 기존 start.sh는 params 전달·PID 기록이 없다. 새 비교 전용 실행기가 필요하다.
   domain 77/78만 허용, LOCALHOST/Cyclone 고정, workspace artifacts 하위 새 폴더만 출력.
   실제 사용자 도메인23 연결 없음. 이전 해당 도메인 프로세스가 있으면 중단하지 않고 시작 거부.
   worker PID/PGID·시작시각·도메인을 기록하고 자기 실행만 종료·잔류 확인한다.
3. 기존 mock project3는 과거 4.434×6.334 도면/고정 받침대/세 수거함 세계다.
   사용자의 오늘 p3_A/B/C·closed_layout 실측 검증으로 취급하지 않는다. 초기 비교는 rooms만.
   실제 맵 비교는 별도 세계 정합/수거함 상태/낮은 물체 및 팔 footprint 검증 후 한다.
4. 관측용 ROS 노드/결과 수집기가 아직 없다. /cmd_vel 발행 금지; 속도는
   Nav2 /nav_cmd_vel→bridge /robot_task→모의 Pi 실행기 경로만 사용한다.
   기존 모의 Pi 실행기의 domain77 내부 바퀴 출력은 실제 Pi 또는 실물 명령이 아니다.

## 승인 요청할 첫 실행 단계

새 지도 생성기·PID 관리·관측 수집기 완성본을 재검토한 다음에만 실행한다.
한 번에 한 설정, 한 회차로 시작한다(10개 장기 비교부터 시작하지 않음).

1. rooms door .9, obstacle 없음, rectangular body, odom-noise .02/RNG0.
   세계 시작 (1,1,.3), map도 동일 원점. 각 회차 새 프로세스와 AMCL 초기화.
   AMCL seed23, 초기 추정은 동일 위치·공분산; 안정 TF/scan/active lifecycle 확인 후 시계 시작.
2. 예비 목표 (4,2.05,0): 문을 통과한 오른쪽 방의 빈 지점. 각 목표의 사각형 충돌/연결성 사전검사.
   시험 시한180초, 시작 준비 시한30초. 동일 컴퓨터에서 RPP→DWB 순서 1회씩.
   구성/지도/소스 SHA, ROS 플러그인 버전, seed, 정확한 CLI, 시작/끝/종료코드 남김.
3. 둘 다 설정/관측 정상일 때만 본 비교: 목표 문 통과(4,2.05,0),
   오른쪽 상단(4,3,1.57), 출발방 상단(2.5,4.2,1.57)을 **각 독립 초기화 회차**로,
   seed23~27 각5쌍, 실행순서 RPP/DWB 교차. 같은 seed의 출발/지도/목표/잡음 조건 유지.
   wall-clock 스케줄링 때문에 동일 난수seed가 동일 시계열 센서까지 보장하지 않음.
   좁은 문 .78/추가장애물 시험은 이 기본 단계 후 별도 승인.
4. 초기 설정 결과를 먼저 고정. 튜닝은 양쪽 동일 3후보×2개 개발 seed(101,102),
   같은 평가횟수/시한으로 제한. 평가 seed23~27의 결과에 맞춰 튜닝하지 않음.
   후보 범위는 첫 결과를 보고 **실행 전** 문서화/검토. 초기 결과와 튜닝 결과를 분리.

## 지표와 판정

- 성공: action 성공 + 실제 세계 pose가 공통 xy .12m/yaw .20rad 안. 실패·취소·시한초과 별도.
- 충돌: mock collision tick 증가와 연속 구간 수 모두 기록. 어느 하나라도 있으면 무충돌 성공 아님.
- 최소 여유거리: 실제 세계 사각형 footprint와 충돌 격자 장애물 경계 간 최단거리,
  센서가 보는 격자만으로 계산하지 않음. 격자 해상도 한계 함께 기록. 팔은 아직 미모델링.
- 복구: BT 상태/관련 action 기록으로 횟수·종류 집계. 로그 문자열만으로 누락 가능하면 unknown.
- 완주 wall-time, 실제 궤적 이동거리와 누적회전, 목표 오차, 중단 원인, timeout.
- 제어: /nav_cmd_vel 수신 간격 p50/p95/max 및 >200ms 비율, controller missed-rate 경고.
  이것은 발행/수신·스케줄링 지표이며 computeVelocityCommands 자체 실행시간과 다르다.
  실제 연산 지연은 노드 프로파일/추가 계측이 없으면 측정 안 됨으로 명시한다.
- 수신 공백·TF/scan stale·관측 프로세스 실패는 회차 무효로 남기고 성공률 분모에서 숨기지 않는다.
  유효/무효/실패 각각 수를 보고하며 timeout을 성공 회차 시간 평균에서만 빼서 우세를 주장하지 않는다.
- 초기·튜닝 결과 표를 별도 제공. 표본이 적으면 경향으로만 해석한다.
  실물 Pi 직렬지연/카메라/운반 경로/집기 성공은 이 비교로 검증되지 않는다.

공식 설명: [Nav2 DWB](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/controller_plugins/dwb_controller/),
[공식 소스 README](https://api.nav2.org/nav2-rolling/html/md_nav2_dwb_controller_README.html).

## 구현 완료분 / 실행 전 재검토 (2026-12-02)

- compare_map.py: 기존 make_world 함수/RES만 AST로 읽어 ROS 없이 native .02m 내보냄.
  PGM 상하 반전·원점·250×300/6×5m·벽/문·실제 사각형 목표 충돌 및 보수적 원형 연결성 검사.
  기존 지도 생성기·원본 world·기본 Nav2 설정 불변.
- compare_runtime.py: LOCALHOST/loopback Cyclone 명시, 실물 peers/discovery/FastDDS 설정 제거,
  도메인77/78 한정, 해당 도메인 이미 사용 중이면 거부. 실행UUID+PID시작tick+도메인 확인 후
  자기 자손만 INT→TERM→KILL, SIGKILL 이후 잔류 확인. 다른 모의 실행도 종료 안 함.
  manifest 쓰기 실패 시에도 cleanup 신호는 시도하고 최종 실패로 기록.
- compare_mock.py: 기존 Mock을 그대로 사용, true pose/거리/충돌 누적을 .1초 JSONL로 추가 기록.
  새 cmd_vel 발행기는 없음. 차체 원본 충돌 검사는 둘레 표본, 연속 충돌 검증 한계 존재.
- compare_observer.py: mock 도메인/실행ID 확인. active lifecycle/scan/TF/초기위치1초 안정 후
  initialpose와 NavigateToPose 목표만 전송. 초기 준비30초/목표180초, 총감시220초.
  TF는 AMCL의1초 미래 타임스탬프 허용, scan은 실제 stamp .5초 이내. stale TF는 이후 공백으로 판정.
- run_compare.py: 기본 plan-only(ROS/파일 생성 없음). --run으로 한 컨트롤러 한 회차.
  결과는 artifacts/nav_compare/새회차, manifest/자식별log/processes/cleanup/observer/truth/metrics.
  성공=관측유효+action성공+실제오차범위+충돌tick0. 제어연산시간·복구횟수는 unknown으로 둠.
  충돌사건은 .1초 sampled_collision_event_runs, 여유거리도 .1초 자세표본/cap .8m의 값으로
  연속궤적 최솟값이나 실제 팔 안전으로 주장하지 않음. 수신 command gap은 연산지연이 아님.
- 비ROS14시험 통과: 좌표왕복/flip/문폐쇄·충돌 목표/격리/타프로세스·PID재사용 보존/
  부분시작실패/timeout/조기종료/manifest쓰기실패 정리/관측 누락·역행·공백.

**재검토 승인 전 아래 --run 실행 금지.** 사용자 Pi 사용 가능 통보 전 Pi 연결하지 않음.
정확한 첫 실행 후보(검토 승인 후 Codex가 로컬 실행):

```bash
cd ~/waffle-mpx-lyrical
source tools/lyrical_env.bash
python3 lessons/13-react/nav_cfg/compare_dwb_rpp/run_compare.py --controller rpp --domain 77 --run
python3 lessons/13-react/nav_cfg/compare_dwb_rpp/run_compare.py --controller dwb --domain 77 --run
```

한 줄씩 결과/cleanup 확인 후 다음 줄. 종료는 run_compare 자체 finally 소유권 정리.
Ctrl+C도 같은 finally 경로를 거치며 기존 mock/stop.sh처럼 도메인 전체 종료하지 않음.
부모 강제종료/SIGKILL은 finally 실행 불가: 그 경우 processes.json의 실행token과 시작tick을
사용하는 복구 정리 도구를 추가 검토하기 전 재실행하지 않는다. 이름 pkill/다른 실행 정리 금지.
시험만:

```bash
cd ~/waffle-mpx-lyrical/lessons/13-react/nav_cfg/compare_dwb_rpp
python3 -m unittest test_compare -v
```

### 관측 창 v2 (2026-12-02, 기존 결과 보존)

초기 준비 순서는 compare_prepare.py에 분리했다. AMCL활성→initialpose→scan/TF/위치안정→
controller/planner/bt 활성→action 준비이며 전체30초 시한/서비스당미완료요청1개다.
SIGTERM도SIGINT와동일한finally정리경로, 반복신호는정리중무시후원래핸들러복원.

첫 수정RPP회차는 action성공41.942초였으나 xy오차.128m>.12로자체판정실패,
초기첫명령.605초를내부수신공백과같이판정해validfalse였다. 원래결과파일은보존한다.
v2는 action전체시간/첫명령지연/활성제어창을명시분리한다. scan/TF/truth전체창검사유지,
첫명령이후내부/복구/끝공백.5초검사유지,무명령/부족관측무효. 초기지연을삭제하지않고별도수치보고한다.
합격xy기준.12m·속도·컨트롤러설정은변경하지않았다. 최신비ROS20시험통과.
RPP와DWB추가실행은완성재검토판정후만진행한다.

관측창v2 완성 및 동일조건 RPP1회 재실행 승인: Lv3 검토 turn01a2367c-110a-7070-baad-acddc5e9fae5. RPP 준비정상/관측유효/잔류0이면DWB1회, 주행성공여부는별도판정. 본비교/튜닝/실물확대안함.
