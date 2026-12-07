# 시연 테스트 이어가기

작업 폴더: `/home/pa4/waffle-mpx-lyrical`. **이 폴더의 DEMO_README.md를 먼저 읽는다.** 같은 폴더 README.md/REVIEW_REQUEST.md는 이전 원주 후보 기록이며 현재 담당 작업으로 재개하지 않는다.

사용자 최신 결정:

- 원주 촬영은 **실데이터 수집**이고 다른 에이전트 담당이다. 이 담당은 손 뗐다. Pi 조회·원주 수정/구동·launch 재시작을 하지 않는다.
- 이 담당 목표는 텍스트 지시→LLM→로봇/물품 위치 찾기→Nav2 장거리 이동 가능→집기 시도. 실패해도 되지만 가상 성공을 실물 성공으로 표시하지 않는다.
- **새 테스트 코드만 작성. 기존 launch·실사용 코드를 수정하지 않는다.** 기존 영점·offsets·limits·OpenCR 부호·원주 배포본·데이터 보존. 커밋/푸시/브랜치 변경 없음.
- 검토는 사용자가 지정한 Codex **「체크」**, chat `01a24e27-424b-7e71-93cb-6ad6b66cd9a9`, host local. 메시지 전송 권한 있음. 새 채팅은 자동 생성하지 않는다.
- A/B/C는 같은 경기장 구조이며 당시 수거함 관측만 차이. 현재 흰 수거함3개. 과거 SLAM 종료위치를 현재 pose로 쓰지 않는다.

현재 결과:

- 실제 로컬 gemma4 텍스트 계획5.386초, LLM→실제 Nav2→모의 차체는 `runs/20261207-144004_231e7f82/`에서3.125m+.432m 이동. 물품/집기 ACK는 합성, 최종missed, physical_demonstration=false. 모델 다운로드 없음.
- whole-image VLM bbox는 그리퍼를 물품으로 지정하는 실제 실패가 있었고 채택 거부했다. depth component가 영역/3D를 만들고 LLM은 crop별 종류만 선택한다. 수동2crop에서other/pack을맞춘진단은자동검출 성능 증거가 아니다.
- 코어 재검토2 수정본은 **59시험**(`demo_recheck2_tests.log`): 목표UUID·늦은수락/취소·실제zero 연속창, preview domain격리/정확probe1개, semantic source 바인딩과 추론뒤 새frame/StillWindow 검사를 포함한다. 최신 source SHA는 `demo_review_sha256.json`.
- 후기 순수 제어권·ACK 계약은 `demo_owner_contract.py`, **12시험**(`owner_tests.log`). 항상 actual_publish_allowed=false. SimAck/MeasuredAck를 분리하지만 MeasuredAck 타입 자체가 실제 Pi 검증은 아니다. 실제 transport/자세/전체경로 검증이 아직 없다.
- latest preview는 `runs/20261207-151541_7b147b3e/`(domain77), 최신 Nav2fixture는 `runs/20261207-151542_1703437a/`(domain78). 둘 다 cleanup.remaining=[]이며 새ZeroWindow 정상입력의ROS 검증이다. 이후 비정상 입력검사1개만 추가해59가됐고 정상입력ROS는반복하지않았다.
- 이 담당의 시험 프로세스들은 종료·정리됐다. Pi의 현재 상태/원주 PID/촬영 경로는 다른 담당 소유이며 여기서 최신값으로 확인하지 않았다. 기존 Ollama 서버는 종료하지 않았다.

검토:

- 코어 ID `DEMO-NAV-PICK-TEST-CODEX-20261207-01`: `DEMO_REVIEW_RESPONSE.md` 맨 위 실제 판정과 현재 SHA를 확인한다. 이전 R1/R2/R3 및 S1/S2 수정 후 재검토2+비정상입력1건 반영을 「체크」에 전송했다. 응답을 승인으로 추정하지 않는다.
- owner ID `DEMO-OWNER-TEST-CODEX-20261207-01`: `OWNER_REVIEW_REQUEST.md`·`OWNER_REVIEW_RESPONSE.md`(회신이 있으면)를 별도로 읽는다. 코어 승인으로 새 owner 계약까지 승인됐다고 쓰지 않는다.
- 확인된 이전 검토turn: 최초 `01a24f0b-b365-7421-84a1-519532eadac5`, 재검토1 `01a24f1d-7136-7b80-a2e5-8fb39110db2c`. 검토자가 UUID를 알 수 없다고 쓴 것은 보존하고, app wait_threads로 실제 확인한 ID와 구분한다.
- 제품 파일·root 문서는 이 담당이 수정하지 않았다. 다른 담당이 AGENTS/STATUS를 변경하는 것이 관측됐고 되돌리지 않았다. 초기 보호390파일 전체가 지금도 불변이라고 주장하지 않는다.

남은 순서:

1. 「체크」의 코어/owner 실제 회신 반영, 수정 요청이면 수정·재검토.
2. `LIVE_TEST_DESIGN.md`의 순수 owner/실제 ACK/새 테스트 자세 전이·전체 장착 외곽·정밀 접근 계약을 구체화한다. 기존 촬영 B를 drive_v2/R6로 위장하지 않는다. R6 준비검사·classic·clamp·한계 완화 우회 금지.
3. 실제 관측 어댑터와 별도 namespace/action/velocity/owner endpoint 및 격리 test launch를 구체 검토한다. 현재 Nav2SimPort/preview는 **77/78·LOCALHOST·비어 있는 도메인만** 지원하고 실제domain23 경로가 없다. 실제 adapter와 실물 실행 명령은 아직 없다.
4. 원주 담당의 작업 종료와 사용자 인계 뒤에만 묶은1회 신선 관측을 준비한다. 그 전 Pi snapshot/토크/움직임/재시작 없음. 실제 동작은 별도 범위 검토 후. 집기 시도 뒤 hold, 추가 운반/open/home 자동 동작 없음.

로컬 시험:

```bash
cd /home/pa4/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207
PYTHONDONTWRITEBYTECODE=1 python3 -B -m unittest test_mission test_perception test_pick_plan test_nav_goal_ledger test_demo_owner_contract -v
```

실제 모델·Nav2 모의 재현은 DEMO_README의 명령을 사용한다. 기존 결과가 있으므로 새 수정/실패 근거 없이 반복하지 않는다. 전체 실물 시연이 완성됐다고 보고하지 않는다.
