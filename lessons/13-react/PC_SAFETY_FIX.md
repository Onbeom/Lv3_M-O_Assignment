# PC/Pi 유휴 규약 수정 — 로컬 검토용

2026-12-02. 로컬 수정 승인·실물 통합 검증 보류. 검토 turn01a235e1-a5b5-7a51-be38-0caa04f2a94b. R6 팔/카메라/기존 구형 Pi 전제조건은 별개다.

- R1: `Launcher.pi_pending`은 Job과 독립. 교체/timeout으로 지우지 않는다. 최신 cancel ID의 유휴 ACK만 잠금 안에서 해당 pending을 해제한다.
- R2: 모든 PC 기술에 고유 command_id, 기존 request_id는 보존. 첫 실행도 idle_query의 세션 고유 probe_id로 protocol1/idle 확인 전 비정지 명령 차단. 구형 Pi는 실행 차단.
- Pi는 task_lock과 worker_active로 수락 상태를 관리한다. 실제 run과 기록 정리·최종 stop 후, 같은 task_lock에서 active=False 및 idle를 알린다. cleanup 파일 IO는 잠금 밖이어서 stop 콜백을 오래 막지 않는다. idle 공표 뒤 worker의 동작 발행은 없다.
- 정상완료 idle: command_id+idle_protocol=1. 취소 idle: command_id+cancel_id+idle_protocol=1. probe idle: probe_id+idle_protocol=1. stop은 별도 즉시 물리 정지 경로를 유지한다. 대상 불일치면 cancel_mismatch, busy는 거절 command_id와 active_command_id를 구분한다.
- PC는 최신 상태1개가 아닌 bounded sequence 이력을 검색한다. record_end가 앞선 terminal을 덮어도 결과를 보존한다. terminal만으로 새 동작을 시작하지 않고 실제 idle까지 기다린다. 이력 유실·정리/ACK 실패·timeout은 실행 차단.
- 취소된 PC Job의 늦은 stop도 버린다. 전역 emergency_stop은 원본 IO로 독립 발행한다.
- R3: said completed:true && !failed, 동일 pending, 질문 완료 후 수신 시각, 만료를 원자 검사. 완료 전 긍정과 확인 없는 긍정은 실행하지 않는다. 수신 시각이며 녹음 시작 시점까지 보장하지 않는다.
- 속도: Pi 기본/launch 전진0.08·회전0.20, 검색/servo도 상한 반영, Pi 최종 Twist 발행 상한. PC turn 대기는0.20기준이며 stop Event에 반응. 재방문0.15는 기존 lidar_explore 경로의 별도 설정. 실제 배포 파라미터 일치는 실물 전 별도 확인한다.

검증: `python3 -m unittest discover -s lessons/13-react -p 'test_pc_all*.py' -v` → **38개 통과, 67.191초** (기존13+STT8+새안전17).
Pi 메서드 시험은 AST로 실제 클래스 메서드를 읽어 초기화/ROS를 제외한 대역에서 실행했다. ROS callback/QoS/실제모터/실물정리는 미검증.

현재 사용자가 켜둔 Pi에는 구형 홈 스크립트가 있다. 로컬 수정본 실행·scp·빌드·실물 사용은 검토 승인을 받은 뒤 별도 절차로 한다. 그림자 모드도 종료 시 stop 발행이 있어 실물 작업과 병행하지 않는다.
