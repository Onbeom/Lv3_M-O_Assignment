# DEMO-LIVE-CODEX-20261207-01 — 새 테스트 전용 실제 어댑터 준비

현재 실제: 사용자 감시 전원1회 뒤 boot7407dcf6-9325-43ff-85cd-0d0c07623af9, PC boot_current_readonly.json. 접힘 안정 지지는 사용자확인, 현재raw/부하/전압unknown. launch/SDK/구동0. 실제Pi기존runtime pi_exec/arm/profile SHA가PC artifacts/pi_capture_runtime_v13l의같은파일과일치한다. lib는아키텍처별빌드이므로PC x86 .so SHA와Pi aarch64 .so SHA는서로다르며동일하다고쓰지않는다.

우선 코드 검토 요청(실제이동 승인은 요청하지 않음):
- pi_evidence_test.py: 새Pi노드. 센서/arm상태구독, scope안 challenge→state 비구동응답만발행. /proc boot읽기, 파일hash읽기외 SDK/serial/장치/토크/launch없음. nonce·instance·boot·sequence로인스턴스를연결한다. arm_status sourceage는Pi가보고한joint_age+수신후경과, 다른센서는Pi ROSclock과센서stamp차다. 같은stamp/seq재전송은수신근거를갱신하지않는다. 부팅/실제원천인증은이코드만으로얻지않는다.
- evidence_protocol_test.py: PCchallenge발송→Pi상태응답까지 **전체RTT≤.15s**를측정나이에보수적으로더함. 센서별age≤.3와남은수명동시검사. 부팅/인스턴스변경·응답늦음·재전송·missing/nonfinite는lock, 단순수신시각갱신으로신선함을만들지않는다. 7시험. 실제endpoint/process/boot/GID바인딩은앞으로bridge에서필요.
- observe_real_test.py: 1..15초센서/TF구독만, 새로컬폴더보고서만작성. 실제제어adapter가아니고관측만. 카메라topic은실제pi_cam_relay에맞춤. 아직실행안함.
- local_map_test.py: 유한한유효라이다반사만raycarve, NaN/Inf/미관측unknown, 겹친hit는보존. 기존A/B/C를쓰지않고odom로컬지도만새경로저장. 6시험. 낮은물체/상판/팔외곽검증이아님.
- local_nav_preview_test.launch.py + make_local_nav_params_test.py: unique demo_preview_<hex8> namespace의 **map_server/planner_server만**, controller/BT/behavior/smoother/bridge가없으므로속도/실제출력경로없음. 별도측정지도와명시wholearm footprint주장이필요하며config생성만으로외곽인증안함. 실제domain23실행은아직요청안함, 코딩방향검토.

후속 실제bridge/실제명령아직없음. 여기순수/subscribe-only후보의코드검토를요청한다. responder는신규Pi테스트폴더에만복사예정이나복사/실행은회신전보류. 기존production/launch/원주/영점/한계/SDK/firmware수정0. 기존OWNER25승인과별도범위. 결과는새 LIVE_REVIEW_RESPONSE.md에원문기록부탁한다.
