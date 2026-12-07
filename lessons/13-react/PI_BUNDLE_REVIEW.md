# Pi 로컬 검토 후보 묶음 — 배포 금지

`artifacts/pi_candidate_bundle_v1/manifest.json`은 현 로컬6파일의 사본과 SHA다.
`stage_pi_bundle.py`는 AST문법/동일SHA/원본불변을 검사했다(3시험).
scp/ssh/빌드/overlay/launch/실물동작을 하지 않았고 `deploy_allowed=false`다.
이 폴더는 안전한 배포본이라는 뜻이 아니라, 현재 파일과 남은 문제를 고정한 검토 후보다.

기존 R1~R3 프로토콜 수정은 들어 있지만, R6 팔의 classic한계/과거fallback자세/
auto_home/조용한clamp가 남아 있다. 이 상태로 Pi에 덮어쓰거나 실행하지 않는다.
과거 `arm_poses.json`을 최신프로필로 추정해 복사하지 않는다.

후속 변경은 R6_PRECHECK·VLA_R6_CONNECT_PLAN의 프로필/시야/경로 준비·실패차단부터
완성검토하고, 실제Pi가가능할때배포대상각파일의현재SHA·실행PID·백업을확보한다.
승인된파일만새경로로전송해구문/의존성/설정/해시확인후실물진행판정을받는다.
controller probe는별도진단사본만허용된기존범위를유지하며드라이버를임의교체하지않는다.
되돌리기: 현후보는비활성이라사용하지않으면된다. 원본과현재Pi는변경되지않았다.
