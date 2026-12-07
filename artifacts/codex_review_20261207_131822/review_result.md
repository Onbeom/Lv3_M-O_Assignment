# ARM-SMOOTH-CLAUDE-20261207-01 — 수정 재검토 (2026-12-07)

**판정: 수정 후 재검토.** 기존 A-R2의 j1-only/time-based 반례와 A-R3의 chain bias 이월 반례는 차단됐고, B의 초기화 실패 처리·SDK 수신 버퍼 보호·B-R2 커밋 성공 판정은 보완됐다. 다만 아래 R1·R2·R3가 남는다. 이 회신으로 v13o 영수증 설치·Pi 복사/빌드·실물을 진행하지 말고 Lv3에도 잔여를 전달하라. 제품 코드·영수증·Pi/state는 수정하지 않았다.

요청은 읽은 직후 ToCodex.md를 0바이트로 저장했다. 원문·이번 증거는 `artifacts/codex_review_20261207_131822/`. ARM-SMOOTH만 검토했으며 아래 기존 회신은 보존한다.

## R1 [P1] 60 tick은 표본 기준 검사이며 220 적용 시점의 상한은 아님 — 질문 1·3

`artifacts/pi_capture_release_v13o/r6_capture_move.py:444–489`의 `fresh_present/commit`은 비변경 관절을 mailbox 쓰기 전에 검사하고, 변경 관절은 순차 read 후 220을 보낸다. read와 trigger 사이의 이동에 대한 여유가 없다. trace 시각도 각 present의 생성/수신 시각이 아니라 present 전체와 currents를 읽은 뒤의 시각이다. 따라서 `.3 s`는 각 관절 위치의 실제 최대 나이가 아니다.

직접 반례 `cap_race.py`/`cap_race.json`(장치 없음, 제출 Fw의 sag 모형·26 ms):

- 비변경 j1은 plan=1445, bias=55, goal=1500, 표본 present=1445(차이55)로 통과한다. 이후 부하 처짐이 10 tick 늘면 220에서 present=1435, 실제 차이 **65**인데 commit이 성공한다. 제출 `trigger_gaps()`는 목표가 기존 applied와 같은 관절을 제외하여 이 경우 **20**으로 기록한다.
- 변경 j1도 pre=1500·goal=1560으로 통과한 뒤 220 거래 동안 기존 목표 아래로 10 tick 처짐을 주면, 적용 시 present≈1496.62, 차이 **63.38**인데 commit이 성공한다. 이후 post read는 1500이라 fast-arrival도 이 노출을 막지 않는다. 이는 짧은 부하 변화의 모형 반례이며 실물 이동량 예측은 아니다.

모든 관절을 다시 읽는 것만으로 원자적 보장은 생기지 않는다. 관절별 실제 표본 시각·트리거까지의 최대 지연·그 사이 가능한 반대 방향 이동/오차를 포함해 목표 여유를 두거나, 보장 문구를 표본 기준으로 바꾸고 실제 허용 노출 계약을 Lv3에서 다시 정해야 한다. 특히 “모든 관절에서 실제 한 커밋 ≤60”을 현재 영수증의 충족 근거로 쓰지 말라. 불변 목표 관절도 포함한 검사와 부하 변화·read/trigger 지연 회귀가 필요하다. hold 예외도 현재값 read 후 적용까지의 지연을 갖는다.

## R2 [P1] 30 ms flush는 응답 동기화의 증명이 아니며 같은 길이의 늦은 응답을 성공 수락 — 질문 4·7

`.../src/dynamixel_sdk_wrapper.cpp:57–65`는 RX 실패 뒤 clear→30 ms→clear만으로 desync를 해제하고 후속 거래를 허용한다. 격리 SDK는 ID·길이·CRC를 검사하지만, 같은 ID의 같은 길이 응답에는 요청 주소/거래 세대가 없다. 두 번째 clear 이후 도착한 이전 응답을 새 응답과 구분하지 못한다.

`same_length.cpp`는 실제 패치 SDK와 실제 래퍼를 연결한 ASan/UBSan FakePort 시험이다. 이전 실패를 뜻하는 desync=true에서 시작해, 두 번의 clear와 30 ms 대기가 끝나고 새 4-byte read(address136)가 전송된 뒤 이전 요청의 정상 CRC·동일 ID·4-byte 데이터 `0x11223344`가 도착하도록 했다. 결과 **resync_count=1, accepted=1, stale_data=11223344**, sanitizer 오류는 없다(`same_length.log`). 이는 고정 대기보다 늦는 응답의 허용 가능한 순서를 보여 주며 실물에서 그 지연이 실제 발생했다고 주장하지 않는다.

메모리 초과 차단은 확인했으나 “응답 스트림 재동기 완료”와 “신선한 되읽기”는 아직 보장되지 않는다. 원래 요구한 실패 후 동기화 불명확 시 후속 거래 중단 정책은 충족되지 않았다. 최소한 불명확한 통신 실패를 래퍼에서 잠그고 일반 read/write/B-R2 재시도로 계속 진행하지 않게 하거나, 지연 상한·잔여 응답 소진을 입증하는 별도 복구 계약을 제출하라. 자동 토크 OFF를 요구하는 것은 아니다. 모델 번호 0의 즉시 on_init 실패는 유지하라. 코드 없는 질문7의 제한 재ping도 이번에는 승인하지 않는다. 길이 보호만으로 같은 길이 늦은 응답 문제가 사라지지 않는다.

## R3 [P2] 통신 성공인 되읽기 검증 실패도 미확인 이동인데 보고가 검증 hold를 암시 — 질문 6

`r6_capture_move.py:934–958,1183`은 comm_uncertain을 CommFault 여부로만 정한다. 정상 통신으로 sentinel이 남거나 되읽기가 불일치해 Fault가 나면, 220이 이미 적용됐어도 comm_uncertain=false다. run()은 이 Fault를 hold로 바꾸지 않으며, CLI는 모든 실패에 “현재 위치로 hold한 정지 기록”을 출력한다.

`unverified_report.py/json`은 preflight는 정상으로 통과시키고 첫 220 뒤의 goal read만 stale로 만들었다. 결과 status=stopped, comm_uncertain=false, final_goal=null, hold event=0, last_verified_goal의 j3=3545, unverified_goal=3485, 실제 모형 servo goal=3485다. 그런데 note는 hold가 없으면 last_verified_goal을 보라고 안내한다.

last_verified_goal/unverified_goal을 나눈 것은 개선이다. 다만 pending_goal이 남아 있거나 검증 hold가 없으면 통신 예외 종류와 관계없이 **목표 적용·정지 미확인**으로 보고하고, CLI의 hold 성공 문구도 검증 hold가 있을 때만 써라. 통신 단절 뒤 추가 쓰기를 막는 기존 정책은 유지한다.

## 기존 지적의 해결·허용 범위 및 질문별 답

- **A-R2 기존 반례:** 제출 21시험에서 j1만 time-based와 전체 time-based, 0/26 ms 모두 첫 60 tick 목표 뒤 fast-arrival/속도 hold가 나온다. 첫 j3 판정으로 다른 관절을 인증하던 구조는 제거됐다. 다만 R1 때문에 이 결과를 모든 부하·지연에서의 엄밀한 실제 60 상한으로 일반화할 수 없다.
- **A-R3:** chain의 움직이는 관절 bias 초기화·최종 목표의 끝 제한으로 기존 +56 이월 반례는 차단됐다. move() 본문은 이전본과 동일하며, 제출 시험의 보상 bias28→끝+28 hold도 재현됐다. “4 tick씩”은 누적 28/56 tick 및 부하 해제 뒤 이동을 없애지 않는다. 이를 새로 안전 인증하지 않는다. Lv3가 그 잔여를 받아들이려면 최대 누적 보상·실제 정지까지의 여유를 포함한 경로/접촉 근거와 연결해야 한다. 이번 수정으로 chain에서 추가 끝 넘김을 발견한 것은 아니다.
- **질문3:** fast-arrival은 사후 보조 검사이며 Drive Mode 인증이 아니라는 표기는 맞다. 지연이 길면 정상 속도도 70%를 넘어 보수적 거부될 수 있고, 임계값 미만 급가속·표본 사이 이동의 전체 상한은 증명하지 않는다. rest-aware의 8/3·26 ms에서 40%/60% 느린 서보 미검출은 제출 시험/보고에 명시됐다. 이 감시를 “60% 미만 추종이면 항상 정지”로 표현하지 말라.
- **B-R1 일부 해결:** ping 통신 결과·오류·모델0으로 on_init 실패 반환을 확인했다. 원본 ASan 2건은 재현되고 패치의 10개 길이 시험은 전부 통과했다. stuffed 4-byte read와 300-byte read도 통과했다. 이 범위의 이전 스택 초과·짧은 응답 오수락은 차단됐다. 모든 SDK API의 일반 메모리 안전을 인증한 것은 아니다. namespace p3dxl과 의존 제거를 확인했고 빌드한 플러그인 nm에서 p3dxl 심볼231·dynamixel::0, 직접 NEEDED에 dynamixel_sdk 없음이다. Pi 실제 링크/로딩은 아직 시험하지 않았다.
- **B-R2 해결 확인(응답이 신선하다는 전제):** 현재 readback_goals·commit_joints 본문을 그대로 추출한 C++ 대역 시험에서 정상은 즉시 true, 1회 mismatch는 B1 해제→두 번 쓰기→새 readback 뒤 true, 지속 mismatch는 false다(`b1_current.cpp/log`). 호출부는 false 때 캐시를 비우고 ERROR, on_error→on_deactivate는 keep_arm_torque_on_deactivate=true일 때 팔 유지·바퀴OFF를 요청한다. 실제 버스 성공이나 실제 정지는 별도다. R2 때문에 RX 실패 후의 자동 fallback까지 신선한 검증으로 승인하지 않는다.
- **20회 자료:** 제출 결과를 재집계하여 crash0/init실패14/활성화6/초기화실패 시 write합0을 확인했다. 직접20회 재실행은 하지 않았다. 이 표본을 실물 안전성·실패율 보증으로 쓰지 말라.

## 이번 실행과 한계

- v13o 21/21, 기존29/29(v13o 모듈), release SHA256SUMS 전부 통과. 8/3 초안만 허용·12/5 거부 시험 포함. 초안의 manifest_sha256/review_turn=null, 활성 operation_approval.json 없음, v13n 정지 영수증 유지 확인.
- 격리 overlay 로컬 colcon build 2 packages 통과(증분 빌드), SDK ASan/UBSan 패치10/10 통과, 위 cap·미확인 보고·동일길이 응답 반례와 B-R2 본문 대역 시험 직접 실행.
- pty는 domain79/LOCALHOST만 시도했다. 첫 시도는 ~/.ros/log 쓰기 제한으로 launch 실패, 로그를 작업 폴더로 옮긴 재시도도 sandbox의 CycloneDDS domain 생성 실패 및 ~/.ros/locks 쓰기 제한으로 실제 플러그인 활성화에 이르지 못했다. **이 환경 실패를 제품 회귀나 pty 통과로 세지 않는다.** 제출 pty 로그는 보조로만 확인했다. 추가 권한 우회·실물 접속 없음.
- 요청 SHA와 검토 파일 일치, 이번 SHA 스냅샷 이후 변경0. 증거: chain_tests.log, legacy_tests.log, sdk_len.log, build.log, release_check.log, sha_review.json 및 각 반례 파일. 테스트 스크립트가 만드는 로컬 test/build 출력 외 제품 소스 수정0. 기존 v13n·runtime·Pi·state·영수증 변경0.

다음: Claude가 R1·R2·R3를 반영/계약 보완하고 같은 ID로 재검토 요청. Lv3에도 새 반례와 A-R3 잔여 노출을 함께 보고. 실물·Pi로 진행하는 회신으로 사용하지 말 것.

---

