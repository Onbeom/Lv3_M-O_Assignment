# 후보 OpenCR 펌웨어 목표 동기화 독립 감사 (Claude, 2026-12-04)

인수인계 다음 순서 2번(실제 탑재본 대응·모드·heartbeat/goal commit/readback·단절 처리)을 이어서 했다.
Codex 결과를 그대로 받지 않고 회수 원문(`pi_firmware_git_sources.json`, HEAD `68ec75d8…`, SHA 4개 일치)과 PC 드라이버, v12 영수증을 직접 대조했다.
파일만 읽었다. Pi/SSH/serial/ROS/장치 접근, 다운로드, 추적 파일 수정은 하지 않았다.

- 재현: `python3 lessons/13-react/fw_goal_sync_audit.py artifacts/camera_pose_nominal_v1/claude_fw_goal_sync_audit.json`
- 시험: `cd lessons/13-react && python3 -m unittest test_fw_goal_sync_audit -v` → 5/5 통과. 기존 hold 모형 12/12·접힘 3/3도 다시 실행해 통과를 확인했다.
- 후보 소스가 실제 탑재본과 같다는 증명은 여전히 없다. 아래 모든 항목은 "후보 소스 기준"이다.

## 새로 찾은 것·정정

| ID | 내용 | 근거 줄 |
|---|---|---|
| F1 | **부팅 때 팔 5개와 바퀴 토크가 자동 ON.** driver `init()` 안의 `set_torque(true)`는 `is_init_` 전이라 거부되지만, `begin()`이 그 뒤 `is_connected()`로 ping한 다음 `set_torque(true)`를 **다시** 호출하고 이때는 통과한다. | turtlebot3.cpp 367(init)·547~548(팔 ON)·532(바퀴 ON), driver 66/68 |
| F1 정정 | Lv3의 "init 한 줄만으로 부팅 ON 단정 안 함"은 init 안의 호출만 본 결과다. 547~548의 두 번째 호출을 빠뜨렸다. | |
| F1 실물 대조 | v12 read1은 OpenCR millis **94 s**에서 팔·바퀴 플래그 모두 1이었다. 그 사이 launch 기록은 없다. 이후 read들의 millis는 계속 증가해 세션 중 OpenCR 재부팅은 없었다. F1과 **일치**하지만 탑재본 동일성 증명은 아니고, 94 s 안의 launch도 "기록 없음"일 뿐 부재 증명은 아니다. | snapshot 085956Z |
| F2 | **on_activate의 "현재각 goal" 전달은 후보 펌웨어에서 항상 버려진다.** 연결은 heartbeat 값이 **바뀐** 뒤 500 ms만 true다. 새 인스턴스 `heartbeat_=0`이므로 새로 켠 OpenCR(값0)에서는 변화도 없다. 220/221 commit은 3 s 대기 뒤이므로 연결이 false다. trigger만 지우고 PC에는 쓰기 ACK가 간다. 토크 ON(199)은 연결 조건이 없다. 따라서 ON 직후부터 첫 write() commit까지 각 servo는 **자기 Goal Position 레지스터 값**을 유지한다. 이 값은 미확인이다. 같은 OpenCR 부팅에서 이전 launch가 있었다면 첫 heartbeat(0)도 '변화'로 잡혀 500 ms 동안 true일 수 있지만, 커밋은 3 s 뒤라 결론은 같다(Lv3 지적). | fw 107·943·835 / PC 47·178·182·193·195·203 |
| F3 | 199 읽기는 5개 **AND**다. 1은 "모두 ON", 0은 "모두 ON은 아님 **또는 읽기 통신 실패**"다(readControlTableItem 실패도 0으로 처리). 과거 "양OFF"는 servo별 OFF의 레지스터 증명이 아니다. 사용자가 손으로 옮긴 것은 별도 물리 근거다. | driver 121 |
| F4 | goal 읽기(222)·주기 present 읽기의 syncRead가 실패해도 이전 mailbox 값이 남고 오류 코드가 없다. ACK·값만으로 신선함을 구별할 수 없다. read_* 함수마다 `sync_read_param.addr`를 다시 설정하므로(driver 153·173·193·213…) 주소가 섞이는 문제는 없다. | driver 147, fw 849·760 |
| F5 | 두 파일 모두 Operating Mode(주소11, EEPROM)를 읽거나 쓰지 않는다. e-manual상 모드 변경은 토크 OFF에서만 가능하다. | |
| F6 | heartbeat가 끊기면 바퀴 명령만 0이 된다. 팔은 토크와 마지막 goal을 유지한다(놓지 않는다). | fw 619 |
| F7 | (경미) `ADDR_PROFILE_ACC_WR_GRIPPER`가 gripper가 아니라 joint 플래그를 지운다. | fw 865 |

e-manual(XM430-W350/W210)에는 토크 ON이나 전원 투입 때 Goal Position을 Present Position으로 맞춘다는 문구가 없다. Present Position만 한 바퀴 안의 절대값으로 재설정된다. 그래서 **servo 전원 투입 직후의 goal 값은 미확인**으로 둔다. Profile 속도·가속 0은 무한대다. 문서 사이트는 이전 예정이라는 공지가 있어 해당 문구를 다시 확인할 필요가 있다.

## 설계에 주는 영향

1. **로봇 전원을 다시 켜는 것 자체가 팔 토크 ON 사건이다(후보 소스 + read1 관측).** 지금 접힌 받침 자세에서도 전원 투입 순간 5개 servo가 각자의 미확인 goal로 토크를 건다. read1 때는 이상 동작 보고가 없었지만 그것으로 안전을 보장할 수는 없다. 전원 투입은 "무동작"이 아니라 검토 대상이다.
2. 일반 launch(on_activate)는 exact-current hold가 아니다(F2). ON과 첫 commit 사이에 확인되지 않은 servo 목표를 profile 무한대로 따라갈 수 있다. 과거의 "home으로 튐" 같은 현상의 원인 후보이지만 인과는 확정하지 않는다.
3. 기존 `exact_current_hold_model.py`는 "mailbox stage → commit ACK → 확인" 흐름이다. 후보 펌웨어에서 commit ACK는 servo 반영의 근거가 되지 못한다. 모형이 `commit_semantics_verified`를 추상 플래그로 두어 막고는 있지만, 실제로 확인할 방법을 정해야 한다.

## 제안하는 다음 설계 — B안 v2 (Lv3 REQ-20261204-L3-01 [1] 조건 반영)

원칙: 220/221 커밋에 기대지 않는다. 실물 판정은 222 실측으로만 한다. e-manual의 'goal=present' 규칙은 미확인으로 둔다.

**기본 경로(전원 직후, F1에 따라 이미 토크 ON):** 199는 쓰지 않는다.
1. present(224~240)와 토크 플래그를 읽는다(구동 직전 1회).
2. **sentinel 신선도 확인:** mailbox 200~216에 servo가 낼 수 없는 표식값(예: 0x7FFFFFF0 계열, 각 관절이 서로 다른 값)을 쓴다. 이때 220/221 트리거는 쓰지 않는다. heartbeat도 보내지 않아 연결을 false로 유지한다. 그러면 표식값이 커밋될 경로가 없다. 그 뒤 222=1을 쓰고 다시 읽는다. 5개가 모두 표식값과 다르고 tick 범위 안이면 그 값을 servo의 실제 Goal Position으로 본다. 하나라도 표식값 그대로면 "읽기 실패"로 중단한다.
   - (Lv3 지적) "0에서 present 근처로 바뀜"은 무효다. on_activate 193행이 커밋이 버려져도 mailbox에 현재각을 남기기 때문이다.
   - (대안) 이번 OpenCR 부팅에서 PC가 mailbox를 쓴 적이 없다는 기록(launch 0)이 있을 때만 0 기준을 쓴다. 기본은 sentinel이다.
3. 5개 모두 |goal−present| ≤ 3 tick이면 "부팅 hold가 현재 자세를 붙잡고 있음"으로 확정한다. 차이가 크면 아무것도 쓰지 않고 멈춘다.

**쓰기가 필요한 경우(이동·정렬):** goal·profile 쓰기(220/221, profile 계열 WR 트리거)는 모두 연결 조건이 걸려 있다. 따라서 heartbeat를 바꾼 직후 500 ms 창 안에서 쓴다. 그 뒤 222(goal), profile RD 트리거로 실제 반영을 다시 읽어 확인한다. **profile 속도·가속이 0(무한대)인 상태에서 goal을 커밋하는 경로는 금지한다.** profile을 먼저 쓰고, 읽기로 0이 아님을 확인한 뒤에만 goal을 커밋한다.

**release 뒤 경로(토크 OFF에서 다시 켤 때만):** 위 1~3을 마친 뒤 199=1(팔만, 149 미사용) → 199 읽기 1(AND이므로 모두 ON) → present ±3 tick 감시.

222 읽기는 연결 조건이 없다(fw 849). 그래서 읽기에는 heartbeat가 필요 없다.

이 설계는 문서·모형 승인 범위다. 새 READ·222/199 쓰기·전원 재투입·launch는 별도 승인 전 실행하지 않는다.
