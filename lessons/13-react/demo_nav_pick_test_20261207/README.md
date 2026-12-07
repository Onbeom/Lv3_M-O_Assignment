# 원주 촬영 우선 — 별도 테스트 폴더 (2026-12-07)

사용자 최신 결정: **원주 주행을 먼저 해결한 다음 시연용 테스트를 만든다.** 원주는 실데이터 수집용이고 성과 보고용 LLM 시연과 별개다. 기존 launch·실사용 코드·Pi 파일·시스템 설정은 수정하지 않았다. 이 폴더의 새 테스트 코드/근거만 작성했다. AGENTS·STATUS·ToCodex·ToClaude도 사용자 수정 제한 때문에 갱신하지 않았다.

현재 촬영 대상은 **초코에몽, 세움**이다. 사용자 명령의 `coke250`은 자동 인식 결과가 아니라 오입력된 저장 라벨이다. 기존 데이터를 임의로 이름 변경/수정하지 않았다.

## 직접 읽은 실물 근거

- Pi `10.2.150.147`, `~/p3_capture_runtime_v13l`, orbit_simple SHA 앞 `743caa588251`, ctl `61b4cc6afce3`, pi_exec `df5e4ec782aa`.
- `~/orbit_runs/coke250_standing_20261207-141003`: 650장, 전부 정렬 단계, 원주 0°, `sensor_stale(odom 0.38 s, scan 0.51 s, joint_states 0.38 s)` 종료. 원주 데이터로 쓰지 않는다.
- `~/orbit_runs/coke250_standing_20261207-141407`: 116장, 전부 정렬 단계, 원주 0°, `sensor_stale(odom 0.55 s, scan 0.01 s, joint_states 0.54 s)` 종료. 원주 데이터로 쓰지 않는다.
- 첫 회 약 117초 동안 yaw −.31797→−.23219 rad, 이후 목표 방위 오차 약 4.1°에서 거의 고정. 두 번째 마지막 오차 약 3.6°. Pi `vx=0,wz=.06` 반복, ring 검사 통과. 낮은 회전 명령의 마찰/불감대가 **유력하지만 실측 최소 회전속도 인증은 아니다**.
- 실제 제어 로그 `~/.ros/log/ros2_control_node_2696_1796620422533.log`: `[1796620479.076150548] ... loop took 930.255171 ms (missed cycles : 47)`; 두 번째 종료 14:14:39와 같은 시점. 평소 write 약 130ms와 별도로 이 큰 지연이 존재한다.
- 같은 제어 로그: `Could not enable FIFO RT scheduling policy ... Operation not permitted`. `ps -T -p 2696` 모든 스레드 TS. 우선순위 경쟁 가능성의 근거이나, 이것만으로 930ms의 단일 원인을 확정하지 않는다. 권한/스케줄러/시스템 설정 변경 없음.
- 촬영 종료 후 읽기 전용 별도 구독기 20초: odom 267개/최대 간격 .16558s, joints 267개/.16165s, scan 195개/.10656s, .5s 초과 각각 0. 재현 없음이지 해결 증거 아님.
- 같은 읽기 점검: 디스크 여유 557,924,352 bytes, MemAvailable 약 2.9GB, load 3.20/4.44/3.02. 파일 삭제/정리하지 않았다.
- 종료 후 읽기 전용 6초 구독: `/robot_task` 명령 0, `/cmd_vel` 120개 모두 0. 그 관측에서 recorder 프로세스 없음, capture launch/driver/Pi executor 실행 중. 현재 상태로 영구 간주하지 않는다.
- 마지막 컬러 프레임만 이 폴더 `observed_choco_last.png`로 복사했다. 초코에몽 세움이 보이며 물품 대략 bbox x232..295,y105..241. **기존 ROI x129..221은 마지막 자세에서 물품을 덮지 않는다.** 재시작 시 최신 화면으로 ROI를 다시 정해야 한다. 예전 ROI를 그대로 정답으로 쓰지 않는다.
- `잰 높이 .052m`는 코드상 선택된 표면점의 z 중앙값이며 제품 전체 높이 측정값이 아니다. 사용자 실측 h118mm를 덮어쓰지 않는다.

## 별도 원주 테스트 후보

`orbit_alignment_test.py`가 **읽기만 하는 원본** `orbit_simple.py`를 import하여 해당 프로세스 안에서 정렬 함수와 Saver만 교체한다. 원본 파일/launch/하드웨어/한계/영점은 바뀌지 않는다.

1. 정렬 완료 허용 오차는 기존 3° 유지, 정렬 속도 후보 .12~.15rad/s. 실제 최소 구동속도는 아직 미확인.
2. 3초 동안 오차 .5° 개선이 없거나 총 20초를 넘으면 원본의 예외→정지·저장 종료 경로로 보낸다. 무한 정렬 없음.
3. 원주 진입 전의 align PNG는 쓰지 않는다. 650장/116장처럼 원주가 아닌 프레임을 쓰며 CPU·SD를 쓰는 부하를 줄이는 후보.
4. 새 PNG worker **자신의 TID만** nice=10으로 낮춘다(Linux). controller/launch/Pi 시스템 설정은 건드리지 않는다. 실패 여부는 `test_writer.json`에 기록. 이 변경이 930ms를 해결했다는 실물 증거는 아직 없다.
5. 기존 .5초 신선도, .05rad 팔 변화, 라이다 ring·전방 정지 유지. 이 후보는 ring 끄기·기준 완화·v>.04·1바퀴 초과를 거부한다.
6. **새 Lv3 승인 영수증 없으면 실물 capture 거부.** 과거 원주/팔 승인으로 이 후보를 승인한 것으로 쓰지 않는다. `capture --dry`는 원본의 읽기 전용 준비 검사만 한다. 영수증은 자동 생성하지 않는다.

로컬 모의/회귀 명령(로봇 없음):

```bash
cd /home/pa4/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207
PYTHONDONTWRITEBYTECODE=1 python3 -B -m unittest test_orbit_alignment -v
python3 -B orbit_alignment_test.py simulate --out alignment_simulation.json
```

가정 불감대 .075rad/s의 모형에서는 원본이 정렬 실패하고 후보는 통과한다. .20rad/s 가정에서는 후보도 무진행으로 정지한다. 가정값은 로봇 실측값이 아니다.

다음은 `REVIEW_REQUEST.md`의 Lv3 검토 → 센서 지연 원인/부하 보완 범위 판단 → 테스트 파일만 별도 Pi 경로로 복사 → 최신 ROI로 dry → 승인된 1회 원주. 930ms 발생 조건을 해결하지 않은 채 신선도 기준만 늘리지 않는다. 실제 완주·RGB/depth 품질 검증 전에는 해결 완료로 보고하지 않는다.

## 보류한 시연 작업

`mission_test.py`, `test_mission.py`, SIMULATION_ONLY scene/fixture는 **원주 우선 지시 이전에 작성한 미완성 초안**이다. 현재 실행·추가 구현·실물 연결을 하지 않는다. `nav2-sim` adapter는 아직 없으며 이 모드를 실행하면 안 된다. 실물 동작 명령도 없다. 별도 LLM→로봇 위치 찾기/물품 찾기→Nav2 장거리 이동→집기 시도는 원주 해결 후 재개한다. 세 SLAM 파일은 사용자가 같은 구조·수거함 관측만 차이난다고 확인했으며 현재 흰 수거함은 3개다.

`protected_before.json`은 작업 전 보호 파일 SHA다. 이 폴더 밖을 고치지 않는 것이 사용자 최신 제한이다.
