# ORBIT-V2 검토 요청 (2026-12-07) — A단계(바퀴 0 부하 시험)만 먼저

설명·근거: `ORBIT_SIMPLE_V2.md`. 자료: `artifacts/orbit_real_v1/`.
SHA: orbit_simple_v2 f48d4f71, orbit_auto_roi 91dc9362, orbit_simple_ctl 61b4cc6a(불변), 원본 orbit_simple 743caa58(불변).

## 요청
**A (지금):** 파일 2개(`orbit_simple_v2.py`, `orbit_auto_roi.py`)를 Pi `~/p3_capture_runtime_v13l/`에 새로 추가(기존 파일 덮어쓰기 없음) →
사용자가 터미널 1에서 launch를 Ctrl+C로 끝내고 아래로 다시 켬 → 터미널 2에서 `--dry` → `--still 120`.
1. `ROS_LOG_DIR=/dev/shm/ros_log bash ~/p3_capture_runtime_v13l/start_capture.sh`
2. `python3 orbit_simple_v2.py --item chocoemong190_choco --orientation standing --obj-radius 0.02 --dry`
3. 같은 명령에서 `--dry` 대신 `--still 120`

통과 기준: 제어 루프 최대 < 300 ms, odom·joint_states 간격 < .30 s, 라이다 간격 < .40 s, 관절 변화 ≤ .01 rad.
판단이 필요한 것: launch 재시작(팔은 B 자세, 토크 유지 상태)이 괜찮은지.

**B (A 결과와 모의 전체 결과 뒤 따로 요청):** v2 실제 원주 1회.

## 알고 있는 한계
- SD 쓰기 멈춤과 제어 루프 멈춤은 시각이 겹치지만 인과를 직접 증명하지 않았다. 14:32:50의 3.85 s 멈춤 원인은 모른다.
- 멈춤 중에는 Ctrl+C가 모터에 바로 못 간다. 14:31에는 늦어도 약 1.7 s 안에 섰다(라이다). 실제 탑재 펌웨어와 후보 소스의 일치는 미확인.
- 자동 찾기는 실물 한 장소·한 품목(110장)으로만 확인.
- 모의 시험: 정지 시험(발행 0) 통과. 한 바퀴·실패 상황 시험은 최종본으로 다시 도는 중.
