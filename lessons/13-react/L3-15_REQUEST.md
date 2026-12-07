# L3-15 검토 요청 — 원주 촬영 B왼 묶음 v13d (2026-12-04, Claude)

실물 실행 0. 모두 PC 모형·시험. 승인 범위가 정해지면 사용자에게 Pi 전원을 요청한다.

## 1. 요청 항목
| # | 내용 | 근거·산출 |
|---|---|---|
| C1 | 계약 v5(side left/+1, 초기 반경 거부) | `capture_limits_v2.py` 644ab4ec, `test_capture_contract_v5.py` |
| C2 | 라이다 75/83/91 mm 모두 ≥13.69 mm, j1 ±15° 대칭 | `artifacts/capture_pose_v2/lidar_measured_v2/` |
| C3 | 거리표 | `distance_table_v1.json` |
| C4 | 프로파일 `initial_radius_range_m` = **[.48,.53]**(594건 완주). (a) 배치 조건 .50 m 테이프 (b) odom 반경 보정 안은 채택 안 함 (c) 범위 부족은 사후 영상 확인 | `lap_sim_v2/` |
| C5 | read6→B 펴기→j1 회전 계획 unfold **15c6a3f6** / fold **d36ae6d1**, 496 mA | `move_plan_v1/` |
| C5' | **라이다 시작 접촉 예외 허용 쌍 3개**(link5·gripper_left·gripper_right). 2쌍 고정이면 표본 0 거부 | CAPTURE_POSE_V2.md C5 |
| C6 | `r6_capture_move.py`: 계획의 envelope id+SHA로 결합, **허용 = capture_side_v2만, capture_read3_v1은 철회(계획 거부)**. "계획 SHA만 변경" 조건과 다르게 envelope 결합 코드가 바뀐 점을 판단 요청. v1 파일 byte 불변, LIM_R6 SHA 6c9f76ee 불변 시험 유지. `artifacts/capture_limits_v1/RETRACTED.md` | `test_r6_capture_move.py`(v2 계획으로 전환, 철회 거부 시험 추가) |
| C6' | `make_capture_profile.py`가 v4(read3) → **v5(B왼, side/direction/radius [.48,.53])** 프로파일을 만든다. 시험 고정 대상 위치를 차체 옆으로 옮김, swept .2744(R 조건 .391 ≤ .48) | `test_make_capture_profile.py` 17 |
| C7 | 단계2 `stage2_guard.py`: 같은 날 로그에서 직전 회차 종료 후 60 s 전 시작 거부(ROS 전), 회차별 j2/j3 전류 중앙·최대 기록, 2 s 이동 중앙이 기준(그날 첫 회차 중앙)×1.15 초과 시 정지. 전류 없으면 정지 | `test_stage2_guard.py` 8 |
| C7' | 전류 출처: **overlay v2 플러그인 C++ 변경** — j1~j4 effort state interface = read_all 버퍼 264..271 × 2.69 mA(버스 추가 전송 없음, command 없음). 헤더 4개·opencr.cpp 불변. Pi는 새 폴더 `~/p3_capture_overlay_v2`, 스크립트 `pi/p0p4_overlay_build_v3.sh`(ldd를 source 사슬 안에서) | `artifacts/r6_capture_overlay_v2/`, `test_capture_overlay_v2.py` 13(pty 실제 .so, effort 시험 포함) |
| 분할 | `capture_split.py`: 6묶음×6° 층화, run_id seed, ±5° gap, key_view 포함 위치 우선 | `test_capture_split.py` 3 |
| 신규(사용자) | **깊이 이탈 확인 정지**: \|깊이−시작 깊이\| > .05 m → 정지(`depth_check_pause`), 정지 관측 뒤 최신 RGB를 run 폴더에 저장·모니터에 열고 `[Y/n]`. Y면 같은 폴더·같은 진행각에서 새 세션으로 이어 돈다(새 시작 깊이, 완료 조건은 진행각만), 이어가기 전 스냅샷·clear·팔 0.01 rad 재확인. n/EOF면 종료. 기존 `excessive_radius_error`(>max(.10,25%))는 그대로 즉시 정지 | `orbit_capture_model.py`, `orbit_capture_ros.py`, `test_depth_check.py` 3 |
| 신규(사용자) | 회차 13개: 5종×세움/눕힘 10 + 구긴 3(콜라·초코에몽 2종, 플라스틱 병 제외), `--orientation crushed` 추가 | |
| v13d | `artifacts/pi_capture_release_v13d` 37파일, SHA256SUMS **91dd20c4…**, CHECKS 실패 0, /cmd_vel pi_exec_cont 1개. 영수증 초안 `..._v13d_records_draft`(manifest 9c67aca7…, approval a121d3de…, review_turn 미정) | `test_release_v13d.py` |

## 2. 회귀
ROS 환경(`source tools/lyrical_env.bash`)에서 전체 시험 통과(366+ 통과, 3 skip: v1 overlay handover = 철회 계획 사용). `test_release_v13.py`(v13c 재현)는 현재 소스에 v2 의존이 생겨 3개 실패 — v13c 산출물은 불변.

## 3. 판단 요청
1. C5' 허용 쌍 3개 2. C6 envelope 결합 변경 3. C7' C++ 변경과 Pi v2 빌드 4. 깊이 확인 정지·이어가기(.05 m, 운용자 Y) 5. v13d·영수증 초안(단계1 = capture-move unfold1/fold1, ≤900 mA) 6. 실행 순서: Pi 켜기 → P0~P4 v3 → v13d 복사 → 단계1 왕복 → 프로파일 measure/build → 단계2 원주 13회.

## 4. 한계
명목 URDF·메시, 라이다 모형 높이는 실물과 다름(read6 겹침). 전류 기준은 그날 첫 회차라 첫 회차 자체 이상은 못 잡음. 깊이 .05 m는 C4 정상 ±.02 기준 추정값.
