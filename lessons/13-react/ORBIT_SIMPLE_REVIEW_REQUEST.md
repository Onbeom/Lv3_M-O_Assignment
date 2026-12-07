# 검토 요청 ORBIT-SIMPLE-20261207 (「VLA261201 1」 → 「Lv3 검토세션」)

요청 시각 2026-12-07. 「Lv3 검토세션」이 지금 세션 목록에 없어 파일로 남김. 승인·조건·반려와 이유를 아래 '회신'에 적어 주세요.

## 범위
- 새 파일만: `lessons/13-react/orbit_simple_ctl.py`, `orbit_simple.py`, `test_orbit_simple.py`, `ORBIT_SIMPLE.md`.
- 기존 v13l/v13m Pi 파일·state·추적 파일 변경 없음. 실물 실행 없음.

## 설계 요점(검토할 점)
1. 팔 명령 0: 촬영 자세(B)는 기존 `unfold_only.sh`로 펴고, 토크 유지 overlay launch(`start_capture.sh`)를 그대로 씀. joint1 추종 없음(대상이 정옆 ±90°일 때 B 자세가 대상을 화면에 넣는다는 전제 — 0-BI의 "j1 정상상태 약 76°").
2. 대상 위치는 정지 상태 ROI 깊이 10회 중앙값 → odom 고정(흩어짐 >3 cm면 시작 거부). 이후 원주는 odom만으로 제어(영상 빠져도 정지 안 함).
3. 제어: vx 0.04 고정, wz = s·v/r0 + s·1.2·(d−r0) + 0.8·(φ−φ0), |wz|≤0.20. 시작 때 제자리 회전으로 φ를 ±90°에 맞춤(r0 ≥ 0.35 m 조건, 뒤 모서리 0.26 m).
4. 정지 조건: Ctrl+C, 1바퀴, odom·scan 0.5 s 끊김, 팔 관절 시작 대비 0.05 rad 초과(처짐·토크 상실), 거리 오차 0.10 m 초과, 전방 ±35° 0.25 m 장애물 10 s(그동안 정지 대기). 스크립트가 죽으면 Pi twist lease 0.6 s로 정지.
5. 저장: 5 Hz, 컬러–깊이 짝 0.05 s 안만, 별도 스레드·큐 4(넘치면 버림), PNG level 1, frames.jsonl에 odom·카메라→odom 4×4·관절.

## 시험
- `python3 -m unittest test_orbit_simple` 6개 통과(차동 구동 모형: 왼/오른쪽, 시작 방위 60°, 반경 0.35/0.8, 바퀴 미끄럼 15% 5 seed — 최대 거리 오차 <4 cm, 방위 <10°).
- ROS 모의·실물 시험 없음. 실물 첫 단계는 `--dry`(대상 위치·계획 출력만).

## 12-07 추가 수정(모의 시험 뒤) — orbit_simple.py a05bf815…, orbit_simple_ctl.py 625ee13c…
1. 결함 수정: 주 루프 `spin(0.0)`이 콜백을 한 번도 안 돌려 0.5 s 만에 sensor_stale 정지 → 매 주기 남는 시간에 콜백 처리.
2. 대상 측정: 깊이 중앙값(바닥을 대상으로 잡던 문제) → ROI 점을 odom으로 옮겨 바닥+2 cm 위 점만, 보이는 면→중심축 r·2/π 보정.
3. Pi pi_exec_cont 전방 규칙(±20°, self .22, 3번째 최소, <.30 정지/<.70 감속 — vx만 줄이고 wz 유지)을 재현해 wz도 같은 비율로 줄임.
   스크립트 대기 기준 .32(> Pi .30)라 Pi가 vx=0·wz≠0으로 제자리 회전하는 상태를 피함.
4. 원주 띠(r0±.20) 라이다 점: 시작 전 3개 이상이면 거부(`--no-ring-check`로만 우회), 원주 중엔 진행 앞 60° 띠에 3개 이상이면 대기(완전히 비어야 재개), 10 s면 정지.
5. 시작 전 정렬 뒤 화면 예상 위치(카메라→차체 TF 고정 가정)가 가장자리 40 px 안이어야 시작. 예외 시에도 정지·summary 기록.
6. ROS 모의(`orbit_simple_mock.py`, `run_orbit_mock.sh`, 도메인 78): normal 완주(대상 오차 8 mm, 원주 프레임 전부 대상 화면 안), sag→arm_moved,
   wall 감속 완주, block 시작 거부, blockforce 대기 후 정지. 단위 시험 11개 통과.
검토 요청 점: (a) 띠 반폭 .20·앞 60°·점 3개 기준, (b) 라이다보다 낮은 물체는 못 보는 한계(눈 확인으로 둠), (c) 실물 첫 단계 `--dry` 뒤 실제 원주 1회 진행 가능 여부.

## 회신
- 12-07 Lv3(「프로젝트3 검토 세션」) **조건부 승인**: `--dry`는 바로 가능. 실제 원주 1회는 C1~C4 반영·C5 확인 보고 뒤(확인만, 재검토 아님).
  C1 joint_states 신선도 / C2 띠 [r−.21, hypot(.205,r+.16)+.05]·원주 중 현재 d 중심 / C3 시작 5장 중 3장·원주 중 연속 2장(점 1개도) /
  C4 SignalHandlerOptions.NO·finally send try·Ctrl+C 모의 / C5 B 자세 팔–대상(h .170) 여유.
  b: 눈 확인 동의(r0+.35 안 낮은 물체 확인, Ctrl+C 준비, summary ring_check='lidar+operator').
  c: --dry → 반영 보고 → 실제 원주 1회(v .04, Pi safety 켠 채), 끝나면 summary 항목과 대상 화면 안 프레임 비율 보고.
- 12-07 반영 보고 보냄(orbit_simple 743caa58, ctl 61b4cc6a): 시험 14, 모의 8경우 기대대로, C5 r0 .35 최소 9.1 cm → r_min .35 유지. 확인 회신 대기.
- 12-07 Lv3 확인: C1~C5 **승인**, 추가 조건 없음. 실제 1회 뒤 summary(reason, lap_deg, max_radius_err, 저장/버림/skipped, min_pi_speed_factor, ring_check)·화면 안 프레임 비율·대기/정지 원인 보고.
