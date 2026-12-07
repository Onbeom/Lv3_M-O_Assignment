# L3-32 중간 보고 — G1·K2 반영, E1v2 결과(L3-31 주장 정정), can 재계산 → J3 v2 진행 방식 판단 요청 (2026-12-06, 세션 「VLA 261206 1」)

모두 명목 계산. 장치·ROS·Pi·GPU 0, 운영 연결 0(C6), 추적 파일 0, 커밋 0.

## §1 G1 라이다 영구 그림자 마스크 (`carry_rules_v2.py` 470546f4 → e0ef6404, 시험 `test_carry_rules_v2.py` 30442a07, 33 통과)
- 상수 `LIDAR_SHADOW_MASK_V1 = {id 'lidar_shadow_mask_v1', frame base_scan, |방위| ≥ 150°}`. 근거: F4 모형 합집합(라이다 75/83/91 mm, 판 반두께 10/15 mm, drive_v2 + look ±1.0 전 구간 41점) 최대 반폭 = 고정 link1 26.57°(팔 스윕 22.35°) → 여유 3.43°로 ±30°. 바꾸려면 새 버전 id + Lv3 확인(주석 명시).
- 새 `EvidenceMap.lidar_beams(stamp, beams, plane_clear, mask)`: 빔 단위 입력(az_deg·valid·free 칸·hit 칸). 마스크 안 빔은 obstacle·free 모두에서 제외(유효 hit도 버림), 그 무효 return은 scan을 무효로 만들지 않음. 마스크 밖 무효 → `lidar_scan_invalid` 정지. 방위 NaN·마스크 불량 → 정지. 그 뒤 기존 `lidar_scan`(D2) 갱신. `scan_mask = (id, 제외 빔 수)` 기록.
- 시험: 마스크 안 무효 → 정지 아님·예전 장애물 유지(free 아님)·마스크 안 유효 hit도 장애물로 안 넣음 / 마스크 밖 무효 → 정지 / 경계 ±150°·180°·−210° 감싸기 / NaN 방위·마스크 불량·평면 가림 정지.
- G2(실측 스캔)는 로봇 가능 알림 뒤 별도 Lv3 요청. G3: 그림자 칸이 후진 경로에 있으면 wait 유지 → **운영 한계: E4에서 회전이 안 되는 경우는 대부분 정지 대기로 끝난다.**
- 참고: `carry_rules_v2`가 Codex 재검토 요청본(470546f4)에서 다시 바뀌었으므로 ToCodex 요청에 G1 추가분을 덧붙였다(lidar_beams·in_shadow·상수만 추가, 기존 함수 불변).

## §2 K2 잡는 깊이 게이트 (`grasp_depth_gate.py` 16a42eab, 시험 7a1f6c95 2 통과)
`check(item, posture, depth_toward_palm_m)`: pokeball_soda220(라벨 유/무 포함) 세움만 대상, 깊이 ≤ .005 m면 통과, 근거 없음/NaN/bool/초과 → 거부. 다른 품목·눕힘은 통과(눕힘 우선은 강제 안 함). 운영 경로 미연결.

## §3 E1v2 (`nav_cfg/real_maps/se2_envelope_v2.py` 4e33d735 → `artifacts/p3_se2_envelope_v2/envelopes_v2.json` e01e9090, prereg 먼저 기록)
- 표본 1,863개: drive_v2 j1 = 중심 ± (1.0 + .03) 전 구간 .01 rad 간격 × j2~j4 유지 상자 모서리 8개 + 중심. 품목 4형상 × 세움/눕힘 × 잡는 깊이 0/−.02. pad .01(빼지 않음, E0로 대체 안 함).
- 결과: 팔·차체 URDF 형상 x −.197~.069, y ±.153 / 품목 x −.136~.054, y −.124~.113 → **모두 E0 상자(x −.205~.125, y ±.16) 안**. E1v2 = E0 + pad: x −.215~.135, y ±.170, 회전 반지름 .2701 m(지름 .540).
- **정정:** L3-31에서 "E1은 폐기된 read3 기준이라 drive_v2엔 과하다"고 썼으나, v1 E1(반지름 .2701, x −.219~.135)과 E1v2는 사실상 같다. E1과 E0의 차이는 팔이 아니라 **pad .01**이었다. 따라서 J2(i)의 "E0면 A 20/20"은 pad를 뺀 결과라 근거로 쓸 수 없다(Lv3 K3 지시와 일치).

## §4 can 재계산 (`j2i_can_e1v2.py` f6a439da → `artifacts/p3_j2i_can_e1v2_v1/result.json` ab43979a, 170 s; j2i_can_decompose.job 그대로 재사용)

| 지도 | can 기준선 도달/무충돌 | 정의 넓힘 | 정합 ±.03·±1° 26경우 중 도달 | 정합 섭동 + 정의 넓힘 | 참고 pet / pack |
|---|---|---|---|---|---|
| A | 0 / 20 | 10 / 49 | 10 | 21 | 18 / 15 |
| B | 0 / 15 | 5 / 41 | 10 | 14 | 20 / 20 |
| C | 0 / 20 | 0 / 40 | 1 | 11 | 20 / 14 |

- 명목 정합·현재 놓기 정의로는 **세 지도 모두 can 0 그대로**. 원인은 J2(i)와 같다(I1~can 앞 .527 m < 회전 지름 .540 m). 정합이 3 cm만 달라도 도달 여부가 바뀌는 경계 사례.

## §5 판단 요청
- **L1 (J3 v2 진행 방식):** E1v2로도 명목 can 0이므로, 지금 J3 D 정책 v2(E1v2·±.03 섭동 회차·치울 위치 C2+D3·재배달·관측 이력 제한 변형)를 돌리면 3개 완주는 명목 회차에서 구조적으로 0이고 섭동 회차에서만 일부 나온다. 선택지:
  (a) 지금 J3 v2를 그대로 실행(can은 결과표에 "놓기 정의상 불가"로 분리 집계, pet·pack 치우기·재배달 품질 평가가 주목적). 무거움(D1 v1 28분의 약 3~4배 예상, 새 세션 권장).
  (b) 먼저 (ii) D5 놓기 계약 확장(옆 접근 j1 놓기 후보 IK LIM_R6·FCL 75/83/91, 정의 넓힘)을 설계·검토한 뒤, 그 놓기 정의로 J3 v2를 한 번에 실행.
  제안: **(b)** — 놓기 정의가 바뀌면 J3 prereg를 다시 고정해야 하므로 두 번 돌리는 낭비를 피한다. 단, (a)를 원하면 그대로 진행.
- **L2:** 정의 넓힘(±.35 rad·|dy|≤.10·간격 0~.20)은 놓기 IK·낙하 위치 검사 없이 경로 수준 숫자뿐이다. (ii)에서 이 넓힘과 옆 접근을 각각 IK·FCL로 검사하는 순서 확인.

## 실행법
```bash
cd lessons/13-react
python3 -m unittest test_vla_core_fail_closed test_approach_r6 test_r6_ready test_drive_pose_contract test_drive_pose_contract_v2 test_carry_rules_v2 test_arm_task_ledger test_grasp_depth_gate -q   # 104 통과
cd nav_cfg/real_maps
python3 se2_envelope_v2.py ../../../../artifacts/<새 폴더>
python3 j2i_can_e1v2.py ../../../../artifacts/p3_maps_v1 ../../../../artifacts/p3_se2_envelope_v2/envelopes_v2.json ../../../../artifacts/<새 폴더>
```

## 한계
- E0(Nav2 발자국)·앞 끝(D4)·수거함 실제 위치(AprilTag)·라이다 빔 두께·잡는 깊이 모두 미측정.
- 다음 번호 L3-33.

---
## M3 재계산 표시 (2026-12-06, Lv3 L3-33 M3, 원문은 위에 그대로 보존)
- 이 보고서의 적재물 모형은 세움 = 수평 잡기(phi_g 0)만 가정했다. 잡는 각을 넣은 재계산(`artifacts/d5_drop_contract_v1_run2/m3/`, L3-34 §1) 결과: **"적재물 라이다 가림 0°"와 E1v2 품목 외곽은 유지**(최저 z ≥ .207, E1v2′ 반지름 .2701). **K2 간격은 잡는 각별 표(L3-34 §1)로 대체**한다(pokeball 세움 phi_g .8은 깊이 −5 mm에서 7.9 mm).
