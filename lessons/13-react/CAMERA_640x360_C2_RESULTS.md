# CAMERA-640x360-01 C2 구현·R1 결과 (2026-12-08, Claude) — PC 로컬만, Pi 배포·실물 0

근거: Lv3 2차 회신 "C2 구현 조건부 승인". 표는 `CAMERA_640x360_C2_TABLE.md`(62fd289a).

## 바꾼 파일 (SHA256 앞 8자리, 변경 전 → 후)
- 변경 전 사본: `artifacts/camera_c2/before_src/` + `before_src_SHA256SUMS`
| 파일 | 전 | 후 | 내용 |
|---|---|---|---|
| `camera_scale.py` | 새 파일 | 230a8bdd | s=fx/605.850769, length round(c·s), count round(c·s²), point/box 기준 K 경유. 기준 K면 입력 그대로. camera_info 없음·크기 불일치·미검토 해상도·주점 20 px 밖은 `CameraScaleError`(fail-closed) |
| `orbit_auto_roi.py` | d8ca79a9 | 1d2875a6 | MIN_PX·PAD·바닥 최소 점·GRIP_BOX를 CS로. 거부 시 ok=False, `camera_info 거부: …` |
| `orbit_multi_v1.py` | a48a8b61 | d46e53f6 | GRIP_BOX 중복 제거(orbit_auto_roi.grip_box), 윗면 30 px·150 px 검사·기본 margin을 CS로. 거부 시 종료 코드 2 |
| `orbit_simple_v2.py` | 7b324940 | 36ac1b27 | 기본 margin을 CS로 |
| `pi_pick_ik.py` (lessons 원본만) | 992e1b8d | 34466ddc | camera_info 크기 대조, min_pixels·추적 정규화(640·s)·최소 품질·verify 반경/점 수를 CS로. 거부 시 None |
| `make_capture_profile.py` | 30def042 | 608aca3a | parse_roi의 640×480 경계 제거(roi_target이 실제 영상 크기로 거부) |
| `orbit_dataset_audit.py` | 23e141bb | 391490b9 | 기대 크기 = 같은 폴더 camera_info.json, 없으면 bad |
| `test_make_capture_profile.py` | (같은 이름) | 4c4f4050 | parse_roi 경계 시험을 roi_target 실제 크기 거부 시험 3건으로 옮김 |
| `test_camera_scale.py` | 새 파일 | 4075f282 | 기준 항등·640×360 값·거부 7+1경우 |

- **바꾸지 않은 것:** v13o·v13l 묶음 안의 pi_pick_ik 사본, Pi의 orbit_simple_v2·orbit_multi_v1 사본(나중 새 판으로), demo search_spin(시연 세션 담당), CRUSHED 촬영(640×480 유지), robot.launch.py 외 launch.

## R1 640×480 동일성
- 도구 `camera_c2_r1.py` (d9104683): 기록 depth·camera_info로 find_roi(337장), combine(12회차), view_extremes(674 = 337×반경 2쌍), pi_pick_ik detect/track(90장×4색×3, 값 있는 결과 236).
  - 표본: 회차마다 앞 10장 + 그 뒤 16장마다.
  - pi_pick_ik는 노드 stub(항등 변환)로 화소 경로만 본다. 기하 검증이 아니다.
- 결과
  - 변경 전 `r1_before.json` 08c5484b, 변경 후 `r1_after.json` 41565ac9.
  - 두 파일 차이는 `src` 경로와 모듈 SHA뿐이다. 함수 출력 4부분의 정규 JSON 해시는 둘 다 **5eeacc0c**이고, 항목별 불일치는 0이다.
- 단위 시험
  - test_camera_scale 3, test_make_capture_profile 23(첫 실행에서 의도한 변경 때문에 1건 실패 → 시험을 실제 크기 거부로 옮긴 뒤 통과)
  - test_orbit_multi_v1 11, test_orbit_simple_v2 21, test_orbit_simple 13, test_pc_all_safety 17, test_r6_ready 9 통과

## R2 640×360 좌표 대응 (C4 1단계 변환 자료, 1회)
- 실행: `camera_c2_r1.py --src lessons/13-react --data artifacts/orbit_real_v1_360 --index artifacts/orbit_train_v1_360/index_v1c_360.jsonl` → `artifacts/camera_c2/r2_after_360.json` (ec4341b8).
  - C4 파이프라인 안의 2단계는 `set -u` 상태에서 ROS 환경 스크립트를 불러 조용히 실패했다(하네스 오류, 출력 없음). 학습 입력이 아니어서 파이프라인은 계속됐고, R2는 같은 명령을 따로 1회 돌렸다.
- 대조 `artifacts/camera_c2/compare_r2.py` (cf11a4d3) → `r2_compare.json` (510f1ba2). 기준: ROI 중심이 x′=.75x+80, y′=.75y에서 ±6 px, 같은 ok/이유.
| 항목 | 결과 |
|---|---|
| find_roi ok·이유 같음 | 333/337 |
| ROI 중심 ±6 px (둘 다 ROI 있음) | 323/324 |
| combine(정지 10장) 찾음 여부·문구 같음 | 11/12, 중심 차이 ≤1.0 px |
| view_extremes 거부 여부 같음 | 674/674 |
| pi_pick_ik 값 있음↔없음 (색 4×3 × 90장) | 같음 1066, 없음→있음 10, 있음→없음 4 |
- 다른 장(이유만, 상수는 맞추지 않음):
  - coke250_lying i325, pokeball_label_lying i5: 480에서 "물품 크기 덩어리 없음" → 360에서 후보 1개.
    - i5는 목표가 아닌 다른 덩어리(xy .105,.601)가 360에서만 후보가 됐다. 그래서 그 회차 combine이 "8/10장" → "장마다 찾은 위치가 다름"으로 바뀌었다(fail-closed 쪽).
  - pokeball_label_lying i13: 480 후보 1 → 360 "덩어리 없음".
  - pokeball_label_lying i145: 480 후보 1 → 360 "후보 2개".
  - pokeball_nolabel_standing i6: ROI 중심 7.2 px 차이.
  - 추정 원인: depth를 NEAREST로 .75배 줄여 덩어리 경계·화소 수가 달라짐 + 개수 기준 round(150·s²)=84 경계 근처. 실제 640×360 depth의 화소 배열은 변환본과 다르므로, 이 차이는 실물 자료로 다시 본다.

## Lv3 판정 (12-08)
- R1 byte 동일(함수 출력 5eeacc0c 전·후 일치) 확인 처리.
- R2 결과 그대로 수용. 어긋난 장 5개는 상수를 맞추지 않고 원인 추정을 한계로 둔다.
- **640×360 실물 검증 때 다시 볼 목록:** pi_pick_ik 값 없음→있음 10건, 있음→없음 4건(`artifacts/camera_c2/r2_pick_recheck_list.json`), find_roi 다른 장 5개(위 목록).
- R2 하네스 실패(C4 스크립트 안 `set -u` + ROS 환경)와 따로 돌린 1회는 위 R2 절에 적었다.

## 한계
- 실제 640×360 영상·camera_info 0장. 예측 K(454.39/454.26/323.27/183.85)로만 시험했다.
- K2′ 깊이 게이트는 depth에 의존하므로 실제 640×360 depth 확인 전까지 not_ready(Lv3 정정)다.
- robot.launch.py의 Pi 반영은 별도 요청이다.
