# CAMERA-640x360-01 C2 — 실행 경로 화소 상수 표 (2026-12-08, Claude) — 표만, 코드 0

## 처리 규칙 (공통)
- 축척 `s = info.k[0] / 605.850769`이다. 기준은 640×480 실측 fx이고, 640×480이면 s=1, 640×360 예측은 s=.7500이다.
- 상수 종류별 처리:
  - **길이(화소 거리):** `round(c·s)`
  - **개수(화소 수, 면적):** `round(c·s²)`
  - **화면 위치(좌표):** 기준 K로 각도를 구한 뒤 현재 K로 옮긴다. `u′ = (u − 324.365814)·s + info.k[2]`, `v′ = (v − 245.139175)·s + info.k[5]`
- **좌표 규약:** 화소 모서리 기준이다. 변환식 x′=.75x+80과 같다. 중심 규약(.75x+79.875)과의 차이 .13 px는 무시한다.
- **640×480에서 byte 동일:** s=1이면 round(c·1)=c이고, 위치는 K가 같으면 항등이다. 회귀 시험으로 증명한다(아래 R1).
- 개수 상수 근거: 화면 화소 수는 같은 물체·같은 거리에서 s²배(.5625)로 준다.
  - 단, depth 점을 3D로 센 개수도 정렬 depth 해상도를 따른다. 그래서 s²를 쓴다.

## 표
| 파일:행 (SHA 앞 8) | 상수 | 종류 | 처리 |
|---|---|---|---|
| orbit_auto_roi.py:28 (d8ca79a9) | `GRIP_BOX=(270,245,480,480)` 그리퍼 잡음 자리 | 위치 | K 기준 좌표 옮김. 640×360 예측 (282.6,183.7,440.1,360.0), 화면 밖은 자름 |
| orbit_auto_roi.py:24 | `MIN_PX=150` (STRIDE 2 솎은 화소 수) | 개수 | round(150·s²) → 84 |
| orbit_auto_roi.py:26 | `PAD=8` ROI 여백 | 길이 | round(8·s) → 6 |
| orbit_auto_roi.py:23 | `STRIDE=2` 솎기 간격 | 표본 간격 | **유지**(개수 기준은 MIN_PX에서 보정) |
| orbit_auto_roi.py:110 | `ok.sum() > 500` 바닥 맞춤 최소 점 수 (솎은 화소) | 개수 | round(500·s²) → 281 |
| orbit_auto_roi.py:104 | 깊이 유효 비율(%) | 비율 | 유지 |
| orbit_auto_roi.py: H/TOP/R/WIDTH/MERGE | 미터 단위 | 3D | 유지 |
| orbit_simple_v2.py:209 / orbit_multi_v1.py:251 | `--margin-px 40` | 길이 | 기본값을 round(40·s)로. 사용자가 값을 주면 그대로 쓴다 |
| orbit_multi_v1.py:110 (a48a8b61) | `GRIP_BOX` (orbit_auto_roi와 같은 값을 따로 정의) | 위치 | orbit_auto_roi 함수를 하나만 쓰게(중복 제거) |
| orbit_multi_v1.py:134 | 윗면 `30 <= hi[1]` 화면 위 30 px | 길이 | round(30·s) |
| orbit_multi_v1.py:507 | 계산과 실제 차이 `> 150 px`면 시작 안 함 | 길이 | round(150·s) |
| orbit_multi_v1.py:121–122 주석 | 실물 오차 75/32/37/59 px (640×480 기록) | 기록 | 주석에 "640×480 기준" 표시만 |
| orbit_simple_v2.py / orbit_multi_v1.py `roi_object_points(..., lo=150, hi=1500, stride=2)` | lo/hi는 mm 깊이, stride는 솎기 | 3D·간격 | 유지 |
| demo pi/search_spin.py (3c8d6068) | 자체 화소 상수 없음. `find_roi`(GRIP_BOX·MIN_PX·PAD)를 가져다 씀 | — | orbit_auto_roi 변경을 따른다. **시연 실물 순서가 끝난 뒤** 「Demo_owner_contract.py 중간 시연」이 반영한다(Lv3 C1(b)) |
| pi_pick_ik.py:438 (992e1b8d; v13o·v13l 복사본 같음) | `abs(u-track_u)/640` 추적 점수 | 정규화 | `/info.width` 대신 `/(640·s)`로 같은 각도 정규화. 640×480이면 동일 |
| pi_pick_ik.py:65 | `min_pixels 60` 색 덩어리 최소 화소 | 개수 | round(60·s²) → 34 |
| pi_pick_ik.py:91–92 | `verify_hand_px 150`, `verify_floor_px 150` (3D 점 개수) | 개수 | round(150·s²) → 84 |
| pi_pick_ik.py:373–374 | 가장자리 3/4 px (잘린 물체) | 경계 | 유지(화면 끝 판정) |
| pi_pick_ik.py:424 | `[::4]` 솎기 | 간격 | 유지 |
| pi_pick_ik.py:65 `s_min 110, v_min 60` | HSV 값 | 색 | 유지 |
| make_capture_profile.py:508–509 (30def042) | ROI ≤ 640×480 | 경계 | 인자 검사에서 빼고 measure 때 실제 영상 크기로 검사(roi_target:245에 이미 있음) |
| orbit_dataset_audit.py:35,37 (23e141bb) | 크기 (480,640)만 허용 | 경계 | 같은 폴더 camera_info.json의 width/height와 대조. 없으면 거부 |
| orbit_capture_ros.py:152 (fff589e4) | camera_K 대조 0.01 | 프로파일 | **유지**(원주를 다시 하면 프로파일을 새로 만든다) |
| orbit_capture_ros.py:46 | ROI 화면 안 검사 | 경계 | 이미 영상 크기 기준이라 유지 |

## 바꾸지 않는 것
- 옛 VLA `real_vla_slam*.py`의 320×240 강제: 지금 경로가 아니라 표시만 한다.
- GPU/isaac_ros/yolo launch: 안 씀.
- 합성 `sim/`: 범위 밖이다.

## 시험 (C2 구현 때)
- **R1 640×480 byte 동일**
  - 입력: `artifacts/orbit_real_v1`의 기록 depth·camera_info. 원주 회차마다 정지 10장과 도는 중 표본을 쓴다.
  - 대상: 변경 전과 후 코드의 `find_roi`·`combine`·`check_ends`(multi)·pi_pick_ik `detect` 점수.
  - 기준: 출력 JSON이 byte 같아야 한다.
- **R2 640×360 좌표 대응**
  - C4 변환 자료(depth 최근접 .75 + 여백)로 find_roi를 실행한다.
  - 기준: ROI 중심이 x′=.75x+80, y′=.75y에서 ±max(3 px, PAD)이고, 같은 장에서 후보 판정(ok/거부 이유)이 같아야 한다.
  - 다르면 장 목록과 이유를 보고한다.
- 실물 640×360 시험은 0이다.
