# CAMERA-640x360-01 C4 사전 등록 (prereg) — 변환 자료 재학습 (2026-12-08, Claude) — 실행 0

## 고정 사항 (Lv3 C4 조건)
- 원본 `artifacts/orbit_real_v1`, `artifacts/orbit_train_v1`(색인 v1c ac11d637)은 읽기만 한다.
- 새 폴더: `artifacts/orbit_real_v1_360/`(사진·depth·camera_info), `artifacts/orbit_train_v1_360/`(색인·상자·마스크·결과).
  - 각 파일의 `converted_from_640x480=true`, 원본 SHA, 출력 SHA는 `manifest.jsonl`에 남긴다.
- 학습은 같은 분할·seed·하이퍼파라미터로 3개를 1회씩 돌린다. 결과는 원래 640×480 결과와 나란히 보고한다.
- **주 결과 = 증강 없음.** 보조 조건 1회 = box head의 좌우 이동 증강.
  - 둘 중 무엇을 쓸지는 지금 정하지 않는다. 실물 640×360 자료가 온 뒤 정한다. 변환 holdout 점수로 고르는 것은 금지한다.
- GPU는 Isaac과 동시에 쓰지 않는다. 실행 전 `nvidia-smi`로 다른 GPU 프로세스가 없는지 확인한다.

## 코드 (SHA256 앞 8자리, 실행 때 전체 SHA를 CONVERT.json·extract.json에 기록)
| 파일 | SHA | 원본 대비 |
|---|---|---|
| `orbit_convert_360.py` | 47af17a5 | 새 파일 |
| `orbit_ridge_v2_360.py` | 02be0459 | 원본 fc866c4c 대비 9행 |
| `orbit_box_head_v1_360.py` | 4ddefe57 | 원본 466cb30c 대비: 경로·주석 + 보조 증강 함수(환경변수로만 켬) |
| `orbit_view_ridge_v1_360.py` | 2e77cac2 | 원본 7e159555 대비 5행 |

**변환 규칙(모서리 규약)**
- 컬러: PIL BOX 0.75배 → 480×360, 회색(114) 640×360 화면의 x 80에 붙인다.
- depth: NEAREST 0.75배, 여백 0
- 상자 box·box_auto·box_rev·box_v2: x′=.75x+80, y′=.75y, w·h ×.75, **정수 반올림(≤.5 px)**. 파이프라인이 정수로 자른다.
- target_uv: 소수 2자리
- camera_info: fx·fy ×.75, cx×.75+80, cy×.75, 640×360
- gripper_mask: NEAREST + 여백 0
- 3장 시험(scratch): 상자 안 평균 색이 원본과 .2 이내, 여백 114, depth 여백 0. 예측 K 454.39/454.26/323.27/183.85.

**파이프라인 차이(원본 대비, diff로 보고)**
- 경로를 `_360`으로, 색인을 `index_v1c_360`, 마스크를 `gripper_mask_360`으로 바꿨다.
- ridge carpet 검색: 높이 480→360, x 범위는 **80..560(실제 영상 안)**. 회색 띠를 carpet으로 잡지 않게 하려는 것이다.
- 화소 상수(crop 최소 160 px, 20 px 걸음, cell 20 px)는 화소 그대로 둔다. 같은 값이 .75배 좁은 각도에 해당한다.
- box head 입력: 640×360을 640×640 아래쪽 검정 여백에 붙인다(코드 동일).
- 보조 증강 `ORBIT_BOX_AUG_SHIFT=1`
  - 학습 때만, 고정된 특징 지도에서 열을 표본마다 −3..3칸(칸=20 px, ±60 px) 민다. 빈 열은 가장자리 열 복사, 목표 칸도 같이 옮긴다.
  - seed는 학습 seed(0)의 rng를 그대로 쓴다.
  - 근사다(인코더는 정확히 이동 불변이 아님). 단위 시험 3건 통과(내용과 목표가 함께 이동, 원본 불변).

## 실행 순서 (각 1회, 승인 뒤)
1. `python3 lessons/13-react/orbit_convert_360.py` → 3479+행(색인 3497행 전부 변환, 학습은 review ok·non-excluded 3479)
2. C2 R2 좌표 대응 시험(find_roi, 변환 depth): C2 구현 승인 뒤 같이 한다.
3. `~/IsaacLab/.venv/bin/python lessons/13-react/orbit_ridge_v2_360.py extract` → `fit`
4. `python3 lessons/13-react/orbit_view_ridge_v1_360.py` (ridge 특징 사용)
5. `~/IsaacLab/.venv/bin/python lessons/13-react/orbit_box_head_v1_360.py extract` → `train`(주, 증강 없음)
6. 보조: `ORBIT_BOX_AUG_SHIFT=1 ORBIT_BOX_RESULTS_DIR=artifacts/orbit_train_v1_360/box_view_v1_aug ... train`(같은 특징)

- 디스크: 지금 21 GB 비어 있다. box head 특징 5.1 GiB, 변환 사진 약 1~2 GB가 든다. box head 자체 정지 조건(남는 공간 <10 GiB면 중단)은 그대로다.
  - 결과 보고 뒤 `patch_feats.npy`(5.1 GiB) 삭제 여부는 사용자에게 묻는다.

## 보고 형식
- 세 학습의 주 지표를 원래 640×480 결과와 나란히 적는다.
  - ridge T1 (i)(ii), T3, T4
  - box head 사전값 a/b 대비 중심 오차, IoU, 자동 v2 대비
  - view 각도 오차 median/p90
- 보조 조건은 별도 열로만 적는다.
- 매 표에 한계를 단다: 같은 날·같은 바닥·찌그러짐 없음·변환 자료(좌우 비어 있음)·실제 640×360 검증 0장.
