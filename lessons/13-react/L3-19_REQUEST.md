# REQ-20261204-L3-19 — TACO 육안검토 결과(L3-13 R5 보고) + index_v4 범위 승인 요청

L3-13 회신에서 결과 보고를 "L3-14"로 적었으나, L3-14~18 번호는 원주 촬영 쪽에서 먼저 썼다. 그래서 이 보고의 번호는 **L3-19**다.

## 1. 한 것 (학습·특징·모델·다운로드·로봇 0)
- 시트 49장 전부 판정했다: S1 14·S2 6·S3 21·S4 1·Z 7.
  - Z_05·Z_06은 이번에 새로 만들었다. zoom 요청 24개를 담았다(이전 세션 16개 + 이번 8개).
  - 기존 47장과 sheets_index.json의 기존 항목 SHA는 바뀌지 않았다. 새 항목 2개만 추가했다.
- 결정은 시트를 직접 보고 aid마다 내렸다. 휴리스틱은 zoom 후보 선정에만 썼다.
- finalize와 check를 통과했다: 652개를 정확히 한 번씩 덮는다, 가장 엄격한 판정이 남는다, 시트 SHA가 일치한다, S2/S3/Z 필수 시점이 있다.
  - `test_taco_review_sheets.py` 7개도 통과했다.
- reviewer는 "Claude 시트 육안(사용자 검토 아님)", product_identity_verified=false로 유지했다.

## 2. R5 집계 (`artifacts/external_waste_v3/taco_review_v1/r5_summary.json`, 생성기 `sim/recycle_synth/taco_review_r5.py`)
전체 652개 중 accept 551, reject 101.

| label | train (전→후) | dev | holdout |
|---|---|---|---|
| can | 169→153 | 19→15 | 27→27 |
| pet | 212→177 | 23→18 | 39→33 |
| pack | 28→23 | 9→7 | **6→5** |
| other | 97→72 | 15→14 | **8→7** |

- 0이 된 칸은 없다.
- 작은 칸은 pack/dev 7, pack/holdout 5, other/holdout 7이다. 이 칸들은 수치 판단에 쓰기에는 너무 작다(L3-13 [1] 조건과 같은 맥락).

reject 사유 묶음(사유 문구의 키워드로 묶은 요약이며, 판정 근거는 아니다):

| 사유 | 건수 |
|---|---|
| 흐림·어두움·저해상 | 32 |
| 찢김·납작·조각 | 24 |
| 가림·일부만 보임 | 22 |
| 전면 슬리브/불투명이라 투명 PET로 보이지 않음 (pet만) | 14 |
| 여러 물체·다른 물체가 주 | 5 |
| 종류 불명 | 4 |

- label별로 보면 pet 35+6+5건 중 슬리브/불투명이 14건이다. 이 기준은 판정 중에 내가 정했다. 아래 §4 Q2에서 확인을 요청한다.

## 3. R4 (S3 EXIF 250) / S4
- **R4:** S3 21장에서 회전 후 원본의 bbox와 crop이 다른 물체인 경우는 **0건**이다. 회전 미적용 같은 계통 원인도 없다. 그래서 crop 재생성 제안은 없다.
- **S4 판정:**
  - batch_6/000085 a3275 ↔ batch_6/000010 a3564: **same**. 같은 evian(Mickey) 병이고 같은 흰 책상이다. 병합이 맞다.
  - batch_11/000095 a893 ↔ batch_13/000045 a1577·a1579: **different**. 풀밭의 HAYAT 병과 바위 사이의 Tiger 캔 2개다. crop dHash d=6은 오탐이다.
    - 병합은 묶음을 더 엄격하게 만들 뿐 누출을 만들지 않는다. 그래서 되돌리지 않고 보고만 한다.
  - cross pair taco a4087 ↔ warp_expand x048: **different**.

## 4. 새로 발견한 문제 — batch_6 흰 책상 세트의 train↔holdout 물체 누출
같은 사람이 흰 책상에서 같은 물체 몇 개(Sainsbury's Almond 팩, 오렌지 라벨 병, evian Mickey 병, 유리 jar, 호일 공)를 여러 장 찍었다. 그런데 이 사진들이 서로 다른 그룹으로 나뉘어 있다.

- **holdout** — 그룹 `taco:batch_6/000017`(000017, 000058):
  - a3550 pack, a3552·a3553·a3420·a3421 pet
- **train** — 같은 물체가 나오는 사진들:
  - 000010 a3564, 000021 a3545, 000056 a3424 pack·a3426·a3427, 000060 a3416, 000085 a3275, 000104 a3230
  - 같은 세트로 보이는 것: 000022 a3542, 000039 a3478, 000059 a3417·a3418
- dHash16 ≤30 병합은 장면 구도가 달라서 이것을 잡지 못했다. 사진 단위로는 독립이지만 **물체 단위로는 독립이 아니다**.
- holdout pack 5개 중 1개(a3550), holdout pet 33개 중 4개가 여기에 걸린다.

## 5. 승인 요청 (index_v4 범위)
- **Q1 index_v4 내용:** decisions.json의 final을 반영한다.
  - accept → review_status=accepted_visual
  - reject → excluded, dev/holdout은 eval_included=false
  - TACO training_candidate는 계속 false로 둔다. 학습 허용은 별도 승인을 받는다.
  - 원본, curated_v1, index_v3는 byte 그대로 둔다.
  - 빌더는 decisions.json의 SHA와 check 통과를 입력 조건으로 삼는다.
- **Q2 PET 기준:** 전면 슬리브/불투명 병(Boost, Lucozade, Yazoo, Aloe 등) 14건을 "투명 음료 PET 아님"으로 reject했다. 우리 대상 중 포켓볼 소다는 라벨형·무라벨형 두 가지다. 그래서 슬리브 병을 pet 양성으로 받을지 정해야 한다. 내 권장은 현재처럼 reject다(전면 슬리브는 우리 제품과 외관이 다르다).
- **Q3 batch_6 흰 책상 세트:** 다음 둘 중 하나를 골라 달라. 내 권장은 (a)다. holdout 5개를 잃지만 독립성이 확실하다.
  - (a) 위 사진들을 한 그룹으로 묶고 train으로 보낸다. holdout pack 5→4, pet 33→29.
  - (b) 전부 holdout으로 보낸다. train에서 9개가 빠진다.
  - 둘 다 index_v4에서 role_changes와 근거를 기록한다.
- **Q4:** C3 한계(holdout·dev가 train과 같은 batch를 공유)는 그대로 문서에 남긴다.

## 6. 직접 재판정용 샘플 시트 (경로)
- `artifacts/external_waste_v3/taco_review_v1/S1_08.jpg` — pet, reject 8
- `artifacts/external_waste_v3/taco_review_v1/S1_05.jpg` — other, reject 9
- `artifacts/external_waste_v3/taco_review_v1/Z_06.jpg` — 찢김/납작 경계 사례
- `artifacts/external_waste_v3/taco_review_v1/S3_18.jpg`, `S3_14.jpg` — §4 누출
- `artifacts/external_waste_v3/taco_review_v1/S4_00.jpg`
- 판정 기록: `artifacts/external_waste_v3/taco_review_v1/decisions.json` (SHA 8702e42a0278b2e2…). views 49개와 final 652개가 들어 있다.

## 7. 하지 않은 것
- 학습, 특징 추출, 모델/임계값 선택, holdout 예측.
- 재라벨.
- crop 재생성.
- 원본·curated_v1·index_v3 수정.
- index_v4 생성(승인 뒤 한다).

## 8. 회신 반영 결과 (Lv3 조건부 승인 C1~C4 → index_v4 생성)
- 출력: `artifacts/external_waste_v3/index_v4/` (registry.json ec941930…, manifest.jsonl 76aed090…). 전체 SHA 목록은 `artifacts/external_waste_v3/index_v4.SHA256SUMS`.
- 입력으로 쓴 regroup 목록: `artifacts/external_waste_v3/taco_regroup_v4_desk_set.json` (19행).
- role_changes 6건: a3550 pack, a3552·3553·3420·3421·3557 pet. 모두 holdout→train.
- reason_code: pet_full_sleeve 10, pet_opaque_body 4, blur_dark_lowres 32, torn_flattened_fragment 24, occlusion_or_sliver 22, multi_object_or_other_item 5, type_unclear 4.

갱신 집계(accept 기준, index_v4):

| label | train | dev | holdout |
|---|---|---|---|
| can | 153 | 15 | 27 |
| pet | 182 | 18 | 28 |
| pack | 24 | 7 | 4 |
| other | 72 | 14 | 7 |
