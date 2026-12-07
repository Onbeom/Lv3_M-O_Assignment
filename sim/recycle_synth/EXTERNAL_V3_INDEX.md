# 외부 실사 crop 통합 색인 v3 (TACO + WaRP) — 2026-12-04

**현재 사용본: `artifacts/external_waste_v3/index_v3/`** (L3-12 조건부 승인 + C1 반영). index_v2는 내용이 같지만 육안기록 강제 전 빌드라 기록만 남긴다.

메타데이터 색인만 만들었다. 학습·특징 추출·모델 실행·다운로드는 하지 않았다. 원본 manifest 2개(WaRP index_v2, TACO curated_v1)는 SHA로 불변을 확인했다.

## 실행
```
python3 -I sim/recycle_synth/external_dataset_v3.py source-hash <TACO.zip> <taco curated_v1/manifest.jsonl> <새 out.json>
python3 -I sim/recycle_synth/external_dataset_v3.py build <warp index_v2/manifest.jsonl> <taco manifest> <source_dhash.json> <visual_check.json> <새 out_dir>
python3 -m unittest test_external_dataset_v3 test_external_dataset_v2   # sim/recycle_synth 안, 15개 통과
```

## TACO 중복 처리
- curate_v1이 찾은 역할 간 근접 중복 1건(ann 3464 holdout / 3547 train, crop dHash 3)은 같은 장소에서 같은 병을 두 번 찍은 사진이다(batch_6/000047·000019, 직접 확인).
- 원본 사진 전체 dHash16도 비교했다(사진 454장). 같은 장면 쌍은 거리 7·12·23·26, 그다음 쌍은 47부터(다른 장면). 기준 ≤30.
- 규칙: crop dHash ≤6 또는 원본 사진 dHash16 ≤30이면 하나의 그룹으로 합친다. 합친 그룹 역할 = 같은 seed 규칙으로 가장 작은 그룹 이름에서 계산. 합치지 않은 그룹은 역할 그대로.
- 결과 역할 변경 2건(모두 pet): ann 3464 holdout→train(000047+000019), ann 3275 dev→train(000085+000010, 같은 배경 같은 병 추정).
- TACO 최종: train can169/pet212/pack28/other97, dev 19/23/9/15, holdout 27/39/6/8.

## 통합
- `artifacts/external_waste_v3/index_v2/`: manifest(961) + train/dev/holdout/reference_val.jsonl + registry.json + taco_regroup.json + cross_dataset_visual_check.json. 원본 사진 해시 `artifacts/external_waste_v3/taco_source_dhash.json`.
- WaRP 309개는 index_v2 그대로(역할·training_candidate 258 유지, reference_val 33은 참고용).
- TACO 652개는 모두 `training_candidate=false`, `review_approval_pending=true`(육안 검토 전). 출처 표기 CC BY 4.0 Proença & Simões.
- 검사: 같은 SHA·같은 source_group 역할 교차 0, TACO 내부 근접 중복 역할 교차 0.
- 데이터셋 간 crop dHash ≤6 역할 교차 1쌍(warp_expand:x048 train / taco:a04087 holdout): 직접 보니 다른 물체(야외 빨간 라벨 병 vs 컨베이어 투명 병). 우연한 해시 충돌로 기록하고 역할은 그대로.
- 첫 시도 `index_v1`은 이 충돌로 실패해 failure.json만 남겼다(규칙을 "데이터셋 간은 목록+육안 확인"으로 바꿔 index_v2에 다시 만듦).

## 한계
- TACO는 야외 쓰레기 사진이라 우리 제품·손목 카메라 시점이 아니다. pack 일부는 포장 비닐 오표기, EXIF 회전 250장은 검토 필요.
- dHash 묶음은 휴리스틱이다(독립성 증명 아님). TACO를 학습에 쓰려면 육안 검토 승인이 따로 필요하다.

## L3-12 회신(조건부 승인)과 반영
- (a) dHash16≤30·병합 역할 규칙 승인. (b) 데이터셋 간 충돌 목록+육안기록 조건부 승인. (c) TACO 육안검토 전 metadata 색인 확정 승인.
- **C1 반영:** build가 `artifacts/external_waste_v3/cross_dataset_visual_check.json`을 입력으로 받는다. registry의 데이터셋 간 근접쌍 집합(a, b, 거리)과 기록 집합이 정확히 같고 decision이 `different_objects`여야만 폴더를 만든다. 기록 없음·남는 기록·거리 변경·중복 기록·`same_object`(역할 맞춤 경로 없음)는 실패하고 아무것도 쓰지 않는다. 기록 파일 SHA는 registry input_sha256에 들어간다. 시험 2개 추가(15개 통과).
- index_v3: manifest·역할 파일·taco_regroup은 index_v2와 byte 동일, registry만 다름(visual 기록 SHA·한계 문장·cross_dataset_visual_checked=1).
- **C2:** TACO가 training_candidate=false·review_approval_pending=true인 동안 학습·특징 추출·임계값/모델 선택에 쓰지 않는다. WaRP 258만 기존 승인 범위대로.
- **C3:** TACO holdout 결과 보고 때 아래 한계와 batch 보조 분석을 함께 적는다.
- 한계(추가): dHash는 거의 같은 구도의 재촬영만 잡는다. 같은 장소·같은 물체를 다른 각도/거리에서 찍은 사진(같은 batch 연속 촬영)은 못 잡는다. TACO holdout 독립성은 "사진 단위 + 근접 재촬영 병합"까지만이다.
- batch 보조 분석: TACO holdout 80개, dev 66개 **모두** 같은 batch가 train에도 있다(batch 단위 독립 표본 0). holdout은 batch 독립 평가가 아니다.

## 육안검토 때 확인할 항목
- 병합 추정 3275(batch_6/000085+000010, 같은 병인지), crop 병합 batch_11/000095 ↔ batch_13/000045(d=6, 다른 batch).
- 교차쌍 warp_expand:x048 ↔ taco:a04087(현재 different_objects).
- pack 43개 전부(비닐 오표기), EXIF 회전 250개(train 195 / dev 22 / holdout 33).

## index_v4 (2026-12-04, Lv3 L3-19 조건부 승인 C1~C4 반영) — 현재 사용본
- 빌더: `sim/recycle_synth/external_dataset_v4.py`, 시험: `test_external_dataset_v4.py`(7개).
- 실행 명령 두 가지:
  - `python3 sim/recycle_synth/external_dataset_v4.py regroup-list <index_v3/manifest.jsonl> <out.json>`
  - `python3 sim/recycle_synth/external_dataset_v4.py build <index_v3> <taco_review_v1> <regroup.json> <cross_dataset_visual_check.json> <out>`
- 입력 조건(C1): 하나라도 어긋나면 출력 폴더를 만들기 전에 멈춘다.
  - decisions.json의 SHA가 `8702e42a…`이어야 한다.
  - taco_review_sheets의 check를 통과해야 한다.
  - regroup 목록이 승인된 책상 사진 13장에서 다시 계산한 목록과 같아야 한다.
- TACO 판정 반영:
  - accept 551 → `accepted_visual`.
  - reject 101 → `excluded_visual`, `eval_included=false`, `usable_as_negative=false`. 재라벨은 하지 않는다(C2).
  - reject 사유 코드에 `pet_full_sleeve` 10건과 `pet_opaque_body` 4건을 따로 둔다(C3).
  - TACO의 training_candidate와 training_eligible은 모두 false로 둔다.
- batch_6 흰 책상 세트(사진 000010·015·017·021·022·039·056·058·059·060·076·085·104, 19행):
  - 한 그룹 `taco:batch_6/white_desk_set`으로 묶고 역할을 train으로 정했다(C4).
  - 역할이 바뀐 것은 6건이다: a3550 pack, a3552·a3553·a3420·a3421·a3557 pet. 모두 holdout에서 train으로 옮겼다.
- accept 기준 holdout 수: can 27, pet 28, pack 4, other 7.
- **holdout 독립성 한계(Q4):**
  - dHash로 사진 단위를 병합하는 방식은 같은 물체를 다른 구도로 찍은 경우를 잡지 못한다.
  - 물체 단위 누출은 batch_6 책상 세트만 육안으로 확인했다. 다른 batch는 확인하지 않았다.
  - TACO의 holdout과 dev는 모두 train과 같은 batch를 공유한다(C3).
  - 그래서 TACO 수치는 진행 여부를 정하는 단독 근거가 아니다.
- 원본 manifest 2개와 curated_v1, index_v3는 byte 단위로 바뀌지 않았다(sha256sum -c로 확인). 출력 파일 SHA는 `artifacts/external_waste_v3/index_v4.SHA256SUMS`에 있다.
