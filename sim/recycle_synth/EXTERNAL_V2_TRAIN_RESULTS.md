# WaRP train258 고정 FP16 기준선 — holdout14 1회 결과 (2026-12-04, L3-20, Lv3 결과 승인)

**14장 중 9장 정답(.643, Wilson95 .388~.837), macroF1 .648.** 14장 WaRP 소표본이라 실제 제품 성능 근거가 아니다. 운영 모델로 복사하지 않는다. 기존 33 결과와 직접 비교하지 않는다(표본이 다름).

## 실행 (L3-20 조건부 승인, C1 반영 후)
- 도구 `external_baseline_v2.py` 수정본 SHA a8dd8ff5…(C1: 잠금 전 GPU 관문·모델 snapshot 확인), 시험 22 통과(시스템·IsaacLab venv). freeze.json 도구 SHA도 수정본 기준.
- 명령 4개 각 1회, 모두 exit 0, 출력 `artifacts/external_training_v2/`(32M)만.
- prepare-train: 258장(can68/pet63/pack71/other56), samples SHA 9d61414c…, holdout·dev·reference 사진 개봉 0.
- extract-train: 관문 idle(다른 compute 0), 258×960 유한, feature SHA 83b1d0e9…, wall 11.0초(모델 적재 포함), 이미지당 median 25.4 ms/max 32.1 ms, Torch peak allocated 933.5/reserved 962 MiB, NVML 장치 전체 최대 1931 MiB. 기존 60 특징 재사용 없음.
- fit: ridge SHA 8fb7b325…, objective 11.51, gradient max 1.5e-11. 학습셋 재대입 정확도 1.0(960차원·258표본이라 예상된 값, sanity일 뿐 검증 아님).
- holdout: preflight idle·snapshot 확인 → 잠금 `HOLDOUT14_ATTEMPT.json`(읽기전용, 유지) → 14장 준비·추출·예측 1회.

## 결과
| 실제 | n | precision | recall | F1 |
|---|---:|---:|---:|---:|
| can | 2 | .667 | 1.000 | .800 |
| pet | 5 | 1.000 | .200 | .333 |
| pack | 3 | .750 | 1.000 | .857 |
| other | 4 | .500 | .750 | .600 |

혼동(행=정답, 열=예측 can/pet/pack/other):
```
can    2 0 0 0
pet    1 1 0 3
pack   0 0 3 0
other  0 0 1 3
```
- other 오수락 1/4(x107 세제 상자→pack). 목표→other 거절 3/10(모두 pet).
- 오류 5개 `holdout14/errors.jpg`: x040 파란 라벨 PET→can, x059 흰 불투명 병→other, x078 라벨 PET 여러 개 겹침→other, x122 우유 라벨 병→other, x107 흰 상자→pack.
- **라벨 의심(정답 미변경):** x059·x122는 WaRP 라벨이 bottle-transp지만 사진상 불투명/우유병에 가깝다. TACO에서 pet_opaque_body를 제외한 기준과 겹치는 문제다. holdout은 소진됐고 사후 정정은 선택 편향이므로 이 두 장을 고친 정답으로 수치를 다시 계산하지 않는다. WaRP 학습셋 같은 종류 라벨 점검은 필요하면 L3-21 이후 별도 범위로 요청한다.

## 한계
- class당 2~5장이라 class별 수치는 1장 차이로 크게 움직인다. 첫 파일럿(.606)보다 높다고 결론 내지 않는다.
- WaRP 컨베이어 crop이며 우리 제품·손목 D435 시점·방해물 거절 시험이 아니다. 점수는 확률이 아니다.
- 라이브러리 경고(pad_token_id·lm_head unexpected)는 기존 파일럿과 같으며 별도 검토 대상으로 남는다.
- holdout14는 소진됐다. 같은 14장으로 다시 튜닝·평가하지 않는다.
