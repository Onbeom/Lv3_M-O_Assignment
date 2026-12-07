# 확대 실사 고정 기준선 계획 — 실행 전 검토 필요

선별216 및 통합309색인의 완료 검토가 선행돼야 한다. 현재 새 GPU/훈련 실행 승인은 없다.
실물 제품의 검증 완료를 목표로 한 최종 학습이 아니라, 추가 실사가 기존 소량 기준선을
보완하는지 확인하는 한정 실험이다. 이미 본 33장은 다시 평가하지 않는다.

## 고정 데이터와 예산

- 외부 crop index_v2의 train258만 학습한다(can68/pet63/pack71/other56).
- dev4는 can/pack이 없으므로 모델 선택/threshold 보정에 쓰지 않는다.
- 새 holdout14(can2/pet5/pack3/other4)는 모델·전처리·설정 동결 후 한 번만 예측한다.
  WaRP 내부 소량 시험이며 실제 제품·방해물 거절 성능 입증으로 쓰지 않는다.
- 기존33은 reference only, 특징·사진·예측을 새 실행에서 읽지 않는다.
- 초기계획의 4후보 탐색 대신 **한 설정**으로 고정한다: 기존 FP16 frozen encoder/revision,
  last960, 동일 RGB512/25%검정padding, NumPy class-balanced ridge alpha1.
  새 holdout을 본 뒤 alpha/feature/정답을 바꿔 같은 시험을 반복하지 않는다.
- 원래60과 이번198이 합쳐지므로, 기존60 특징은 새 PNG·원본SHA·전처리·processor/revision이
  전부 같은 경우에만 재사용 후보가 된다. 동일성 입증이 없으면 재사용하지 않는다.
  GPU 예산을 줄이는 편의를 위해 누락된 provenance를 추정하지 않는다.

## 실행 경로 제안

1. `external_consumer_v2.py`는 선택 role의 사진만 검증·전처리한다. train 준비에서
   holdout/reference 이미지 open0임을 없는 holdout 파일 fixture로 시험했다.
   새 자료의 실제 CPU 전처리도 계획 완성 검토 뒤 수행한다. 순수3시험 통과.
2. train258의 변환/manifest SHA를 먼저 고정한다. 이미지 외 depth/K/action은 만들지 않는다.
3. GPU 관문/검증된 RustDesk 예외/모델1개/기존환경불변/오프라인 캐시/별도 bounded child로
   train 특징만 저장한다. 실제 동일성 검증된 기존60만 재사용하면 새198 forward다.
   cache 재사용 규칙과 loader를 완성·검토한 뒤 정확 수량을 확정한다.
4. CPU fit은 기존 고정 ridge 구현으로 한 번만. train-only scaler·class weight·계수·protocol을
   저장하고 SHA를 동결한다. 출력 점수는 확률로 이름 붙이지 않는다.
5. holdout14를 별도 role로 준비해 한 번 특징/예측한다. accuracy/macroF1/각 recall/
   other 오수락/혼동/표본별 결과를 모두 기록한다. 이미지 선별 때 예측을 보지 않았다.
6. 작은 표본의 불확실성을 함께 보고하고 결과를 운영 모델로 복사하지 않는다.
   현재 uncertainty gate는 미승인 모델을 계속 hold한다. 실제 R6 제품/방해물 보정과
   별도 실물 episode/촬영 run 분할 검증이 선행돼야 채택 여부를 검토할 수 있다.

## 합성 데이터와의 관계

현재 v3 pilot12는 형상/렌더 검사 용도이며 training_eligible=false다.
전체180 보조 corpus도 아직 생성 승인을 받지 않았다. 외부 crop258과 scene180을 같은 단위로
붙이지 않는다. 후속 합성 consumer는 실제 마스크 bbox crop·가시픽셀·잘림 조건,
source/variant split을 보존해야 하며, sim-only/real-only/mixed는 따로 사전 고정할 실험이다.
이번 fixed external-only 결과를 보고 같은 holdout14에 반복 튜닝하지 않는다.

## 중단·정리

실제 추가 다운로드·설치 없음. 새 출력 폴더에만 저장하고 기존93/평가/체크포인트는 보존한다.
실패·GPU busy·입력 불일치·시간 초과면 중단하고 자동 재시도/조건 완화하지 않는다.
모든 실제 실행은 완성 도구와 정확 명령·시간/자원 상한을 Lv3에서 승인받은 뒤 진행한다.

## 실행 도구·명령 (2026-12-04, L3-20 요청 — 승인 전 실행 0)

도구 `sim/recycle_synth/external_baseline_v2.py`(SHA e309a7bd…), 시험 `test_external_baseline_v2.py` 7개 통과
(관련 consumer_v2·experiment·ridge·dataset_v2 포함 21개 통과, 시스템 python·IsaacLab venv 둘 다).

- 입력: `artifacts/external_waste_v2/index_v2/manifest.jsonl`(SHA 8cebd281… 고정). index_v4의 WaRP 309행과 필드까지 같음을 확인.
  train 258 = can68/pet63/pack71/other56, holdout 14 = can2/pet5/pack3/other4. 수가 다르면 출력 폴더 생성 전 중단.
- 기존 60 특징은 **재사용하지 않는다**(258장 전부 새로 forward, 예상 10초 안팎). 동일성 입증 논쟁을 없애는 쪽이 단순하다.
  기존 features npz는 33장 특징을 함께 담고 있어 열지 않는다.
- dev4·reference_val33은 어떤 단계에서도 열지 않는다. 모델 선택·threshold 없음.
- `fit`은 ridge·protocol과 `freeze.json`(ridge/protocol/특징/전처리/manifest SHA + 도구 7개 소스 SHA)을 남긴다.
  학습셋 재대입 정확도는 적합 sanity로만 기록하고 검증 결과로 쓰지 않는다.
- `holdout`은 freeze 재검증(도구 소스가 바뀌어도 거부) → 메타데이터 수 확인 → 전역 잠금
  `artifacts/external_training_v2/HOLDOUT14_ATTEMPT.json` 배타 생성 → 그 뒤에야 holdout 사진을 연다.
  잠금은 지우지 않는다: 두 번째 시도·실패 후 재시도·잠금 뒤 재학습(`fit`)은 거부되며 새 검토가 필요하다.
- GPU 관문은 기존 `external_gpu_guard`(다른 compute 프로세스가 있으면 모델 적재 전 중단, RustDesk 예외는 baseline 파일이 있을 때만).
  추출 SIGALRM 600초. 실패·관문 차단·불일치면 중단하고 자동 재시도하지 않는다.

명령(저장소 루트, 순서대로 한 번씩):
```
mkdir -p artifacts/external_training_v2
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 ~/IsaacLab/.venv/bin/python -u sim/recycle_synth/external_baseline_v2.py prepare-train artifacts/external_waste_v2/index_v2/manifest.jsonl artifacts/external_training_v2/prepared_train > artifacts/external_training_v2/prepare_train.log 2>&1
HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 ~/IsaacLab/.venv/bin/python -u sim/recycle_synth/external_baseline_v2.py extract-train artifacts/external_training_v2/prepared_train artifacts/external_training_v2/features_train > artifacts/external_training_v2/extract_train.log 2>&1
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 ~/IsaacLab/.venv/bin/python -u sim/recycle_synth/external_baseline_v2.py fit artifacts/external_training_v2/features_train artifacts/external_training_v2/fit > artifacts/external_training_v2/fit.log 2>&1
HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 ~/IsaacLab/.venv/bin/python -u sim/recycle_synth/external_baseline_v2.py holdout artifacts/external_training_v2/fit artifacts/external_waste_v2/index_v2/manifest.jsonl artifacts/external_training_v2/holdout14 > artifacts/external_training_v2/holdout14.log 2>&1
```
자원 상한(예상): GPU 단독(Isaac·다른 학습·Gemma 없음), VRAM 기존 측정 peak reserved 962 MiB, 디스크 ~35 MB(기존 93장 11 MB 기준), 단계별 600초.
보고: accuracy·Wilson95·macroF1·각 recall·other 오수락·목표→other 거절·혼동·표본별 점수·errors.jpg, 그리고 기존 33 결과와 **직접 비교하지 않는다**(표본이 다름).
