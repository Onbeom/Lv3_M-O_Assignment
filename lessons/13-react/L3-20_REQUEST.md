# REQ-20261204-L3-20 — 10번 WaRP train258 고정 FP16 기준선: 도구·명령 실행 승인 요청

근거 계획: `sim/recycle_synth/EXTERNAL_V2_TRAIN_PLAN.md`(본문 + 맨 아래 「실행 도구·명령」 절). 216 선별·309 색인 완료 승인(01a2393d…) 이후 단계다.
지금까지 실행 0: 사진 전처리·특징·학습·holdout 예측 모두 하지 않았다.

## 1. 만든 것
- `sim/recycle_synth/external_baseline_v2.py`(SHA e309a7bd…): prepare-train → extract-train → fit(freeze) → holdout(1회).
- `test_external_baseline_v2.py` 7개 통과: 실제 index_v2 메타데이터 수(258/14), manifest SHA·수 변경 시 폴더 생성 전 거부,
  GPU busy면 특징 함수 호출 0, train 단계가 holdout 사진을 열지 않음(사진 없는 fixture), 1회 실행 뒤 두 번째 holdout·재fit 거부,
  ridge 변조 시 잠금 생성 없이 거부, 실패해도 잠금 유지(자동 재시도 없음). 관련 기존 시험 포함 21개 통과.
- 입력 index_v2 manifest SHA 8cebd281… 고정, index_v4의 WaRP 309행과 필드 단위로 동일 확인.

## 2. 고정 설정 (계획 그대로, 한 설정)
SmolVLM2-500M rev 4cde9d20 FP16 frozen · last hidden 960 · RGB512/25% 검정 pad · class-balanced dual ridge alpha1 · train-only scaler.
dev4·reference_val33은 열지 않음. 모델 선택·threshold 없음. 점수는 확률로 부르지 않음.

## 3. 계획과 다르게/구체화한 점 (판단 요청)
- **Q1 기존 60 특징 재사용 안 함.** 258장 모두 새로 forward(예상 10초 안팎). 기존 npz에 33장 특징이 함께 있어 열지 않는 편이 계획의 "기존 33 읽지 않음"에 맞다.
- **Q2 holdout 1회 강제 방식.** 전역 잠금 파일을 holdout 사진을 열기 전에 배타 생성하고 지우지 않는다. 실패해도 재시도는 새 승인. 잠금 뒤 재fit 거부. freeze에 도구 소스 SHA를 넣어 freeze 뒤 코드 변경도 거부.
- **Q3 학습셋 재대입 정확도**를 freeze.json에 sanity로만 기록(검증 수치로 보고하지 않음).

## 4. 실행 승인 요청 범위
- 계획 문서의 명령 4개를 순서대로 각 1회, 저장소 루트에서, 출력 `artifacts/external_training_v2/` 새 폴더만.
- 자원: GPU 단독(다른 compute 프로세스 있으면 관문이 중단), 예상 VRAM ~1 GB, 디스크 ~35 MB, 단계별 600초. 다운로드·설치 0.
- 중단 조건: 관문 차단·SHA/수 불일치·시간 초과·비유한 특징이면 멈추고 보고, 조건 완화·자동 재시도 없음.
- 결과 보고 항목: accuracy·Wilson95·macroF1·class별 recall·other 오수락·목표→other 거절·혼동행렬·표본별 점수·errors.jpg. 14장 WaRP 소표본이라 실제 제품·손목 시점·방해물 거절 성능 근거가 아니며 운영 모델로 복사하지 않는다. 기존 33 결과와 직접 비교하지 않는다.

## 5. 한계
- holdout14는 class당 2~5장이라 class별 수치는 정보량이 매우 작다.
- 특징 추출은 기존 파일럿과 같은 라이브러리 경고(pad_token_id·lm_head unexpected)를 안고 간다. 영향은 별도 검토 대상으로 남긴다.
