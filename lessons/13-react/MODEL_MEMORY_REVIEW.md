# RTX 5060 8GB 경량화 검토 — 읽기/문서 단계

2026-12-02. Lv3 검토 turn01a23675-cf59-70b2-a9a0-7cc3ad841510의 읽기/문서 범위.
모델 실행·다운로드·학습·특징 추출·양자화·적재 코드 수정은 수행하지 않았다.

## 판단

8GB에서 동시 상주 여유가 적다는 사용자 판단을 따른다. 과거 STATUS의
“여유1.4GB, 더 확보할 필요 없음”은 오늘의 동시STT/장시간 부하 보장으로 사용하지 않는다.
우선 기존 FP16 VLA와 행동 출력층을 보존하고, LLM 상주 시간/문맥/음성 자원부터 조절안을 평가한다.
합성 인식용 작은 모델은 별도 경로다. 3종 분류기로 기존 VLA 행동 출력을 대체하지 않는다.

## 로컬 확인과 메모리 예산

| 구성 | 로컬 확인 | 가중치·런타임 예산의 구분 |
|---|---|---|
| gemma4:e4b | vla_agent LLM: num_ctx4096/keep_alive10m/thinkFalse. Ollama 로컬config는 GGUF Q4_K_M, model_type7.5B 표기 | **이미 4bit 계열 양자화**. 이름e4b만 보고 총4B dense/FP16으로 산출하지 않음. manifest layer 합6,583,658,286B는 디스크 용량이며 GPU 상주량 아님 |
| SmolVLM2-500M | learning/policy.py Encoder가 revision4cde… 고정, CUDA FP16, eval/frozen, frame1·512px·image splitting off, use_cache=False | full safetensors header507,482,304 저장요소/F32, 파일2,029,990,624B 확인. 전체 체크포인트 요소를 FP16으로만 환산하면 약968MiB이나 실제 SmolVLMModel 적재 요소/공유·제외 head는 다를 수 있음. 동작 중 activation/workspace·CUDA/context·예약 메모리 추가 |
| Δ 출력층 | vla_delta.DeltaPolicy는 Encoder 특징과 정규화 상태→학습 head | 가중치/활성값 실측 미실시. 원본 checkpoint 저장 크기만으로 GPU 점유를 단정하지 않음 |
| STT | PC 기본 small/CPU int8, 명시 cuda면 small/int8_float16 | 이전 단독 테스트 GPU 프로세스 최대530MiB. VLA/LLM 동시/실제 음성 peak는 미검증 |
| TTS/GUI/Nav2 | 현재 조합 동시 peak 신규 미측정 | TTS 선택/디스플레이·RViz GPU 사용·다른 앱을 전체 장치 peak에 포함 |

과거12/1 기록: gemma 약4.6GB, SmolVLM 빈 입력 약0.9GB, 장치 전체 약6.1/8.1GB,
영상 입력+gemma 영상질문 때 전체 최대6.7/8.1GB, torch 최대1.24GB.
이는 과거 표시 단위 그대로이며 GB/GiB/MiB 정의가 원기록에 통일되지 않아 정확한 합산표로 사용하지 않는다.
실제 남는 용량을 4.6+.9만 빼서 계산하지 않는다. STT530MiB를 단순 가산한 값도 동시 peak 증명이 아니다.

새 측정 시 모두 MiB로 기록한다:
`장치전체 peak = 모든 프로세스 상주 + KV/activation/workspace + allocator예약 + GUI/드라이버 등`.
이 식은 사용량의 구성 설명이며 측정값 합산식이 아니다. 장치 전체 NVML에는 이미 프로세스 가중치·KV·allocator reserved 등이 포함돼 있으므로 다시 더하지 않는다. 가중치 이론값, torch allocated/reserved, 프로세스 NVML, 장치 전체 NVML을 별도 열로 쓴다.
초기 운영 목표는 장치 총량의20% 정도 여유를 두는 **제안**이며 현재 달성했다고 주장하지 않는다.
OOM/CPU offload/정지응답 지연이 있으면 peak 숫자가 목표 안이어도 불합격이다.

IsaacLab venv의 설치 메타데이터만 확인(모델/GPU import 없음): torch2.11.0+cu130,
transformers5.10.4, safetensors0.8.0. **accelerate·bitsandbytes 미설치**.
따라서 현재 bitsandbytes 경로는 바로 실행할 수 없으며, 설치/다운로드는 사용자 승인과 호환성 검토가 필요하다.

## 대안 우선순위

| 순서/대안 | 기대 이득 | 비용·검증 |
|---|---|---|
| 1. 기존 규칙 분기/같은LLM 공유·문맥4096 통일 유지 | 불필요 LLM 실행과 재적재 줄임 | 현재 동작 보존. num_ctx를2048로 줄이는 실험은 긴JSON/대화/재계획 회귀 필요; KV 절감 폭은 실측 |
| 2. STT는 CPU 기본 보존, GPU 옵션은 선택 | 상주 GPU 추가량 방지 | 사용자 GPU선택권 유지. CPU↔GPU의 실제 말소리 p95/정지지연/전체 VRAM을 같은 조건 비교 |
| 3. 단계별 상주/선택적 VLM 호출 | 겹치는 대형 모델 줄일 가능성 | Ollama keep_alive0은 응답 뒤 unload 가능. 단순 “호출 안 함”은 상주 절감이 아니고, unload/reload가 지연을 더할 수 있음. VLA 실행 중 planner/chat 재호출과 정지 경로 경합 검증. 다른앱 공유Ollama 모델을 무단종료하지 않음 |
| 4. 작은 전용 인식기·student | 3제품 인식에 큰 VLM 의존 줄일 가능성 | 실물 ROI/검출/unknown 거절·찌그러짐/누움 자료가 먼저. 작은 분류기는 종류만, 위치는 depth/마스크와 별도. VLA가 계속 SmolVLM을 쓰면 인식기 추가만으로 그 상주량은 줄지 않음 |
| 5. 캐시된 qwen2.5:1.5b 후보LLM | 새로운 다운로드 없이 작은LLM 비교 가능 | 로컬manifest Q4_K_M, layer합986,062,262B(디스크). 한국어 지시/JSON·오분류·취소/확인/상태질문 품질 미검증. Gemma 기본 교체는 아직 권고하지 않음 |
| 6. SmolVLM int8 → 필요 시4bit | 일부 가중치 감소 가능 | linear layer 외 vision/embedding/activation/quant metadata 때문에 전체가 정확히1/2·1/4가 되지 않음. 8bit/4bit 커널·RTX5060·현재Torch/Transformers/Accelerate 호환 확인. 더 느려질 수도 있음 |
| 7. 증류/더 작은 VLA encoder | 구조적인 상주량 감소 가능 | 입력feature분포/차원 달라짐. 기존967차원 입력(상태7+hidden960) head 그대로 사용 불가 또는 성능 보장 불가. 시연 feature 재생성·행동head재학습/정량검증 필요 |

양자화로 hidden차원이 같아도 특징값은 변한다. 기존 Δ head를 그대로 연결하는 첫 오프라인 실험은 가능하나,
정확도가 유지된다고 가정하지 않는다. 영상크기/토큰수 축소도 같은 특징분포 변화로 취급한다.
VLA 요구조건: 기존 지시문/상태 정규화·단위·출력7개·Δ 해석·속도/관절 한계·취소/ACK/정지 경로 유지.
사용자가 원한 VLA를 단순 규칙 주행으로 몰래 바꾸지 않는다.

공식 문서: [Ollama FAQ의 context/keep_alive](https://docs.ollama.com/faq),
[Transformers bitsandbytes](https://huggingface.co/docs/transformers/main/quantization/bitsandbytes).
전자는 상주/해제 제어, 후자는 Linear8bitLt/Linear4bit 대체와 관련 지원 조건을 설명한다. 일반 지원 설명과 현재 설치된 transformers5.10.4/Torch2.11.0+cu130/SmolVLM/RTX5060 조합에서의 실제 커널·모델 호환성 검증은 다르다.
프로젝트에서 실제 절감/가속을 입증하는 자료는 아니다.

## 다음 승인받을 검증 계획

1. 로봇 없는 별도 프로세스·오프라인 캐시만 사용. 렌더/학습 동시 실행 금지.
   새 모델 다운로드·패키지 설치가 필요하면 먼저 사용자 승인. 기존 모델/특징/체크포인트 불변·새 폴더.
2. 현재 FP16 VLA+Gemma 기준부터 같은 이미지·명령·음성 회차로 기록.
   장치전체/프로세스 MiB, Torch allocated/reserved/peak, warm/cold 지연p50/p95/max,
   입력영상/토큰수·context·dtype·revision·동시프로세스·시작종료/회복 기록.
   실제GPU모델실행은 이번 읽기승인에 포함되지 않으며 별도 검토.
3. 같은 평가입력에서 한 요인씩: STT CPU/GPU, 문맥4096/2048, LLM 상주/단계별 unload,
   cached작은LLM, 그 후 int8. peak측정 polling주기와 관측오차 공개.4bit는int8 결과후 범위재검토.
4. 정확도: 인식은 실물 회차 분할 macroF1/각클래스 recall/unknown 오수락,
   VLA는 episode단위 holdout/Δ·바퀴 방향/정지·관절·그리퍼오차/기존연속모의,
   LLM은 JSON 유효·로봇/대화 분류·취소 대기 중 새지시·said완료전긍정·오인식 확인을 고정 목록으로 평가.
   이론상 head변화량만으로 실물집기 성공을 주장하지 않음.
5. 부하/OOM/서비스 timeout/자식실패에서 motion출력차단·명확한오류·자원정리·재시도 조건 확인.
   LLM/VLM을 내리는 동안에도 정지 처리가 독립 유지돼야 함.
6. 수용 기준은 실험 전에 확정: 메모리여유 증가 + 실제 지연·정확도 허용범위 충족 + 실패복구 유지.
   새 제품 실물holdout이 아직 없으므로 당장 배포 승인하지 않는다. 사후 좋은 지표만 골라 채택하지 않음.

읽기/문서 공개 승인: Lv3 검토 turn01a2367a-366c-7931-8c38-1fa3ff5989ed. NVML 중복합산/현재설치호환구분 보완완료. 실제모델/양자화/학습/설치실험은미승인.

## 2026-12-03 실제 진행 결과 (위의 초기 상태보다 우선)

사용자 승인 범위로 BNB0.50.2/accelerate1.16.0 공식 wheel을 프로젝트 별도 target에만
설치했고 기존 환경을 변경하지 않았다. 최소 커널 및 캐시 SmolVLM FP16/int8 train3 대조가
완료·검토 승인됐다. `sim/recycle_synth/QUANT_MODEL_RESULTS.md` 참조.
Torch peak allocated912→536MiB 절감, forward 중앙17.7→77.5ms 증가와 특징 차이가 있어
현재 운영 교체는 보류했다. 실제 LLM/STT/VLA 동시 peak를 측정한 결과는 아니다.
qwen2.5:1.5b의 기존 로컬 Q4_K_M manifest/config 존재를 다시 읽었으나 적재·호출하지 않았다.
후속 작은 LLM/문맥 비교는 새 고정 한국어 JSON 시험과 자원 계획의 검토 승인을 받아야 한다.
