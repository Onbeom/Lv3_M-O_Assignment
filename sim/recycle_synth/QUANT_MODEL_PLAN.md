# 캐시 SmolVLM FP16/int8 최소 대조 — 실행 승인 전

공식 Transformers [BNB 가이드](https://huggingface.co/docs/transformers/main/en/quantization/bitsandbytes)
및 설치된5.10.4 quantizer_bnb_8bit.py를 확인했다. 일반 사용법은 개별 모델 호환 보장이 아니다.
커널 완료: kernel_probe2 / supervisor2 exit0, child570714 종료. tiny8×128→64 int8 weight,
relativeL2 .0087192, maxabs .0036621, warm .2575ms; 모델은 적재하지 않았다.

실행 후보 명령(검토 뒤 host require_escalated):
`/home/pa4/IsaacLab/.venv/bin/python tools/project3/run_quant_models.py`

- 새 model_probe1 폴더만, 기존 결과/캐시/모델 불변. 다운로드/새 설치/학습/ROS/Pi 없음.
- 같은 검증 RustDesk 신원 예외·free>=2048MiB, 다른 GPU compute가 있으면 import 전 중단.
- 각 자식120초 supervisor, timeout→그 자식만terminate/5초kill, 결과/로그/PID/exit/정리 저장.
  FP16 실패/캐시특징 maxabs>1e-5면 int8 적재하지 않는다. 실패 후 자동재시도/조건완화 없음.
- FP16과int8은 별도 자식에서 순차 실행해 동시 모델1개 이하. target PYTHONPATH는 자식만.
- 캐시 동일 revision 4cde9d208e19519c36917aa170fffc7e381aa0ad, seed20261203,
  fixed train w000/w030/w080, 검증 prepared RGB512·splittingfalse, 같은 prompt/processor/noKV/bs1.
  dtypefp16/device_map{'':0}; int8만 BitsAndBytesConfig load8bit/threshold6/has_fp16weightfalse,
  offloadfalse. 실제parameter 전부CUDA, Linear8bitLt 이름·실제weight dtype 기록, missing/mismatch/error는실패.
- 각모드 warmup1+3forward(총4), last hidden960. inputtensor hash·prompt·선택ID 일치 검사.
  featurefinite/shape/캐시SHA/입력SHA/processorconfig 저장. 비교는cosine/L2/maxabs,
  고정 기존ridge train3점수/argmax 일관성만. val33읽기·예측·튜닝 안함.
- 측정: parameter bytes(부가양자화버퍼 미포함 한계), torch allocated/reserved peak,
  적재후+각forward뒤 GPU메모리 표본, sync한warm forward+특징CPU복사ms(전처리제외), wall.
  같은3개라지연분포/품질 일반화하지 않는다. 버퍼/activation/context 때문에전체절감률과다를수있음.
- 결과로 운영교체하지 않는다. VLA delta head에는 양자화특징호환을 검증한 적 없음.
  LLM/STT 동시부하 및 한국어음성/명령정확도는 별도 고정 평가 계획이 필요하다.

순수 비교함수2시험, 감독기존4시험. 실제 GPU실행은 완성재검토후만.

## 재검토 보완

`prepare_quant_train3.py`로 메타데이터에서 train3을 먼저 선택하고 그 이미지3개만
SHA/open 확인한 `artifacts/quantization_v1/train3_input`을 만들었다.
기존 NPZ는 whole-file SHA를 스트리밍 검사하고 x.npy에서 선택된3행(0,25,67)만 해석해
reference.npz로 분리했다. 압축 ZIP seek는 앞선 bytes를 내부 해제할 수 있으나
나머지 feature행을 배열로 해석·사용하지 않는다. val이미지 open0.
실제 모델 프로세스·감독기는 이3입력만 사용한다. 고정선택/배열/샘플SHA 기록.
대역4시험: FP16실패/캐시오차 초과 시int8생성0, 정상시FP16종료후int8시작,
입력hash불일치시비교실패. 기존감독4와합계8통과.
