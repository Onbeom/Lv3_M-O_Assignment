# 외부 실사 인식 첫 학습 프로토콜 — 2026-12-03

범위: 선택한WaRP93crop용 로더/전처리와검증된특징/고정출력층의작은파일럿.
실제사진분류입력이며전체장면검출/깊이위치/우리제품실물성능시험이아니다.
자료선별과학습연결은다른단계이고,기존VLA/정책·실물실행모델을바꾸지않는다.

## 고정 데이터와 입력

- 승인된linked_v1/manifest.jsonl의외부93crop:train60/외부검증33 고정.
  train클래스순can/pet/pack/other =15/16/17/12,검증10/9/9/5.
- source/version/class매핑/official split/학습eligible/group/SHA/육안accept/licence를로더에서검사한다.
  geometry20scene는학습불허/별도형식인것을확인후제외,검증33의훈련선택을허용하지않는다.
- 종횡비보존:원본RGBcrop전체→최장변1.5배(최소32px)검정정사각캔버스에중앙배치→
  Pillow BILINEAR512×512 lossless PNG. 원본장면의바깥배경을복원한것이아니다.
  EXIF회전이있으면임의변환하지않고실패. SHA불일치/손상/경로외부/정답충돌도실패.
- 전처리spec에Pillow버전/원본manifestSHA/resize·pad·margin·RGB·모델revision/질문·feature를기록.
  소비단계자체는정규화안함,고정processor의rescale/normalize를사용하고processor설정파일SHA도추출시기록.

## v1 캐시 대조 / 이번 재사용하지 않음

| 항목 | 기존v1 cache | 새외부파일럿 |
|---|---|---|
| encoder | SmolVLMForConditionalGeneration,고정rev4cde… 소스기록 | SmolVLMModel,동일rev,FP16 |
| feature | 마지막hidden960·격자등 | 마지막hidden960만 |
| 입력 | 장면bbox주변25% square crop→processor리사이즈 | 이미잘린외부crop→25%검정여백→명시512 BILINEAR→processor |
| 질문 | What is this object? Answer with one word: can, bottle, carton, or other. | 동일 |
| provenance | NPZ에last/grid32/grid16/zs/y/frame,캐시별processor/라이브러리/입력SHA완전고정기록없음 | 새sample/전처리/모델·processor설정SHA를함께기록 |

차원/모델rev가같아도입력배경·리사이즈·모델wrapper/feature경로를동일하다고입증하지못하므로
v1약1.05GB캐시를이번추출결과에붙여학습하지않는다. 기존파일은그대로보존한다.
sim-only/mixed를하려면동일encoder와전처리로비교용sim표본을재추출하고원본scene/변형group별split을
먼저정해야한다. geometry20을몰래학습세트로바꾸지않는다. 이추가실험은이번파일럿밖이다.

## 특징 추출 계획 (아직 실행 승인 전)

- 기존캐시만/HF_HUB_OFFLINE=1/TRANSFORMERS_OFFLINE=1/local_files_only=True.
  model HuggingFaceTB/SmolVLM2-500M-Video-Instruct,
  rev4cde9d208e19519c36917aa170fffc7e381aa0ad.
- frozen eval/inference_mode,CUDAFP16,이미지splitoff/longest_edge512/use_cacheFalse,배치1.
  고정질문·마지막token의last_hidden_state960float32만저장. 텍스트생성/추가LLM호출안함.
- 입력93개이름/역할/라벨순서를고정하고featuresNPZ와sampleJSONL·전처리/processorconfigSHA·환경버전기록.
  모델실행전실제VRAM/다른계산프로세스확인. 자체렌더/학습/다른GPU작업이동시실행중이면시작안함.
  다른앱/사용자모델은무단unload/종료하지않음. 최소2GiBfree를관문으로하지만그자체가OOM방지보장은아님.
- 3표본추출건전성후나머지90으로한번만진행,모델프로세스내부시한10분.
  OOM/비유한/차원불일치/캐시미존재면실패로끝내고다른모델/precision로자동변경안함.
  torch allocated/reserved/peak와NVML전체/프로세스관측을별도로기록(중복가산안함).
  모델추출종료후에만CPUhead학습. 새폴더·자기PID/log관리,프로세스이름kill안함.

## 고정 head/평가 계획 (학습도 아직 승인 전)

외부only1개설정만시행한다. 평가결과로하이퍼파라미터/후보를고르지않는다.
- train60으로만feature별mean/std를구해표준화하고,NumPy로alpha=1.0·클래스균형가중선형ridge4class학습.
  가중치=n/(4×해당클래스n),표적은onehot×2−1,가중중심화한X/Y의dual ridge해를사용하고절편복원.
  이는고정선형ridge계획이며scikit-learn호출/설치없음(현재가상환경에미설치). 점수는확률이아님.
  CPU/BLAS스레드1. 데이터증강·SMOTE·PCA·임계값튜닝·교차검증탐색없음.
  고정후외부val33을한번에평가하고전체예측/혼동행렬/클래스별n·recall·precision/F1·macroF1·accuracy보고.
  other를3목표중하나로분류한비율(분모5개)과그역방향거절도같이기록.
- train·val의group/원본SHA/파생SHA검사를다시수행하고새스케일러·coef/intercept/클래스순서·설정·featuresSHA저장.
  기존VLAΔhead/정책/분류기파일/pc_all은교체하지않음. 검증은육안선별WaRP표본이고실제품blindtest아님.
- 표본이작고val을이미보았으므로95%신뢰구간을제공하더라도종류별실물보장을뜻하지않는다.
  오류분석은가능하지만보고후재튜닝하면동일33장을최종독립test라고하지않는다.
- 좋은결과라도감지bbox/물체위치/집기·운반성공을검증한것아님. 새제품/손목저시점의촬영회차holdout필요.

## 현재 단계의 결과물·실행 전 검토

external_consumer.py/test_external_consumer.py. 네트워크/ROS/Torch없이입력검사/변환가능.
비ROS7시험:비율/패딩·학습자격/라벨/공식split·geometry제외·누출·손상/SHA·외부경로/중복ID·overwrite거부.
처음PNG verify가EXIF읽기뒤여서4시험에러→verify전용open과메타데이터/디코딩open분리후7통과.
현재는로더/프로토콜구현승인범위이며원본93전처리/특징추출/CPUhead실행은완성본재검토후진행한다.

검토 승인 후 전처리 후보 명령:

```bash
python3 sim/recycle_synth/external_consumer.py \
  artifacts/external_waste_v1/linked_v1/manifest.jsonl \
  artifacts/external_waste_v1/curation/images \
  artifacts/external_training_v1/prepared
```

특징 추출/학습 스크립트는다음구현/완성검토대상. 다운로드/패키지설치/ROS/Pi는미포함.

환경metadata확인:IsaacLab venv torch2.11.0+cu130/Transformers5.10.4/NumPy2.3.1/Pillow12.3.0,scikit-learn미설치. CPU consumer검사는시스템Pillow이므로실제venv로원본93전처리를실행하고그버전을산출물에기록할것.


## 구현/CPU 전처리 완료·다음 실행 검토 (2026-12-03)

- 승인turn01a23771-1d90-7ff3-b261-6739617b5410:consumer/전처리93장·스크립트/대역시험.
- 변경승인turn01a23771-beed-7fa1-bb1c-2f23a19e9fbf:scikit-learn미설치→NumPy weighted ridge계획대체.
  최초sklearn계획은구현하지않았고alpha1/균형가중/선형head라는목표는유지. sklearn동일성주장없음.
- artifacts/external_training_v1/prepared:실제Isaacvenv/Pillow12.3에서93RGB변환완료,
  train60/val33·geometry20제외. preprocessing.json/samples.jsonl/출력SHA 보존.
- external_ridge.py:표준화trainonly/0분산std1·가중중심화·절편무규제·dual alpha1.
  primal대조/정규방정식잔차/목적함수·누락클래스/비유한·동점순서·other오수락시험포함.
- external_experiment.py:입력spec/샘플/이미지SHA·93개/960차원·고정role/class재검사,
  GPUbusy/free메모리사전관문·기존프로세스종료없음·내부600초시한/오프라인localcache고정,
  완료status/featureSHA없는중간출력학습차단. 고정protocol과trainfithead저장후에만val점수계산.
  torch메모리/1초간격NVML관측은별도,후자는정확한순간peak를놓칠수있음.
- 비ROS14시험 통과(consumer7/ridge4/experiment3),GPU/Torch모델실행없음.

아래는완성본검토승인후실행할후보명령이며아직실행전이다. 전처리는이미완료돼다시덮어쓰지않는다.

```bash
HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1   ~/IsaacLab/.venv/bin/python -u sim/recycle_synth/external_experiment.py extract   artifacts/external_training_v1/prepared artifacts/external_training_v1/features   > artifacts/external_training_v1/extraction.log 2>&1

OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 ~/IsaacLab/.venv/bin/python -u   sim/recycle_synth/external_experiment.py train artifacts/external_training_v1/features   artifacts/external_training_v1/ridge > artifacts/external_training_v1/training.log 2>&1
```

특징프로세스종료exit0/extraction.complete/count93/SHA/메모리표본을확인한뒤에만CPU학습명령.
실패시다른모델·장치·정밀도·파일경로로자동재시도하지않고증거를남겨재검토한다.

실행범위승인turn01a23775-ad15-7183-9e89-22616b5721a0. 첫시도는모델적재전RustDesk140MiB상주때문에GPU관문중단(exit1),feature/head/val미실행. 실패폴더보존. 600초SIGALRM은Python처리가능시예외를발생시키지만nativeGPU호출의즉시중단/강제wall-time상한을보장하지않는다.

RustDesk관측/예외관문보완(2026-12-03):읽기/설계승인turn01a23777-3fc3-7f30-8447-ea1b0bad8901.
baseline JSON에정확PID/start/exe/SHA/UID·5회관측을보존. 다른compute가없고RustDesk관측≤256MiB/여유≥2048MiB일때만예외검증.
시작시프로세스identity를다시조회,PID재사용/바이너리변경/권한부족/불완전숫자차단. 짧은관측은향후부하보장아님.
기존실패폴더는보존하며재시도는별도완성검토후아래새경로/로그만사용:

```bash
HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1   ~/IsaacLab/.venv/bin/python -u sim/recycle_synth/external_experiment.py extract   artifacts/external_training_v1/prepared artifacts/external_training_v1/features_retry1   --rustdesk-baseline artifacts/external_training_v1/rustdesk_baseline.json   > artifacts/external_training_v1/extraction_retry1.log 2>&1
```

성공이면학습input도features_retry1로하고out은기존미생성ridge폴더. RustDesk동시상주조건을자원/지연결과에표시한다.
