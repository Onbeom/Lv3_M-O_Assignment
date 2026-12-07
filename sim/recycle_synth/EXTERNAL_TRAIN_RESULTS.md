# WaRP 외부 실사 첫 고정 분류 파일럿 — 2026-12-03

**33장 중20장정답(60.6%),macroF1 .554. 특히other5장중4장오수락으로실물적용불가.**
기존VLA/분류기·정책은교체하지않았다. WaRP육안선별crop의작은외부평가이며사용자실제품/손목시점평가가아니다.
사진추가만으로성능이향상됐다는대조결론도낼수없다(sim-only/mixed비교미실시).

## 고정 학습·검증

- train60:can15/pet16/pack17/other12,external_val33:10/9/9/5. 역할·원본group·원본/파생SHA유지.
- geometry20은훈련제외. v1캐시는전처리동일성미입증으로재사용안함.
- 원본crop종횡비유지·25%검정squarepad·512BILINEAR/Pillow12.3.0.
- 캐시SmolVLMModel rev4cde9d208e19519c36917aa170fffc7e381aa0ad,
  FP16/이미지splitoff/longest_edge512/bs1/use_cacheFalse,고정질문·마지막hidden960,전체93특징유한.
- trainonlymean/std(0분산std1),균형가중w=n/(4*nclass),표적2onehot−1,
  가중중심화dual ridge alpha1/절편무규제,클래스순can/pet/pack/other·argmax최초동점.
- 프로토콜·scaler/coef저장후val33을1회평가. 결과를보고후보선택/튜닝/재평가하지않음.
  출력raw score는확률/보정신뢰도가아니다.

| 실제 클래스 | 평가 n | precision | recall | F1 |
|---|---:|---:|---:|---:|
| can | 10 | .714 | .500 | .588 |
| pet(병 외형) | 9 | .545 | .667 | .600 |
| pack | 9 | .571 | .889 | .696 |
| other | 5 | 1.000 | .200 | .333 |

accuracy20/33=.6061,Wilson95%구간.4368~.7532(독립IID를보장하는데이터구성이아니므로참고구간).
other→목표오수락4/5=.80,목표→other거절0/28. 넓은미지물체의거절성능을입증한것이아니다.

혼동행렬(행=정답,열=예측,can/pet/pack/other):

```text
can     5  3  2  0
pet     0  6  3  0
pack    1  0  8  0
other   1  2  1  1
```

오분류13개의원본crop·정답/예측contactsheet는ridge/errors.jpg.
찌그러진캔→병/팩,오염된납작한병→팩,세제/유리병→목표물품혼동을관측했다.
표본수·crop시야·특징/출력층문제가얼마씩원인인지이1회실험으로분리하지못한다.
평가결과를좋게만들기위해불리한샘플을삭제하거나정답을바꾸지않았다.

## 자원·실행/정리

첫시도 features/는모델적재전RustDesk가엄격GPU관문에걸려exit1,실패기록보존.
읽기조사로RustDesk PID187696/start3607978/실행파일SHA·UID를고정확인하고,
검토승인된예외관문으로features_retry1에서1회재시도했다. RustDesk는종료/서비스변경하지않았다.

- 추출 PID520661/exit0/statuscomplete/93×960float32/표본ID93유일/featureSHA일치.
  SHA02fd0b299072291de5bd4fb296608945c38ea2885456dc6c8ed75c6beea26e46.
- 추출wall6.615초(모델적재포함),첫3개이후90개시스템관측median26.43ms/p95 28.86ms/이미지.
  단일batch1의전처리+forward+CPU복사측정이며실시간로봇지연보장이아님.
- Torch GPU peak allocated933.54MiB/peak reserved962MiB.
- NVML1초간격4표본:장치전체관측최대사용2017MiB/8151MiB,
  추출프로세스관측1102MiB,RustDesk140MiB병행. GUI/다른장치사용도전체값에포함.
  표본은순간peak를놓칠수있으며Torch값을장치전체에다시더하지않음.
  **Gemma·STT·Isaac렌더·학습을함께돌린부하검증이아니다.**
- CPUridge학습+고정33평가 약.0022초(NumPy/BLAS스레드1),정규방정식gradientmax1.22e-13.
  단위시험17통과(consumer7/ridge4/experiment3/예외관문3),특징프로세스종료후CPU학습순차실행.
- 추출PID가/proc에서없음을확인하고학습명령도exit0완료. RustDesk외기존프로세스종료없음.
  SIGALRM600초는nativeGPU호출을즉시종료하는hardtimeout보장이아님.

## 라이브러리 경고/한계

로그를보존했다. pad_token_id128002가범위를벗어난다는설정경고,
base model을conditional checkpoint에서읽을때lm_head.weight가unexpected라는보고,
processor호출kwargs경고가있었다. 캐시원본config의상위pad128002와text_config.pad2가다른것을확인했다.
base hidden특징만사용하고batch1/문장생성을하지않았지만,경고가모든미래사용에무해하다고단정하지않는다.
이번feature는차원·유한값·표본간변화검사통과했고모델설정/정밀도를사후수정해재실행하지않았다.
추후실험/배포전에이경고의영향과processor규약을별도검토해야한다.

## 산출물/다음

artifacts/external_training_v1/:
- prepared/:93PNG·samples.jsonl·preprocessing.json/SHA.
- features/:처음관문실패기록/extraction.log.
- rustdesk_baseline.json,features_retry1/:93featuresNPZ·source/processorconfigSHA·extraction.json,
  extraction_retry1.log.
- ridge/:protocol.json·ridge.npz(평균/표준편차/계수/절편/목적함수)·predictions.jsonl·metrics.json·errors.jpg,
  training.log.

현재head는실험산출물이고운영모델이아니다. 다음후보는독립실제품holdout확보,
training-only개발분할을정한뒤캔/병/팩/거절물체의더다양한표본보강과sim/real/mixed대조다.
추가실험은별도계획/검토대상이며동일33장을튜닝후최종blindtest라하지않는다.

실행/설계승인:01a23775-ad15-7183-9e89-22616b5721a0,
RustDesk예외/한정재시도승인:01a23779-2cc3-7af0-a5c2-1e6bff56206b.

최종 결과 공개·고정 파일럿 범위 완료 승인: Lv3 검토 turn01a2377b-f7e8-73f1-8792-97accbc6cd39. 기존 정책 유지, 재튜닝/자료 확대/sim-real 비교/배포는 별도 계획 검토.
