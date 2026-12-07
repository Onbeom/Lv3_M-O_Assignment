# 특징 경고 진단·자료 확대 계획 (2026-12-03)

이번단계읽기/진단초안/비GPU시험/확대계획승인:Lv3검토01a23780-78d1-7f10-93c6-11fc2e2a4fce.
원본33평가결과/모델/자료는보존. 경고가원인이라는가설도,무해하다는가설도실험전확정하지않는다.

## 설치 코드 분석

확인대상은Isaacvenv Transformers5.10.4와캐시rev4cde9d208e19519c36917aa170fffc7e381aa0ad.
설치파일수정하지않았다.

| 관측 경고 | 실제 코드 경로 | 현재 증거/미확인 |
|---|---|---|
| root pad128002 범위 | configuration_smolvlm.py:96 root기본값128002;cached root128002/text.pad2/vocab49280. modeling_smolvlm.py:454는self.padding_idx=text_config.pad_token_id,455는실제text vocab | root/text값불일치확인. 실제입력token범위·attentionmask·padding_idx검사와root-only변경시동일특징인지는아직미실험. 생성/멀티배치패딩은별도 |
| lm_head.weight unexpected | modeling_smolvlm.py:446 baseModel엔lm_head없음.695/702/816 conditional wrapper에서linear lm_head를정의/hidden뒤에사용 | hidden특징용base선택과일관된추가키. 전체load_info를확인해lm_head외unexpected/누락/mismatch가없어야함 |
| processor_kwargs | processing_smolvlm.py:343~350은apply_chat_template에서num_frames/fps를processor_kwargs없으면kwargs에자동주입. processing_utils.py:2017~2024는template에없는kwargs를processor옵션으로이동하며경고 | 이미지전달proc(text,images,return_tensors)자체가아닌템플릿호출경로로추적. 명시processor_kwargs형식으로이동했을때prompt/실제resize·split/텐서동일성진단필요 |

경고를제거하는것과모델표현/분류성능향상은다르다. 지난60.6%를보고설정을바꿔같은33장을재평가하지않는다.

## 3표본 진단 프로토콜

코드 diagnose_external_features.py / test_feature_diagnostic.py.
- 선택:prepared93중role=train인can/pet/pack각각ID사전순첫1개. 예측/오류/val점수를선택에사용하지않음.
- A:기존rootpad/기존템플릿호출,같은입력을2회forward해반복오차확인.
- B1:processor_kwargs에기존과같은video.num_frames/fps만명시. prompt문자열/processor키·shape·dtype·
  input_ids/attention_mask/pixel_values/pixel_attention_mask가**정확히동일**해야함.
- B2:동일로드모델에서root pad만text pad로메모리내변경,동일A텐서forward. text설정/weight/runtimepadding_idx는유지.
  이것은실행시특징영향진단이며캐시config교정/경고숨기기패치가아님. 원래root값즉시복원.
- 실제embeddingvocab대비ID범위/64image-token·실제mask0위치/valid end-token과pad구별할기록을남김.
  singlebatch에서padID2가문장종료토큰으로attention1일수있으므로단순ID개수=실패라고하지않음.
- 반복/root-only/기존캐시의동일train특징비교:shape960/dtypefloat32/유한값,rtol0·maxabs≤1e-5.
  프로세서입력은허용오차0. 기준은실행전고정. 한건이라도초과하면실패기록/자동완화나재시도안함.
- load_info missing/mismatched/error없음·unexpected는lm_head.weight만허용(없어도허용).
- GPU예외관문은이전에검증한RustDesk PID/start/exe/SHA/UID/메모리조건그대로,오프라인캐시만.
  모델1개적재·3train×3forward=9forward,총600초softdeadline(네이티브강제중단보장아님),
  새 artifacts/external_training_v1/diagnostic 경로에JSON/로그,기존feature/모델/33결과불변.
- 비GPU3시험:결과와무관한train선택,입력순서불변·shape/dtype/NaN·허용오차·누락class실패.
  실제GPU진단은완성본재검토후실행.

검토 후 후보 명령:

```bash
HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 \
 ~/IsaacLab/.venv/bin/python -u sim/recycle_synth/diagnose_external_features.py \
 artifacts/external_training_v1/prepared artifacts/external_training_v1/features_retry1 \
 artifacts/external_training_v1/rustdesk_baseline.json artifacts/external_training_v1/diagnostic \
 > artifacts/external_training_v1/diagnostic.log 2>&1
```

## 다음 단계 자료 확대 계획 — 아직 추출/학습 금지

같은archive안의**공식train만**추가선별한다. 추가다운로드없음,기존val33은이미본참고평가로만보존한다.
다음범위는**최대240새후보(각can/pet/pack/other60)**·신규실추출10MiB목표/하드상한64MiB,
최대12Mpixel/변8192/단일25MiB·기존ZIP안전검사유지. 기존110후보원본/근접중복은제외해중복확대를막는다.
pack은명시milk/juice·other는명백한세제/비음료용포장·유리병외형중선별,재질/제품정체는추정안함.

선별/학습 전에 구체 실행 계획을 다시 검토한다:
1. 기존평가33원본scene/SHA/dHash근접후보와전체110후보를배제. 근접쌍은먼저감사목록으로격리.
2. 원본프레임ID뿐아니라파일명의camera/date/time을metadata로파싱해인접촬영그룹을만든다.
   파싱실패/모호한항목은격리,임의로독립프레임이라간주안함. camera·date·minute블록단위그룹
   후보를검토하고,서로다른물체crop과파생본도같은그룹유지. 이전val의촬영그룹도배제하는보수적안을우선평가.
3. 기존train60의그룹은train전용,새그룹은고정salt/hash로train/dev/holdout=60/20/20%배정.
   클래스별split이비면재시드로좋게고르지않고불가능사유보고. 실제장수는그룹/육안격리때문에목표와다를수있음.
4. 새holdout은모델선택후1회만. 육안정답품질검토는기록하되예측을먼저보지않음.
   이는여전히WaRP내평가이며실물제품holdout은촬영후별도필요.
5. 선택전고정할최대4후보:feature last960/mean-image-token960 ×ridge alpha1/10,
   같은freeze모델/전처리/원본/클래스가중/학습예산/seed. 추가feature선택은명시규약·실험승인후.
   train으로fit→dev macroF1선택(동률other오수락낮은쪽→alpha1→last)→새holdout1회.
   합격/배포기준이아니며새모델을실물에쓰지않음.
6. sim-only/real-only/mixed대조는같은encoder/전처리/4라벨/그룹규칙으로새sim특징을만든뒤
   동일holdout·head선택예산으로별도계획. v1cache/geometry20을무단재사용하지않음.

분석후다양성보강이필요하다고단정할수없다. 경고영향/표본량/feature/head/장면차이를구분해실험한다.
추가사진추출·GPU진단·새학습·튜닝·sim혼합·배포는이번읽기승인범위를넘으므로각각완성검토후만실행.
