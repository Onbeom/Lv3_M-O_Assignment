# 외부 데이터 추가 검토·1차 반영 계획

2026-12-02. 사용자가 튜터 허용 목록의 검토·추가를 요청했다. Pi 연결/ROS/학습과 별개인 PC 작업이다.
외부 실사는 합성 사진이 아니다. Isaac 데이터와 **출처를 유지한 혼합 목록**으로 연결한다.
기존 v1/모델/데이터/난수는 보존하고 artifacts/external_waste_v1에만 추가한다.

## 판단

| 자료 | 적합성·라벨 | 이번 처리 |
|---|---|---|
| TACO | 실제 야외 쓰레기, COCO bbox/polygon. Drink can(id12), Clear plastic bottle(id5), Drink carton(id16), 주석각229/285/45개. 재질/제품종류 확인은 별개 | repo MIT는 확인했지만 공식annotations의 licenses=[]/image.license=null. 이미지 사용조건은 따로 확정되지 않아 **메타데이터 후보만**, 사진 학습반영 보류 |
| SortWaste | 선별장 top-down·찌그러짐/가림. PET/ECAL은 유망, Metal은 식품캔/금속포장도 포함하므로 선별 필요. Cardboard≠음료팩 | 공식 분할 ZIP HEAD 크기12,424,077,429B. 웹/README에 명시 데이터 사용조건 미확인. 큰 ZIP 다운로드/학습반영 보류 |
| WaRP | 선별장 실사. beverage cans/transparent bottle 후보로 변형·조명 보강. cardboard일괄매핑금지;확인된milk/juice하위만개별선별. 세제/캐니스터/유리병은거절 후보 | 공식 GitHub가 연결한 Kaggle 배포는 CC0/v3. **이번에 받아 선별 추가할 자료** |
| DROID | observation.cartesian_position과action_dict.cartesian_position/velocity,gripper,손목영상;상태와명령은다름 | TCP경로 분석 참고 후보만. Franka와우리4축팔·기준프레임/TCP/단위/시간/그리퍼규약 차이 해결 전 기존 행동학습에 혼합안함 |
| BridgeDataV2 | 공식 데이터CC BY4.0, 코드MIT와구분. WidowX의조작영상/자세·그리퍼 | 형상/좌표/시간/절대·차분명령을우리팔에그대로적용불가. 궤적분석자료 후보만,데이터본체미다운로드 |
| RT1/Fractal | TFDS기준111.38GiB. base_pose_tool_reached는base기준position+quaternion7값,world_vector/rotation_delta는관측자세와다른명령 | 프레임·quat순서·단위·주기·이동베이스와팔동작을검증전재표적화안함.이번인식자료추가에불필요 |
| OMX1114 | 정확한배포Hadolking/openmanipulator-pickplace-dataset-1114ep,rev f840ca6171f19987d6e4248ecbb1219231a4287a. meta:1114ep/290754frames/30Hz/state5/action5,robot_type=open_manipulator_x | 기존learning/hf_examples.py가0~3ep/stride6로사용한것확인. 영상이손목D435/R6와같다고가정안함. README없음/명시license미확인.이번확대다운로드/기존기록삭제안함 |

### 기대 효과와 한계

WaRP는 캔·병의찌그러짐/누움/조명다양성 보강용이다. 특정코카콜라250ml/몬스터볼220ml를
제품으로식별하는정답자료도,남양초코에몽음료팩자료도아니다. 실제손목의낮은시점/배경/투명PET깊이구멍은
선별장실사만으로해결안된다. 일반품목인식과세제품실물holdout성능을구분한다.
외부 실사의bbox는마스크/깊이/TCP/행동정답이아니다. composite는bbox잘라붙이면배경/가림/접지라벨이
틀릴수있어이번에는생성하지않는다. 인식분류용crop부터추가하고검출/분할은원장면주석이확인된후다음단계다.

## 1차 다운로드·선별 범위 (실행 전 검토)

- WaRP 공식연결Kaggle v3만. APIview totalBytes843,307,563B와list844,977,310B가다르게표시됨을보존.
  다운로드상한 **1GiB**, 압축해제총량상한 **2GiB**. 실제압축/전송크기는다운로드후SHA와함께기록.
  디스크현재여유48GB. 접근인증이필요하면중단하며새계정/업로드/인증우회안함.
- archive URL: https://www.kaggle.com/api/v1/datasets/download/parohod/warp-waste-recycling-plant-dataset?datasetVersionNumber=3
- 경로순회/절대경로/심볼릭링크/중복항목/ZIP폭탄을검사하고코드·실행파일을실행하지않음.
  필요사진·YOLO라벨·classes만추출. 그외파일은목록만읽음.
- 첫 선별 후보: `Warp-C/*_crops/cans`, `bottle-transp`/`bottle-transp-full` 중심, 유리병/세제/cardboard의거절후보.
  실제경로/라벨이예상과다르면 자동광범위매핑하지않고중단/재검토.
- 처음 **최대160장 후보**를contactsheet로직접검토:캔최대60·병최대60·거절후보최대40.
  뒤틀림/오염/가림으로종류불명확한것은quarantine. 캔은음료캔형태/상부확인, PET는음료용병외형만긍정매핑.
  세제/일반판지등이충분히보이면other로사용하되'모든미지물체거절'을입증하지않음.
- 각crop원본장면을WaRP-D basename/주석과대조. 정확한원본매칭이불가능하면학습목록에넣지않음.
  같은원본장면/crop/변형파생본은한split_group,train/test원본혼재시격리. 공식train/test를보존하고
  test는external_val로표시(튜닝하면최종test아님). SHA중복/지각해시근접후보검사도수행한다.
- provenance:원본archiveSHA/version/sourcepath/scene-id/originalsplit/라이선스근거/SHA/크기/선별판정/변환/seed기록.
  crop은물체별bbox샘플일뿐정확한mask나depth없는것을명시. 모델에넣는리사이즈본은별도파생파일로보존.
- 새manifest는 external_real/isaac_synthetic 종류를구분. 외부사진은depth/intrinsics/pose/action=null,
  기존Isaac샘플의원래group/라벨/경로보존. 이번에는학습/특징추출/모델실행하지않음.
- 추가완료검사: 실제선별수/클래스·split별수/중복충돌/누락·손상0/근거없는pack매핑0,
  혼합manifest통계·파일읽기·출처/동일원본split누출검사.20장제품geometry파일럿만연결(v1전체자동추가안함).

## 평가/그다음

선별형상·분할·라이선스·혼합manifest완성본재검토후추가범위종료.
후속학습은별도검토: Isaac만/외부만/혼합을같은holdout으로비교하고원래class비율/샘플링을고정한다.
실제품사진은학습과분리한촬영회차holdout,accuracy/macroF1/각종recall/other오수락/거리·누움·찌그러짐별평가.
외부데이터를추가했다는사실만으로성능향상이라고주장하지않고,특징/head재학습필요성을판단한다.

## 근거·보존 위치

메타데이터/받은시각·SHA: artifacts/external_waste_v1/metadata. 초기사용량약3.5MB,승인상한50MiB이내.
[TACO 공식](https://github.com/pedropro/TACO),
[SortWaste 공식](https://sortwaste.di.ubi.pt/),
[WaRP 공식](https://github.com/AIRI-Institute/WaRP),
[공식연결 Kaggle](https://www.kaggle.com/datasets/parohod/warp-waste-recycling-plant-dataset),
[DROID 공식 필드](https://github.com/droid-dataset/droid/blob/main/docs/the-droid-dataset.md),
[BridgeDataV2 공식](https://rail-berkeley.github.io/bridgedata/),
[Fractal TFDS](https://www.tensorflow.org/datasets/catalog/fractal20220817_data),
[OMX 정확한revision](https://huggingface.co/datasets/Hadolking/openmanipulator-pickplace-dataset-1114ep/tree/f840ca6171f19987d6e4248ecbb1219231a4287a).

범위 승인: Lv3검토 turn01a23685-a3d4-7b52-9f3e-c22e57270076(메타데이터50MiB·계획/초안만).
위초기계획은단계승인후실행완료. 최신수량·분할·완료승인은EXTERNAL_RESULTS.md/STATUS0-R참조.

추가조사: SortWaste ZIP을전체받지않고Range로중앙목록메타데이터1,653,056B만확인(11,326항목),README/라이선스/terms명칭항목없음. 사진내용미수신. 승인완성계획 turn01a236e8-9d87-7b90-821d-ecd8fc5b9b71:WaRP v3/전송1GiB/해제2GiB·최대160선별·새manifest,학습/모델실행/composite제외.

실제archive확인후보완승인 turn01a236f0-095e-7b90-a52d-f1dfc22e4faf:milk-cardboard/juice-cardboard만최대30후보추가육안확인. 최종결과 EXTERNAL_RESULTS.md,110후보→93추가/17격리,그중pack26. 이완성결과가앞의초기계획수량보다우선한다.

## 2026-12-03 추가 공식 확인 — 검토 전

TACO는작성자Zenodo의고정dataset record3587843에CC BY4.0 표기가있음을새로확인했다.
그아카이브한정후속후보이며현재Flickr주석사진전체를일괄허용한것은아니다.
latest링크가dataset이아닌Mask-RCNN weights로연결되는점도확인했다.
TACO_ARCHIVE_PLAN.md의고정version/주석일치·범위조회/수신상한검토전사진수신0이다.
SortWaste공식site/repository에는명시사진license를추가로찾지못해기존사진보류유지.
