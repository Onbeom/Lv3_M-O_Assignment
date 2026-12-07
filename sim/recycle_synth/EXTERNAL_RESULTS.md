# 외부 자료 검토·WaRP 1차 추가 결과

2026-12-02. 사진 선별/연결 단계이며 모델 학습·정확도 향상 측정은 수행하지 않았다.
사진 추가 후보 중 현재 사용조건이 확인된 WaRP만 반영했다. 여러 자료를 선별해 함께 쓰는 계획은 유지한다.

## 추가 결과

| 품목 | 학습 후보 | 외부 검증 | 합계 |
|---|---:|---:|---:|
| 음료캔 외형 | 15 | 10 | 25 |
| 투명 음료병 외형 | 16 | 9 | 25 |
| 음료팩 | 17 | 9 | 26 |
| 방해물 포장·병 | 12 | 5 | 17 |
| 전체 | 60 | 33 | 93 |

- 최초80후보+검토승인pack30후보=110장,눈으로불명확한17장격리. 각판정/이유는curation/decisions.json.
- 음료팩은 **milk-cardboard/juice-cardboard** 두명시하위에서팩구조를확인한것만추가.
  cardboard전체자동매핑아님. other에이두음료팩하위가남은항목0.
- 병은출처의투명음료병외형라벨과일치하는표본. 이미지로PET재질을검사한결과아님.
- 특정코카콜라/몬스터볼/초코에몽제품동일성은검증하지않았다. 일반품목·변형/조명보강이다.
- 공식test33장은external_val로고정해train_candidates에넣지않았다. 이미육안선별한평가자료이므로
  실제제품의블라인드성능시험으로사용하지않는다. 학습후튜닝하면추가독립평가필요.

## 다운로드·추출·검사

- 공식repo연결Kaggle WaRP v3/CC0. 전송844,977,310B(약805.83MiB),상한1GiB이내.
- ZIP SHA256: e06cf314e592334afb3478f61cace5f1a4cae7711f32048244ff3a9f52815682.
- ZIP목록16,898항목/선언해제843,307,563B. 실제선택crop추출누적 **1,987,118B**(110장),2GiB이내.
  나머지압축사진/코드는추출·실행하지않았다. 선택파일은ZIP CRC검사·Pillow디코딩통과.
- 절대경로/상위이동/링크/중복항목/총파일수·byte상한/디코딩12Mpixel·8192변상한검사.
- 원본D장면stem매칭:2,965개원본장면색인. 기존후보군에서원본미매칭/모호/공식split충돌38항목은
  선별전에제외(그목록audit.json). pack후보도같은매칭규칙사용. 선택후보110장SHA중복·dHash거리≤4쌍0.
- source_group/동일SHA가train과external_val에갈라진항목0. 근접해시검사는모든유사사진/시퀀스중복을
  찾아낸다는보장아님. 외부장면과실물촬영회차의유출평가는추가자료확보후확인한다.
- 모든외부샘플의depth/intrinsics/camera_pose/action=null. 원본장면bbox·정밀mask를추측해붙이지않음.
- 비ROS/네트워크없는단위시험8개통과(상한·경로/링크·실제추출budget·디코딩·원본장면·분할·3D정답누락검사).

## 데이터 위치와 의미

`artifacts/external_waste_v1/`:

- metadata/: 공식출처·라이선스/필드·수신기록,외부다른자료보류근거.
- warp_v3.zip, archive_manifest.json, warp_inventory.json, acquisition.log: 원본/해시/목록.
- curation/:110candidate원본crop·4종contactsheet·상세검토그림·audit·decisions.
- linked_v1/manifest.jsonl: **외부93개crop+기존Isaac20개scene=113항목**,출처/샘플종류/역할구분.
- linked_v1/train_candidates.jsonl: 외부60개학습후보만.
- linked_v1/external_val.jsonl: 외부33개검증용만.
- linked_v1/validation.json: 수량·격리·split검사·학습미실행표시.

기존제품geometry파일럿20개는geometry_check_only/training_candidate=false로참조만한다.
낮은시점·실물외관이완성되지않은파일럿을정식학습자료라고재분류하지않았다. 외부crop과다물체합성scene는
샘플단위가다르므로,목록전체를기존baseline.py에무조건넣지않는다. 다음학습단계에서목적별로더명확히선택하는
consumer/공통crop스키마를검토해야한다. 이번성과는**출처를구분한자료추가와연결검증**이다.
기존v1/mesh/gen.py RNG·기존특징/모델파일은변경하지않았다.

## 나머지 자료의 판단

- TACO: 야외배경·세종라벨과polygon은유용. 공식주석에서캔229/투명병285/음료팩45개확인.
  현재공식COCO의licenses비어있고image.license=null; repoMIT를사진전체권한으로추정하지않고추가확인중.
- SortWaste: ECAL/PET와복잡한가림검증에유용. Metal의음료캔선별필요.
  공식ZIP12.424GB를받지않고중앙목록메타데이터1.653MB만조회,11,326항목중README/license/terms이름없음.
  현재명시데이터사용조건미확인으로사진반영보류.
- DROID/Bridge/RT1: TCP접근궤적분석용이며우리팔의행동정답에바로추가하지않음.
  기구·프레임·단위·TCP/그리퍼·시간·absolute/차분규약검토가먼저다. Bridge의공식데이터CC BY4.0은
  확인했지만실습용인식보강과목적이다르므로데이터본체이번미수신.
- OMX1114: 기존교안사용정확한revision/5상태/5명령/30Hz를확인.이미사용한0~3episode는기존기록그대로.
  명시license/현재R6카메라·offset일치미확인이라이번확대다운로드/학습없음.

공식출처·상세계획은[EXTERNAL_DATA.md](EXTERNAL_DATA.md).
다음은완성본검토후이추가범위종료. 별도학습실험은sim-only/real-only/mixed와실제품회차holdout을나누어
성능·other오수락/유형별recall을확인해야하며,이번추가로성능이향상됐다고주장하지않는다.

Lv3 검토 최종 공개·이번 자료 추가 범위 완료 승인: turn01a236f3-647d-7b53-afe5-150d9ed342e6. 후속 consumer/학습·다른 자료 반영은 별도 검토.
