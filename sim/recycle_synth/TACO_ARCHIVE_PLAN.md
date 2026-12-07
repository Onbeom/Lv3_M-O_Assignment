# TACO 고정 아카이브 추가 조사 — 검토 전, 사진 수신0

기존에는 Flickr 기반 현재 annotations의license배열/사진별license가비어있어사진추가를보류했다.
추가 공식조사에서 작성자 이름의 [Zenodo dataset record3587843](https://zenodo.org/records/3587843)가
Rights에CC BY4.0을명시하고TACO.zip(약2.7GB, MD5 e9149407d883e21a8d224feef8210920)을
제공함을확인했다. 따라서 **이 고정 아카이브**는후속추가후보로검토할근거가생겼다.
이는모든Flickr URL이나현재1500장annotations의사진권한을일괄확정한것은아니다.

주의: 해당record의"newer version" 링크는
[3698158 Mask-RCNN weights](https://zenodo.org/records/3698158)로연결됐다.
데이터셋이아닌24.4MB software/weights이므로자동latest선택/수신하지않는다.
기존현재주석과2019고정archive의파일/카테고리/주석이동일한지는아직확인하지않았다.
후속매칭전기존1500장의can229/bottle285/carton45수치를해당archive수치로옮겨적지않는다.

## 제안하는 다음 승인 범위

1. 명시record/file URL·license·작성자·DOI·크기/checksum/redirect를metadata로고정한다.
2. 서버HTTPRange가206/올바른Content-Range를주면ZIPcentraldirectory와archive내주석만
   한정조회한다. 200으로전체파일을보내거나범위/총량이불일치하면본문을읽지않고중단한다.
   전체2.7GB를묵시적으로내려받지않는다. metadata/central조회는최대16MiB를제안한다.
3. 같은archive안주석과실제member를대조해Drink can/Clear plastic bottle/Drink carton을
   찾는다. candidate최대60image/각class최대20object,background/other는보이는주석에따라
   별도확인한다. 원본한scene의여러crop과파생본은같은group유지.
4. 사진읽기는최대128MiB actual bytes,개별25MiB/12Mpixel/변8192상한,
   원본decode/박스범위/segmentation질검사·사람선별·SHA·원본출처/표시의무기록.
   범위초과/멤버불일치/권한의문이생기면그분기만보류한다.
5. WaRP와새source cohort로분리하고,배경이넓은contextscene/마스크와classification crop을
   혼동하지않는다. 그림자·depth·3D/action은추정해서붙이지않는다.
6. 사진추가완성재검토전학습/feature/기존holdout예측없음. 실제촬영제품·R6시점검증은별도다.

아직범위조회·추가사진수신·추출·새훈련을실행하지않았다.
후속도구/정확송수신예산/고정record provenance를완성한뒤Lv3검토를받는다.
추가다운로드가사용자기존외부자료추가승인범위를넘는지불명확하면실행전일괄승인목록에넣는다.

## SortWaste 현황

[공식repository](https://github.com/sarainacio/SortWaste)와
[공식site](https://sortwaste.di.ubi.pt/)를다시확인했다.
ECAL/PET/Metal의서로다른범위와연구목적은명시돼있지만별도datasetlicense는찾지못했다.
논문자체의출판license를사진데이터license로전용하지않는다.
기존중앙목록metadata만보존하고사진추가보류상태를유지한다.
