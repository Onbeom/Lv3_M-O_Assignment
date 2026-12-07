# 실제 p3 지도 준비 — 순수 오프라인 단계

원본 `~/p3_A/B/C`는 수정하지 않는다. `prepare.py`는 검토 승인된 별도 파생본만 만든다.
PGM205는 현재원본free_thresh .25에서free로분류돼서, 새YAML은 .19로unknown을보존한다.
이미지/해상도/origin/원본SHA는 그대로다. artifacts/p3_maps_v1 결과완료승인.

## 주행 후보 검토(아직 완료 재검토 전)

- `planning.py`: 원형 fixture의 grid A*. 처음0.20m 반경은 현 Nav2의 비대칭차체
  뒤모서리 반경 약0.260m를 감싸지 못했다. 첫결과는사용하지않고
  artifacts/p3_planning_v1/assumption_correction.json에 오류를 기록했다.
  후속 p3_planning_v2는0.265m 차체원형으로 계산한다. 팔/적재물은 아직 미포함이다.
- `footprint_planning.py`: 현재 Nav2 footprint
  `[[-.205,-.16],[.125,-.16],[.125,.16],[-.205,.16]]`를 기준으로8방향SE2·전후진/제자리회전,
  raster obstacle/unknown·명목tape·제안bin을 검사한다. 중간변위/회전 표본 사이의
  최대 모서리 이동량을 추가 여유로 넣는다. 물리 차체·팔/물건을 실측한 안전 인증이 아니다.
- fixture start는명목layout(.55,.55), map-layout fit은STATUS0-C의근사값이다.
  이것을현재로봇의AMCL위치나최종목적지로채택하지않는다.
- A/B/C 모두수거1/3후보는이기본fixture에서경로가있고, 수거2/세bin은찾지못했다.
  `no_path_in_discrete_fixture`는실제주행이불가능하다는결론이아니다.
  5cm SLAM raster/8방향/여유/임시접근점/근사정합·최종bin미설치의한계가있다.

명목tape1↔tape3의수평gap은34.5cm이고현재Nav2차체폭은32cm다.
tape1↔tape2의모서리최단간격은약31.1cm다. 이수치는설치도좌표계산이며실측아니다.
좁은gap에서팔/물건돌출·회전·정합오차를무시하거나keepout을줄여경로를만들지않는다.
Pi가능후실제테이프범위/차체·팔돌출/최종bin설치·AMCL정합을확인해야한다.
경로준비가되지않은물체는집기전에차단하는원칙을유지한다.

## 다음 모의 계획

1. 현재/제안물체·실제bin관측과명목bin을구분하는장면manifest.
2. 실제프로필확인전엔fixture footprint만. target stance를고정점주변에서찾되
   collision·팔도달·시야를모두통과하기전엔operational=false.
3. 새폐쇄맵/keepout/명확한start-goal과유효oracle관측을고정한뒤RPP/DWB다중조건계획을검토.
   지금ROS/Nav2실행·기본controller교체는승인받지않았다.
4. carry는일반A*/NavigateToPose경로를쓰지않고verified_carry의기주행/카메라증거조건을별도적용.
   차체/팔/적재물전체외곽이검증되지않으면이동허가하지않는다.
