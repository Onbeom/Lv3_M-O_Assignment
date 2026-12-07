# WaRP 기존ZIP 추가240후보 선별 계획 — 추출 승인 대기

기존 승인 archive(v3 CC0)에서만 추가 후보를 읽는다. 추가 다운로드 없음.
external_expand_audit.py는 metadata만읽어240후보/각60/declared4,356,140B를 계획했다.
scene원본정확매칭·공식train만·기존110원본배제·시간파싱/600초embargo·고정salt역할·그룹당3개이하.
현재 train218/dev6/holdout16, dev pack0이므로 원래4모델 선택계획은 불가다.
리시드/분할조작으로 채우지 않는다. 이번 범위는 추출·중복감사·육안라벨선별뿐,
학습·모델선택·feature·새holdout예측 없음. 기존33평가/공식test/train구분 그대로 둔다.

external_expand_extract.py: archiveSHA재확인/ZIP안전검사/목록명시멤버240만,
실제읽기64MiB하드상한/개별25MiB/12Mpixel·변8192·기존decode안전규약,
원본byte/SHA/dHash/원본scene/시각그룹/role/라이선스/깊이·행동null 기록.
기존110 및 신규후보간 SHA동일/dHash<=4 모두 감사목록·양쪽새후보격리, 대체추출 안함.
새 artifacts/external_expand_v1/curation만, 기존데이터/정답변경 없음.
4contactsheet를 직접검토, pack은milk/juice하위 중실제팩구조만/모호하면격리,
재질/제품정체단정 안함. source그룹·role는육안선별때변경하지 않음.
후보개수와최종승인개수는별개이며품질성능주장 안함.

후보 명령(검토후):
`python3 sim/recycle_synth/external_expand_extract.py artifacts/external_waste_v1 artifacts/external_expand_v1/metadata artifacts/external_expand_v1/curation`
CPU/로컬ZIP읽기만, Pi/ROS/GPU/설치/네트워크 없음. 제한위반시중단/결과보존·자동재시도없음.
선별완성뒤분할누출/실제파일·샘플·합계/SHA·라이선스검토를 다시 받는다.
