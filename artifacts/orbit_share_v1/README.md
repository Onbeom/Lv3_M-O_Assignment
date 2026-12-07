# 실물 원주 사진 + 사용자 검토 상자 (orbit_share_v1, 12-07 촬영)

- 손목 D435 컬러 640×480. 물품 하나를 바닥에 두고 로봇이 한 바퀴 돌며 찍음. 장 수 3479, 라벨 12개(품목|자세), 바퀴는 라벨마다 1개.
- 상자: 자동 상자(깊이+색)를 사용자가 모든 장에서 직접 확인·수정함. 수정 304장, 쓸 수 없음 0.
- 형식: `annotations.jsonl`(장마다 상자·라벨·보는 각도·분할), `coco.json`, `yolo/`(classes.txt 순서).
- `split`: 바퀴마다 6° 묶음 6개 = val, 그 앞뒤 5° = gap(쓰지 않음), 나머지 train. **이웃 장이 매우 비슷하므로 무작위로 다시 나누지 말 것.**
- `view`: 정면·비스듬·모서리(눕힌 병·캔은 옆면·비스듬·끝면). 사용자가 바퀴마다 정한 정면 장 기준, odom 각도라 수 ° 오차 — 대략적 구분.
- `orientation`: 초코 16:07 바퀴는 폴더 이름이 lying이지만 사진상 좁은 면이 바닥이라 lying_narrow로 고침(`orientation_folder`에 원래 이름).

## 주의
- 같은 방·같은 회색 카펫·같은 그리퍼·같은 날. 이 자료 안에서 나눈 검증 점수는 실제 성능이 아님.
- 찌그러진 물품 없음. 깊이 영상은 들어 있지 않음(필요하면 요청).
- 투명 페트(pokeball_soda220_nolabel)는 깊이가 거의 없어 촬영 중 거리가 일정하지 않음.

## 라벨 번호
0: chocoemong190_choco|lying_narrow
1: chocoemong190_choco|lying_wide
2: chocoemong190_choco|standing
3: chocoemong190_matcha|lying_narrow
4: chocoemong190_matcha|lying_wide
5: chocoemong190_matcha|standing
6: coke250|lying
7: coke250|standing
8: pokeball_soda220_label|lying
9: pokeball_soda220_label|standing
10: pokeball_soda220_nolabel|lying
11: pokeball_soda220_nolabel|standing
