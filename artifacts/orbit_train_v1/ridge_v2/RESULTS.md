# 실물 원주 인식 기준선 v2 결과

- one lap per label, same room/carpet/gripper/day, no crushed items: NOT real performance
- index ac11d637, features 7237142b, fit 84 s

## 상자 조건 rev (사용자 검토 상자 = 상한)

| 시험 | 카펫만(학습·시험 모두 카펫) | main | carpet(main 모델) | box_only | no_gripper | 우연 |
|---|---|---|---|---|---|---|
| T1 품목 세움→눕힘 | 0.686 (bal 0.351) | 0.982 (bal 0.984, n 2010) | 0.055 (bal 0.221, n 1259) | 0.921 (bal 0.939, n 2010) | 0.967 (bal 0.958, n 2010) | 0.2 |
| T1 품목 눕힘→세움 | - | 1.0 (bal 1.0) | 0.347 | 0.999 | 0.999 | 0.2 |
| T1 자세, chocoemong190_choco 빼고 | 0.63 (bal 0.567) | 0.986 (bal 0.98, n 959) | 0.66 (bal 0.5, n 940) | 0.974 (bal 0.961, n 959) | 0.986 (bal 0.98, n 959) | 0.5 |
| T1 자세, chocoemong190_matcha 빼고 | 0.57 (bal 0.562) | 0.982 (bal 0.986, n 877) | 0.551 (bal 0.5, n 681) | 0.973 (bal 0.965, n 877) | 0.983 (bal 0.987, n 877) | 0.5 |
| T1 자세, coke250 빼고 | 0.704 (bal 0.698) | 0.894 (bal 0.891, n 577) | 0.544 (bal 0.578, n 318) | 0.709 (bal 0.7, n 577) | 0.794 (bal 0.787, n 577) | 0.5 |
| T1 자세, pokeball_soda220_label 빼고 | 0.598 (bal 0.602) | 0.998 (bal 0.998, n 587) | 0.511 (bal 0.5, n 184) | 0.99 (bal 0.989, n 587) | 1.0 (bal 1.0, n 587) | 0.5 |
| T1 자세, pokeball_soda220_nolabel 빼고 | 1.0 (bal 1.0) | 0.996 (bal 0.996, n 479) | 1.0 (bal 1.0, n 24) | 0.996 (bal 0.996, n 479) | 0.985 (bal 0.985, n 479) | 0.5 |
| T2 같은 바퀴 item (참고) | 0.823 (bal 0.701) | 1.0 (bal 1.0, n 340) | 0.302 (bal 0.186, n 215) | 0.988 (bal 0.991, n 340) | 1.0 (bal 1.0, n 340) | 0.2 |
| T2 같은 바퀴 pose (참고) | 0.828 (bal 0.826) | 1.0 (bal 1.0, n 340) | 0.595 (bal 0.522, n 215) | 0.997 (bal 0.996, n 340) | 1.0 (bal 1.0, n 340) | 0.5 |
| T2 같은 바퀴 label (참고) | 0.628 (bal 0.55) | 1.0 (bal 1.0, n 340) | 0.056 (bal 0.103, n 215) | 0.985 (bal 0.986, n 340) | 1.0 (bal 1.0, n 340) | 0.083 |

보는 각도 층별 main 정답률 (T1 품목 세움→눕힘 / 눕힘→세움):

- T1_item_standing_to_lying: corner: 0.995 (n 390), end: 0.983 (n 177), face: 0.966 (n 407), oblique: 0.983 (n 860), side: 0.989 (n 176)
  - 자동 상자 출처: colour_at_target_uv: 0.992 (n 132), depth+colour: 0.981 (n 1878)
  - 사용자 수정 여부: False: 0.981 (n 1795), True: 0.995 (n 215)
  - 라벨별: chocoemong190_choco|lying_narrow: 1.0, chocoemong190_choco|lying_wide: 1.0, chocoemong190_matcha|lying_narrow: 0.977, chocoemong190_matcha|lying_wide: 0.92, coke250|lying: 1.0, pokeball_soda220_label|lying: 0.97, pokeball_soda220_nolabel|lying: 1.0
- T1_item_lying_to_standing: corner: 1.0 (n 436), face: 1.0 (n 447), oblique: 1.0 (n 289), round: 1.0 (n 297)
  - 자동 상자 출처: depth+colour: 1.0 (n 1469)
  - 사용자 수정 여부: False: 1.0 (n 1380), True: 1.0 (n 89)
  - 라벨별: chocoemong190_choco|standing: 1.0, chocoemong190_matcha|standing: 1.0, coke250|standing: 1.0, pokeball_soda220_label|standing: 1.0, pokeball_soda220_nolabel|standing: 1.0

## 상자 조건 auto (자동 상자 v2 = 실사용에 가까움)

| 시험 | 카펫만(학습·시험 모두 카펫) | main | carpet(main 모델) | box_only | no_gripper | 우연 |
|---|---|---|---|---|---|---|
| T1 품목 세움→눕힘 | 0.525 (bal 0.359) | 0.965 (bal 0.958, n 2010) | 0.093 (bal 0.193, n 1376) | 0.879 (bal 0.883, n 2010) | 0.942 (bal 0.921, n 2010) | 0.2 |
| T1 품목 눕힘→세움 | - | 1.0 (bal 1.0) | 0.311 | 1.0 | 1.0 | 0.2 |
| T1 자세, chocoemong190_choco 빼고 | 0.588 (bal 0.53) | 0.975 (bal 0.963, n 959) | 0.66 (bal 0.5, n 940) | 0.966 (bal 0.948, n 959) | 0.976 (bal 0.964, n 959) | 0.5 |
| T1 자세, chocoemong190_matcha 빼고 | 0.577 (bal 0.561) | 0.984 (bal 0.988, n 877) | 0.553 (bal 0.5, n 685) | 0.966 (bal 0.956, n 877) | 0.985 (bal 0.989, n 877) | 0.5 |
| T1 자세, coke250 빼고 | 0.88 (bal 0.873) | 0.929 (bal 0.927, n 577) | 0.474 (bal 0.5, n 325) | 0.841 (bal 0.836, n 577) | 0.891 (bal 0.887, n 577) | 0.5 |
| T1 자세, pokeball_soda220_label 빼고 | 0.619 (bal 0.635) | 0.991 (bal 0.991, n 587) | 0.543 (bal 0.5, n 197) | 0.974 (bal 0.972, n 587) | 0.995 (bal 0.994, n 587) | 0.5 |
| T1 자세, pokeball_soda220_nolabel 빼고 | 0.887 (bal 0.474) | 1.0 (bal 1.0, n 479) | 0.935 (bal 0.5, n 124) | 0.977 (bal 0.976, n 479) | 0.996 (bal 0.996, n 479) | 0.5 |
| T2 같은 바퀴 item (참고) | 0.791 (bal 0.734) | 1.0 (bal 1.0, n 340) | 0.231 (bal 0.193, n 225) | 0.982 (bal 0.985, n 340) | 1.0 (bal 1.0, n 340) | 0.2 |
| T2 같은 바퀴 pose (참고) | 0.853 (bal 0.854) | 1.0 (bal 1.0, n 340) | 0.6 (bal 0.505, n 225) | 0.994 (bal 0.993, n 340) | 1.0 (bal 1.0, n 340) | 0.5 |
| T2 같은 바퀴 label (참고) | 0.618 (bal 0.598) | 1.0 (bal 1.0, n 340) | 0.071 (bal 0.1, n 225) | 0.974 (bal 0.974, n 340) | 1.0 (bal 1.0, n 340) | 0.083 |

보는 각도 층별 main 정답률 (T1 품목 세움→눕힘 / 눕힘→세움):

- T1_item_standing_to_lying: corner: 1.0 (n 390), end: 0.881 (n 177), face: 0.963 (n 407), oblique: 0.962 (n 860), side: 0.994 (n 176)
  - 자동 상자 출처: colour_at_target_uv: 0.932 (n 132), depth+colour: 0.968 (n 1878)
  - 사용자 수정 여부: False: 0.966 (n 1795), True: 0.958 (n 215)
  - 라벨별: chocoemong190_choco|lying_narrow: 1.0, chocoemong190_choco|lying_wide: 1.0, chocoemong190_matcha|lying_narrow: 0.981, chocoemong190_matcha|lying_wide: 0.924, coke250|lying: 1.0, pokeball_soda220_label|lying: 0.836, pokeball_soda220_nolabel|lying: 1.0
- T1_item_lying_to_standing: corner: 1.0 (n 436), face: 1.0 (n 447), oblique: 1.0 (n 289), round: 1.0 (n 297)
  - 자동 상자 출처: depth+colour: 1.0 (n 1469)
  - 사용자 수정 여부: False: 1.0 (n 1380), True: 1.0 (n 89)
  - 라벨별: chocoemong190_choco|standing: 1.0, chocoemong190_matcha|standing: 1.0, coke250|standing: 1.0, pokeball_soda220_label|standing: 1.0, pokeball_soda220_nolabel|standing: 1.0


## 해석 (Lv3 확인 12-07 정정 반영)
- **물체에서 오는 판정의 근거는 box_only다:** 물체 영역만 남겨도 T1 품목 .92/.88(rev/auto). 배경 단서가 바퀴 구분에 일부 섞여 있다(카펫 bal .35 > 우연 .2).
  - main 모델에 카펫 자르기를 넣은 점수(.055/.093)는 근거로 쓰지 않는다. 학습 분포 밖 입력이라 우연 수준이 나오는 게 당연하다.
- **카펫 수치는 bal만 쓴다.** acc .686과 bal .351 차이는 카펫 장을 찾은 수가 라벨마다 고르지 않아서 생긴다. nolabel 빼기의 카펫 1.0은 n 24라 판정에 쓰지 않는다.
- **"배경 단서 섞임" 표시:** T1 품목 세움→눕힘, T1 자세 coke 빼기, T2 전부.
- **라벨별 카펫 장 수**(찾은 장/전체):
  - rev: choco|lying_narrow 322/322, choco|lying_wide 298/317, choco|standing 320/320, matcha|lying_narrow 246/309, matcha|lying_wide 129/262, matcha|standing 306/306, coke250|lying 146/280, coke250|standing 172/297, pk_label|lying 94/269, pk_label|standing 90/318, pk_nolabel|lying 24/251, pk_nolabel|standing 0/228
  - auto: choco|lying_narrow 322/322, choco|lying_wide 298/317, choco|standing 320/320, matcha|lying_narrow 246/309, matcha|lying_wide 133/262, matcha|standing 306/306, coke250|lying 154/280, coke250|standing 171/297, pk_label|lying 107/269, pk_label|standing 90/318, pk_nolabel|lying 116/251, pk_nolabel|standing 8/228
- **약점과 다음 촬영 근거:**
  - coke 세움/눕힘 구분: main .894/.929, box_only .709/.841. 원통은 물체 밖 정보에 기댄다.
  - 끝면에서 본 장(end): .881. 라벨 페트 눕힘(auto): .836.
  - → 다른 바닥·다른 날 재촬영과 여러 시점 촬영(orbit_multi_v1) 때 이 경우를 늘린다.
- **결론(그대로):** 같은 날·같은 바닥에서 바퀴·자세가 바뀐 경우의 일반화. 찌그러짐 없음, 실제 성능 아님.
