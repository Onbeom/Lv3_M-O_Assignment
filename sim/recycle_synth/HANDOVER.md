# 인수인계 — 분리수거 합성 데이터·기준선·집기 시연 (`sim/recycle_synth/`)

작성: Claude 세션 「Isaac 합성 데이터로 물품 판별 기준선 만들기」, 2026-12-02. 다음 작업자: 같은 PC의 Codex.
자세한 실행법·라벨 형식·물리 단순화 이유는 같은 폴더 `README.md`에 있다. 이 문서는 "지금 어디까지, 다음에 뭘"만 적는다.

## 외부 실사 고정 학습 파일럿 (2026-12-03)
WaRP60train/33val고정1회,20/33=60.6% macroF1.554/other오수락4/5로실물적용불가. prepared/feature/head새산출물만 artifacts/external_training_v1,기존v1/VLA/정책불변. EXTERNAL_TRAIN_RESULTS.md/STATUS0-T. 튜닝/재평가/합성혼합안함.

## 외부 데이터 최신 추가 (2026-12-02)
WaRP v3 CC0에서110후보육안선별→외부93crop(캔25/병25/음료팩26/other17),train후보60/external_val33. artifacts/external_waste_v1/linked_v1는기존제품geometry20scene와출처·역할구분연결(113항목),geometry는학습후보아님. 학습/특징추출/모델실행없음. 상세 EXTERNAL_RESULTS.md/EXTERNAL_DATA.md. TACO/SortWaste사진조건·타로봇궤적규약확정전반영보류.

## 최신 작업 순서·모델 (2026-12-02)
제품 모델링 → 합성데이터 → R1~R3 해결 → 검토 대기 중 DWB/RPP 비교 → 모델 경량화. 상세 PRODUCT_V2.md 및 STATUS 0-J. 제품123개 메시 초안은 artifacts/recycle_products_v2/meshes_draft2, 단색 geometry_pilot는 렌더/라벨 확인용. 원래v1·난수순서 불변.

## 0. 최신 사용자 확정 (2026-12-02, STATUS 0-I)
- 각1개 총3개, 랜덤 위치·상황·찌그러짐. 정량 찌그러짐 범위/분포는 미제공.
- can: 코카콜라 오리지널250ml, h133mm·직경52.5mm·원기둥(단위 사용자 재확인).
- pet: 몬스터볼 소다맛220ml(위 포켓볼 제외), 뚜껑 포함h170mm·직경52.8mm·5각기둥, 뚜껑직경23mm.
- pack: 남양 초코에몽190ml, h118×50×37mm·직육면체.
- 기존 ref R6 zip의 can_slim/pet_bottle/paper_pack과 meshes는 비교용. 제품 치수·모양·인쇄와 손목 D435 시점 일치 미검증. v1 96%와 시연59개를 새 실물 성능으로 취급하지 않음.
- v2는 새 제품 메시/시점/무작위 조건 설계 검토부터. v1 폴더·메시·gen 난수 순서 보존, 아직 생성/학습 안 함.
- 오늘 시연 p3_A/B/C 중 C에만 수거함 실물1개(앞/위 열린 상자)를 둔 상태로 SLAM. 최종 요구는 맵당3개. 미관측 수거함을 배치 완료로 추정하지 않음.
- 이 세션 통합 진행, Codex 「Lv3 검토」에 메시지로 검토. ToClaude는 해결 확인된 내용만 정리, 미해결은 유지.

## 1. 한 줄 요약
Isaac Sim 6.1에서 캔·페트·종이팩(멀쩡함/찌그러짐) 사진 6,000장을 만들었다. 고정 SmolVLM2 특징 + 작은 MLP로 종류 판별 96 %(sim, 같은 모양을 학습한 경우)가 나와 **LoRA는 지금 불필요**하다고 판단했다. 같은 장면으로 로봇이 집어 수거함에 넣는 **교사 시연 59개(성공률 98 %)**를 실물 시연과 같은 형식으로 저장했다. 모든 파일은 새 파일이고 커밋하지 않았다.

## 2. 결과물 위치
| 무엇 | 위치 |
|---|---|
| 코드(새 파일만) | `sim/recycle_synth/` — `meshes.py`, `gen.py`, `baseline.py`, `demo.py`, `crush_spec.json`(빈 값), `README.md`, 이 문서 |
| 메시 라이브러리(종류별 멀쩡함 1 + 찌그러짐 40) | `~/recycle_synth_data/meshes/` (2.4 MB) |
| 합성 사진 v1 6,000장(RGB·깊이 mm·마스크·`labels.jsonl`) | `~/recycle_synth_data/v1/` (539 MB) |
| 기준선 특징·표 | `~/recycle_synth_data/v1/feats/` (1.4 GB), `~/recycle_synth_data/v1/results.md` |
| 교사 시연 v1(장면 0~79) | `~/recycle_synth_data/demos_v1/ok/`(59개), `fail/`(1개), `results.jsonl` (320 MB) |
| 진행 기록 | `.claude/STATUS.md` 맨 끝 '분리수거 합성 데이터 + 고정 SmolVLM 기준선' 절 |

## 3. 실행 환경
- Isaac 쪽(`gen.py`, `demo.py`): `~/isaacsim6_venv/bin/python`. GPU 8 GB라 **Isaac 렌더와 학습·특징 추출을 동시에 돌리지 않는다**.
- 학습 쪽(`baseline.py`): `~/IsaacLab/.venv/bin/python`, `HF_HUB_OFFLINE=1`. SmolVLM2-500M은 캐시에 있다(다운로드 금지, 필요하면 사용자 승인).
- 오래 걸리는 작업(생성 9분, 특징 10분, 시연 80장면 77분)은 백그라운드로 돌리고 로그를 남긴다. 예: `... > ~/recycle_synth_data/xxx.log 2>&1; echo EXIT $? >> ~/recycle_synth_data/xxx.log`

## 4. 주요 명령
```bash
cd ~/waffle-mpx-lyrical
# 사진 더 만들기(같은 폴더는 --n만 키우면 이어서)
~/isaacsim6_venv/bin/python sim/recycle_synth/gen.py --out ~/recycle_synth_data/v1 --seed 1 --n 12000
# 만든 장면 다시 보기(저장 없음, 외부 자유 시점)
~/isaacsim6_venv/bin/python sim/recycle_synth/gen.py --replay ~/recycle_synth_data/v1 --random 20 --hold 5
# 기준선
HF_HUB_OFFLINE=1 ~/IsaacLab/.venv/bin/python sim/recycle_synth/baseline.py extract ~/recycle_synth_data/v1
~/IsaacLab/.venv/bin/python sim/recycle_synth/baseline.py report ~/recycle_synth_data/v1
# 집기·놓기 시연 보기 / 저장
~/isaacsim6_venv/bin/python sim/recycle_synth/demo.py --scenes ~/recycle_synth_data/v1 --random 3 --gui
~/isaacsim6_venv/bin/python sim/recycle_synth/demo.py --scenes ~/recycle_synth_data/v1 --ids 80 200 --record ~/recycle_synth_data/demos_v1
```

## 5. 핵심 수치(sim 기준, 검토 세션 조건부 승인)
- (a) zero-shot SmolVLM: 45 %(거의 늘 "bottle"), 보정해도 47 %. 쓸 수 없다.
- (b) 고정 특징 + MLP: 격자 4×4 96 %, 마지막 토큰 92 %. 학습량 200장 88 %, 800장 92 %. 처음 보는 조건에서 떨어진다: 비슷한 방해물 90→5 %, 색 바뀜 96→68 %, 누움 80→56 %. 원인은 데이터 범위다.
- (c) 깊이 높이 규칙: 54 %. 멀쩡하게 서 있는 교안 크기 물품만 보면 96 %, 높이 우선 + VLM 보조는 98 %. 찌그러짐 44 %, 누움 5 %.
- 위치: VLM 회귀는 16 cm라 쓰기 어렵다. 깊이 점 중앙은 0.9 cm(정답 마스크 사용).
- 시연: 시도 60 / 성공 59. 받침대 위 찌그러진 페트는 0개, 찌그러진 팩은 2개뿐이라 부족하다.

## 6. 사용자가 정한 것

> 아래는 과거 조건이다. 찌그러진 물품 여부는 최신 0절에서 랜덤으로 확정됐으며, 미제공인 것은 정량 범위/분포다.
- 메시를 바꾸지 않으면 같은 폴더(v1)에 `--n`만 키워 이어 붙인다. **메시를 바꾸면 반드시 새 폴더 + 새 seed**를 쓴다(v2).
- 사진 6,000장은 물품 판별용으로 충분하다. 찌그러짐 범위가 확정되면 그때 v2를 새로 만든다.
- 학습용 시연을 저장할지는 작업자가 판단한다(지금: 성공은 `ok/`, 실패는 `fail/`에 둔다).
- 높이는 '확실한 조건에서 최고 근거'라는 사용자 의견. 권장안은 '높이와 VLM이 일치하면 실행, 높이가 어느 기준에도 안 맞으면 VLM을 따르고, 서로 다른 종류를 가리키면 재관측'이다. 실제 과제에 찌그러진 물품이 나오는지는 사용자 확인 대기.

## 7. 아직 안 한 것 / 다음 할 일
1. **찌그러짐 범위 수치 대기**: 사용자가 찾아 준다고 했다. Notion 발제·교안·GitHub에는 없었다. 받으면 다음 순서로 한다.
   1. `crush_spec.json`의 `height_mm`·`width_mm`를 채운다.
   2. `meshes.py ~/recycle_synth_data/meshes_spec --spec sim/recycle_synth/crush_spec.json`
   3. `gen.py --meshes ~/recycle_synth_data/meshes_spec --out ~/recycle_synth_data/v2 --seed 2 --n 6000`
   4. `baseline.py extract/report v2`
   5. `demo.py --scenes ~/recycle_synth_data/v2 --record ~/recycle_synth_data/demos_v2`
2. 시연을 늘린다(`--ids 80 200`). 그다음 이 시연으로 VLA 다가가기를 학습할지 정한다. 형식이 `learning/policy.py`·`lessons/13-react/vla_*.py`와 같아 그대로 넣을 수 있다. 다만 sim 관절값에는 실물 offsets가 없으니 실물과 섞을 때 주의한다. `phases`로 approach 구간만 골라 쓸 수 있다.
3. 실물 검증은 사진 수집 뒤에 한다. 종류별 50장 이상을 `/pick_task snap`으로 모으고, sim 출력층을 그대로 평가한 뒤 sim + 실물 5겹으로 평가한다. Wilson 95 % 구간 하한으로 판정한다(≥95 %면 그대로, 85~95 %면 데이터 추가, <85 %면 LoRA 시험). 실물 평가 스크립트는 아직 없다.
4. 실물에서 물체 상자·마스크를 얻는 방법(깊이 덩어리 / VLM 격자 / 검출기)은 아직 정하지 않았다.
5. 정책 실험실(`ref/project3-recycling-policy-lab`)의 '높이 = 거부권' 재검토는 사용자가 결정한 뒤 별도 검토 요청으로 보낸다.

## 8. 알려진 문제·주의
- `demo.py`의 물리 단순화(이유는 README에 있다):
  - 차체는 운동학으로 움직인다. 이 URDF를 PhysX에 올리면 1.9° 기울어 오른쪽 바퀴가 뜬다.
  - 손가락은 끝 패드만 충돌한다.
  - 물품에는 점 150개 이하의 숨은 충돌 메시를 따로 둔다.
  - 8 cm 들어 올린 뒤에는 고정 관절로 붙여 옮긴다.
  - 옆 벽·칸막이는 뺀다(직선 주행).
- `demo.py` 안의 `--diag`, `--diag-grasp`, 환경 변수 `DEMO_*`·`DIAG_*`는 점검용이다. 지워도 되지만 원인 재현에 쓸 수 있다.
- 시뮬 깊이는 투명 페트도 불투명하게 본다. 실물 D435는 구멍이 생긴다.
- `gen.py`의 무작위 순서를 바꾸면 v1 장면 재현(`--replay`, `demo.py`)이 깨진다. 조건을 바꿀 때는 새 폴더·새 seed를 쓴다.
- 「프로젝트3 검토 세션」 승인은 기준선(사진·표)까지 받았다. 시연(`demo.py`)은 **검토 전**이다.

최신 기록 승인: 완성본 승인 turn `01a2355e-2a1a-7221-a134-92dd698d9a97`(문서·관측 분석 한정, 승인 기록 갱신 추가 재검토 불필요).

Lv3 검토 최종 공개·이번 자료 추가 범위 완료 승인: turn01a236f3-647d-7b53-afe5-150d9ed342e6. 후속 consumer/학습·다른 자료 반영은 별도 검토.

최종 결과 공개·고정 파일럿 범위 완료 승인: Lv3 검토 turn01a2377b-f7e8-73f1-8792-97accbc6cd39. 기존 정책 유지, 재튜닝/자료 확대/sim-real 비교/배포는 별도 계획 검토.
