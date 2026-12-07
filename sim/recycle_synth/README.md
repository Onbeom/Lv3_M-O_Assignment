# 분리수거 물품 합성 데이터 (Isaac Sim 6.1) + 고정 SmolVLM 기준선

로봇 D435 컬러 카메라 시점에서 캔·페트병·종이팩을 여러 조건으로 바꿔 렌더한 사진·깊이·라벨과,
그 데이터로 'SmolVLM2 고정 특징 + 작은 출력층'이 얼마나 되는지 보는 기준선 스크립트.
LoRA·SFT는 하지 않는다(필요 여부 판단 근거만 만든다).

| 파일 | 역할 | 실행 환경 |
|---|---|---|
| `meshes.py` | 물품 메시(원본 치수) + 찌그러짐 변형 라이브러리, 방해물 6종 | 아무 numpy 파이썬 |
| `gen.py` | 장면 무작위 배치 → RGB·깊이·마스크·라벨 | `~/isaacsim6_venv/bin/python` |
| `baseline.py` | (a) zero-shot (b) 고정 특징 + 선형/MLP (c) 깊이 규칙, 조건별 표 | `~/IsaacLab/.venv/bin/python` |

## 실행

```bash
cd ~/waffle-mpx-lyrical
~/isaacsim6_venv/bin/python sim/recycle_synth/meshes.py ~/recycle_synth_data/meshes        # 1회, 2.4 MB
~/isaacsim6_venv/bin/python sim/recycle_synth/gen.py --out ~/recycle_synth_data/v1 --n 6000   # 장당 약 0.08 s
HF_HUB_OFFLINE=1 ~/IsaacLab/.venv/bin/python sim/recycle_synth/baseline.py extract ~/recycle_synth_data/v1
~/IsaacLab/.venv/bin/python sim/recycle_synth/baseline.py report ~/recycle_synth_data/v1     # → v1/results.md
~/IsaacLab/.venv/bin/python sim/recycle_synth/baseline.py extra ~/recycle_synth_data/v1      # 보정 zero-shot·변형 분할·각주 → results.md 7절
```

- `gen.py`는 이어서 만든다(같은 명령을 다시 실행하면 `labels.jsonl` 마지막 다음 번호부터). 장마다 시드가 `[seed, 번호]`라 같은 번호는 같은 장면.
- GPU 8 GB: Isaac 렌더와 `baseline.py extract/report`를 동시에 돌리지 않는다.
- 원본 에셋(`ref/project3_isaac_assets/usd/props/item_stand·recycle_bin·obstacle_box.usda`)은 참조만 하고 고치지 않는다. 물품은 같은 치수·색으로 `meshes.py`가 새로 만든다(변형 때문에).

## 직접 더 만들기 (순서)

1. GPU 비우기: `nvidia-smi`로 Isaac·학습 프로세스가 없는지 확인(8 GB라 하나씩만).
2. (처음 한 번 / 찌그러짐 모양을 바꿨을 때만) 메시 라이브러리: `meshes.py OUT` — 종류별 변형 수는 `build_library(n_crushed=40)`.
3. 조건 비율 바꾸기(선택): `gen.py`에서
   - 찌그러짐 `crushed = rng.random() < .35`, 누움 `< .12`, 색 바뀜 `< .3`, 크기 `uniform(-.02, .02)`
   - 방해물 `has_d = rng.random() < .55`, 받침대 개수 `n_stand ... p=[.3, .35, .2, .15]`
   - 거리 `floor_spot(dmin=.3, dmax=1.4)`, 칸막이 `n_p ... p=[...]`, 조명 `sample_frame()`의 `light`
4. 생성: 새 폴더로(예: v2) `gen.py --out ~/recycle_synth_data/v2 --n 6000 --seed 2`. 기존 폴더에 더 붙이려면 같은 `--out`·`--seed`로 `--n`만 키운다(이어서 만듦). 6,000장 ≈ 9분, 약 540 MB.
5. 눈으로 확인: `frames/*_rgb.jpg` 몇 장, 라벨은 `labels.jsonl`.
6. 특징 추출: `baseline.py extract ~/recycle_synth_data/v2` (약 10분, GPU 2 GB, 특징 파일 약 1.4 GB).
7. 표: `baseline.py report ~/recycle_synth_data/v2` → `v2/results.md`, 이어서 `baseline.py extra ~/recycle_synth_data/v2` (7절 추가).

## 찌그러짐 범위(발제 기준) 넣기

1. `sim/recycle_synth/crush_spec.json`에 종류별 `height_mm`·`width_mm` [최소, 최대]를 채운다(너비 = 세웠을 때 위에서 본 가로 최대 폭).
2. 새 메시 폴더로 라이브러리를 만든다(기존 `meshes/`는 v1 라벨이 쓰므로 덮어쓰지 않음):
   `~/isaacsim6_venv/bin/python sim/recycle_synth/meshes.py ~/recycle_synth_data/meshes_spec --spec sim/recycle_synth/crush_spec.json`
   → 찌그러진 변형마다 목표 높이·너비를 범위 안에서 고르게 뽑아 맞춘다. 출력에 종류별 h·w 범위가 찍힌다.
3. 새 데이터 폴더로 생성: `gen.py --meshes ~/recycle_synth_data/meshes_spec --out ~/recycle_synth_data/v2 --seed 2 --n 6000`
   (범위가 정해진 종류의 찌그러진 물품은 크기 흔들기를 끈다 — 메시가 이미 범위 안.)

## 눈으로 보기

**이미 만든 학습용 장면 다시 보기(권장):** `gen.py --replay ~/recycle_synth_data/v1 --ids 0 20 --hold 5`(무작위 20장은 `--random 20`) — 저장 없이 0~19번 장을 그 폴더의 seed·메시로 똑같이 다시 놓고 창에 띄운다. 장마다 물품 목록과 사진 경로를 출력하고, 라벨과 다르면 ※로 알린다(메시를 바꿨다면 다를 수 있음).

새 장면을 만들면서 보기:
`--gui --hold 5`: Isaac 창을 띄우고 장면 하나를 5초씩 유지한다(저장도 그대로 함). 그동안 마우스로 시점을 돌려 볼 수 있다.
- `--view free`(기본): 외부 자유 시점. 로봇 몸통(회색)과 D435(빨강)를 반투명 상자로 표시(카메라 뒤라 사진에는 안 찍힘).
  Alt+왼쪽 끌기 = 회전, Alt+가운데 끌기 = 이동, 휠 = 확대/축소, 물체 클릭 후 F = 그 물체로 맞춤.
- `--view robot`: 창 화면 = 로봇 카메라.
- 보기용은 저장 폴더를 따로(예: `~/recycle_synth_data/view_test`) 쓴다. 장면은 매 장 통째로 새로 놓이며, 로봇 주행·집기는 없다.

## 집기·놓기 시연 (`demo.py`)

합성 데이터 폴더의 N번 장면을 그대로 다시 놓고(같은 seed·메시), 로봇을 올려 교사(규칙·IK)가
**물품 쪽 주행 → 정면 다가가기 → IK 집기 → 들기 → 맞는 수거함 앞으로 주행 → 수거함 안에 놓기**를 한다.

```bash
cd ~/waffle-mpx-lyrical
# 보기: 외부 자유 시점(마우스 회전·이동), 무작위 3장면
~/isaacsim6_venv/bin/python sim/recycle_synth/demo.py --scenes ~/recycle_synth_data/v1 --random 3 --gui
# 시연 저장(창 없이): ok/·fail/ 아래 장면별 episode.json·frames.jsonl·사진, results.jsonl에 결과 요약
~/isaacsim6_venv/bin/python sim/recycle_synth/demo.py --scenes ~/recycle_synth_data/v1 --ids 0 200 --record ~/recycle_synth_data/demos_v1
```

- 저장 형식은 실물 시연(`~/pick_demos_real`, `learning/policy.py`)과 같다: `state`·`action` = [전진 m/s, 회전 rad/s, joint1~4 rad, gripper m], 로봇 D435 640×480, 5 Hz.
  episode.json에 장면 번호·대상(종류·상태·놓인 곳)·수거함·결과·단계별 프레임 범위(`phases`: approach·pick·carry·place)를 적는다.
  시뮬 관절값이라 실물 offsets는 없다(실물과 섞을 땐 주의).
- `--debug`: 집기·놓기 순간을 옆·위에서 찍은 `debug_*.jpg`를 함께 저장.
- 시연 장면은 합성 사진 장면에서 **옆 벽·칸막이를 뺀다**(직선 주행 교사라 길 찾기가 없음 — Nav2 몫). 바닥·조명·뒤 벽·받침대·물품·방해물은 같다.
- 수거함 3개(캔·페트·종이)는 로봇 뒤쪽 반원(0.9~1.3 m)에 무작위로 나란히 놓는다.
- 대상에서 빼는 물품: 누운 것, 패드 사이(최대 74 mm, 여유 포함 62 mm)에 드는 단면이 없는 것, 로봇 몸이 다른 물체·받침대와 겹치거나 길이 막힌 것, 팔이 안 닿는 것 → 결과 `skip`과 이유.

물리 단순화(실물과 다른 점):
- **차체는 운동학**: 명령한 (전진, 회전)을 적분해 자세를 놓는다. 이 URDF를 PhysX에 올리면 차체가 왼쪽으로 약 1.9° 기울어 오른쪽 바퀴가 떠서 헛돌기 때문(미끄러짐·odom 오차는 재현 안 함).
- **손가락 충돌**: URDF 손가락 충돌체(손가락 메시 전체의 볼록 껍질, 질량 1 g)는 가벼운 물품을 뚫고 지나가서, 끄고 손가락 끝에 패드(열림 16~74 mm)를 둔다.
- **물품 충돌체**: 보이는 메시(점 1,778개)는 PhysX 볼록 껍질 꼭짓점 제한에서 잘려(캔이 9 cm까지만 충돌) 점 ≤150개짜리 숨은 충돌 메시를 따로 둔다.
- **들고 옮기기**: 실제로 8 cm 들어 올린 것(물리)을 확인한 뒤에만 물품을 손가락에 고정 관절로 붙여 옮기고, 놓을 때 푼다(순간이동하는 차체에서 미끄러져 떨어지는 것 방지). 집기 성공 여부는 물리 결과다.

### 찌그러짐 범위를 넣은 v2로 시연 다시 만들기

1. `crush_spec.json` 채우기 → `meshes.py ~/recycle_synth_data/meshes_spec --spec sim/recycle_synth/crush_spec.json`
2. `gen.py --meshes ~/recycle_synth_data/meshes_spec --out ~/recycle_synth_data/v2 --seed 2 --n 6000`
3. `demo.py --scenes ~/recycle_synth_data/v2 --ids 0 200 --record ~/recycle_synth_data/demos_v2`
   (demo.py는 v2의 meta.json에서 seed·메시 폴더를 읽으므로 `--scenes`만 바꾸면 된다)

## 카메라

`simulation/waffle.urdf`의 `camera_color_optical_frame`: base_footprint 기준 (0.1168, 0.0325, 0.0875) m, 수평.
640×480, fx = fy = 457.6, cx 320, cy 240 (`sim/scene.py`와 같은 14.3 mm / 20 mm 조리개). 장마다 pitch ±0.8°, roll ±0.5°, 높이 ±2 mm 흔들림(라벨 `cam`).

## 바꾸는 조건

| 조건 | 방법 | 비율 |
|---|---|---|
| 찌그러짐 | 캔: 위에서 눌림·옆 쥠·눌린 자국 / 페트: 납작·구김(비틀림)·자국 / 팩: 납작·윗부분 접힘·구김 (종류별 40개) | 물품의 35 % |
| 크기 | 높이 ±20 mm, 폭 ±10 mm (균등) | 70 % |
| 놓인 곳 | 받침대(205×205×70, 태그 21~23) 위 / 바닥 | 약 반반(받침대 있는 장면에서) |
| 누움 | 옆으로 눕힘 | 12 % |
| 물품 색 바뀜 | 캔 도색, 페트 유리 색·뚜껑 색, 팩 몸통·띠 색 | 30 % |
| 방해물 | 종이컵·머그·긴 원통·짧은 원통·작은 상자·유리병. 치수는 물품과 15~25 mm 이상 다르게, 색은 캔·페트·팩 비슷하게 또는 무작위 | 장면의 55 %에 1~3개 |
| 개수·위치·방향 | 물품 1~3개, 거리 0.3~1.4 m(가까운 쪽 많이), 좌우 ±32°, 방향 무작위 | |
| 바닥 | 무늬 7종(나무·바둑판·타일·콘크리트·카펫·고무·대리석, 색조·크기 무작위) + 단색 | |
| 조명 | 돔 120~1500, 해(방향 무작위) 75 %, 전구 35 % | |
| 맵 형태 | 뒤 벽(거리 1.3~3.5 m, ±35°) + 옆 벽(45 %) + 무작위 칸막이 0~3개(380/720 mm) | |
| 기타 | 수거함 25 %, 장애물 상자 20 % | |

## 출력 형식 (`~/recycle_synth_data/v1/`)

- `frames/NNNNNN_rgb.jpg` (JPEG 92), `_depth.png` (uint16 mm, distance_to_image_plane, 0 = 값 없음), `_mask.png` (uint8, k = `objects[k-1]`)
- `meta.json`: K, 카메라 위치, 설정
- `labels.jsonl` 한 줄 = 한 장:
  - `cam`, `floor`{kind, color, tile_m}, `light`{dome, sun, bulb …}, `walls`[…], `n_partitions`, `mean_rgb`
  - `objects`[…] 각 물체:
    - `kind`: target / distractor / stand / bin / obstacle, `cls`: can·pet·pack 또는 방해물 종류
    - 물품: `state` intact/crushed, `crush_mode`, `variant`(메시 번호), `lying`, `dh_mm`·`dw_mm`·`size_scale`, `color_shift`, `colors`
    - `placement` stand/floor(+ `stand_index`), `yaw_deg`, `pos_world`
    - `bbox2d` [x0,y0,x1,y1] (보이는 마스크), `bbox2d_proj` (가림 무시 투영), `visible_px`
    - `center_cam` [x 오른쪽, y 아래, z 앞] m (ROS 광학 좌표, 3D 상자 중심), `bbox3d_world`, `top_above_support_m`, `support_z`

## 알려진 한계

- 시뮬 깊이는 완벽하다. 실물 D435는 투명 페트에서 구멍·잡음이 생긴다 → 페트 깊이 규칙은 실물 사진으로 다시 맞춰야 한다(`baseline.py`의 '깊이 잡음' 열은 단순 가우시안 잡음만).
- 캔 인쇄 무늬·팩 글자는 없다(단색 + 색 바뀜으로 대신).
- 로봇 몸·팔은 그리지 않는다(카메라 앞만 보임).
