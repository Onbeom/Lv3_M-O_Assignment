# 찌그러진 물품 실물 촬영 명령 (12-07, `orbit_multi_v1.py` — Lv3 ORBIT-MULTI-01 승인 범위 그대로)

> **12-08 정정(Lv3 DEMO-FRONT-SMOOTH-01):** Pi `~/p3_capture_runtime_v13l/unfold_only.sh`는 이제 **정면 자세(과제용)** 펴기다. 촬영 B 펴기는 원래 도구 보관본 `unfold_only_v13m.sh`(아래 명령, 검토된 v13m) 또는 시연용 `unfold_only_capture.sh`(새 부드러운 펴기, Lv3 조건부)를 쓴다.

> 원본 명령서와 조건은 [ORBIT_MULTI_V1_COMMANDS.md](ORBIT_MULTI_V1_COMMANDS.md)다. 이 파일은 찌그러진 물품만 찍는 순서다. 옵션은 바꾸지 않았다.
> - 사용자가 "로봇 사용 가능"이라고 한 뒤 사용자가 실행한다.
> - **펴기 1회당 2회**까지 찍고, **10분 안**에 끝낸다.
> - **매 실행 뒤 바로 4번(복사→수 비교→Pi 비우기)**을 한다. Pi 전원을 끄면 사진이 지워진다.
> - 이상이 생기면: Ctrl+C → 팔을 아래에서 받친다 → 전원을 끈다 → 보고한다. 같은 명령을 다시 돌리지 않는다.

## 물품 준비
- **원래 물품은 그대로 둔다.** 같은 제품을 새로 사서 찌그러뜨린다. 콜라 250 ml 캔, 초코에몽 초코 190 ml, 포켓볼 소다 220 ml(라벨 있는 것).
- 모양마다 이름에 번호를 붙인다: `_crushed1`, `_crushed2`.
- **모양마다 휴대폰 사진 1장과 한 줄 설명**을 남긴다. 예: "캔 옆면 가운데 눌림, 높이 그대로", "팩 윗부분 접힘, 높이 −2 cm".
- 놓는 자세는 실제 놓인 대로 `standing` 또는 `lying`이라고 적는다. 찌그러져 애매하면 사진을 보고 가까운 쪽으로 정하고 설명에 적는다.
- 물품은 차체 **왼쪽 옆 약 0.60 m**에 둔다.

## 0. 처음 한 번: PC → Pi 복사 (로봇 켠 뒤, PC)
> **12-08 정정:** `lessons/13-react/orbit_multi_v1.py`는 640×360 작업(C2)으로 바뀌어 `camera_scale.py`를 부르고 Pi용 검토를 받지 않았다. 찌그러짐 촬영은 640×480 그대로이므로 **검토된 이전 판(a48a8b61)**을 복사한다.
```bash
cd ~/waffle-mpx-lyrical/artifacts/camera_c2/before_src && sha256sum orbit_multi_v1.py | cut -c1-8 && scp orbit_multi_v1.py pa23@pa23.local:~/p3_capture_runtime_v13l/ && ssh pa23@pa23.local 'sha256sum ~/p3_capture_runtime_v13l/orbit_multi_v1.py | cut -c1-8'
```
- 두 줄 모두 `a48a8b61`이어야 한다. 다르면 촬영하지 않는다.

## 1. 펴기·launch (Pi, 묶음마다 처음부터)
```bash
bash ~/p3_capture_runtime_v13l/unfold_only_v13m.sh
```
```bash
bash ~/p3_capture_runtime_v13l/start_capture_v2t.sh
```

## 2. 감시 (PC)
```bash
cd ~/waffle-mpx-lyrical/lessons/13-react && source ../../tools/lyrical_env.bash && ROS_DOMAIN_ID=23 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$HOME/.config/cyclonedds/cyclonedds_rx.xml python3 arm_watch.py
```

## 3. 촬영 (Pi) — 매번 `--dry`를 먼저 돌리고, 통과하면 `--dry`를 빼고 같은 줄을 다시 돌린다
**묶음 A (펴기 1회): 캔**

찌그러진 캔 세움 (기본 +.10 m, 거부되면 `--r-step 0.05`):
```bash
source ~/p3_capture_runtime_v13l/capture_env_v2t.bash && cd ~/p3_capture_runtime_v13l && ROS_LOG_DIR=/dev/shm/ros_log python3 orbit_multi_v1.py --item coke250_crushed1 --orientation standing --obj-radius 0.02 --hz 4 --dry
```
찌그러진 캔 눕힘:
```bash
source ~/p3_capture_runtime_v13l/capture_env_v2t.bash && cd ~/p3_capture_runtime_v13l && ROS_LOG_DIR=/dev/shm/ros_log python3 orbit_multi_v1.py --item coke250_crushed1 --orientation lying --obj-radius 0.02 --hz 4 --r-step 0.2 --dry
```

**묶음 B (펴기 1회): 종이팩**

찌그러진 초코에몽 세움:
```bash
source ~/p3_capture_runtime_v13l/capture_env_v2t.bash && cd ~/p3_capture_runtime_v13l && ROS_LOG_DIR=/dev/shm/ros_log python3 orbit_multi_v1.py --item chocoemong190_choco_crushed1 --orientation standing --obj-radius 0.02 --hz 4 --dry
```
찌그러진 초코에몽 눕힘:
```bash
source ~/p3_capture_runtime_v13l/capture_env_v2t.bash && cd ~/p3_capture_runtime_v13l && ROS_LOG_DIR=/dev/shm/ros_log python3 orbit_multi_v1.py --item chocoemong190_choco_crushed1 --orientation lying --obj-radius 0.02 --hz 4 --r-step 0.2 --dry
```

**묶음 C (펴기 1회): 페트**

찌그러진 포켓볼 소다 세움 (키가 커서 거리를 넓히지 않음):
```bash
source ~/p3_capture_runtime_v13l/capture_env_v2t.bash && cd ~/p3_capture_runtime_v13l && ROS_LOG_DIR=/dev/shm/ros_log python3 orbit_multi_v1.py --item pokeball_soda220_label_crushed1 --orientation standing --obj-radius 0.02 --hz 4 --r-step 0 --dry
```
찌그러진 포켓볼 소다 눕힘:
```bash
source ~/p3_capture_runtime_v13l/capture_env_v2t.bash && cd ~/p3_capture_runtime_v13l && ROS_LOG_DIR=/dev/shm/ros_log python3 orbit_multi_v1.py --item pokeball_soda220_label_crushed1 --orientation lying --obj-radius 0.02 --hz 4 --r-step 0.2 --dry
```

모양을 하나 더 만들 여유가 있으면, `crushed2`로 이름을 바꿔 묶음을 한 번 더 찍는다.

**`--dry`가 거부할 때:**
- "여백 밖": `--r-step`을 줄인다(.2 → .1 → .05 → 0).
- "그리퍼 영역": 물품을 약 5 cm 멀리 둔다.
- "화면 계산 보정"이 150 px를 넘으면 시작하지 않고 보고한다.

## 4. 매 실행 뒤 바로 (PC). 4-1과 4-2는 같은 터미널에서 연달아 실행한다
**4-1. 복사:**
```bash
D=~/waffle-mpx-lyrical/artifacts/orbit_multi_v1/run_$(date +%m%d_%H%M) && mkdir -p "$D" && scp -r pa23@pa23.local:/dev/shm/orbit_runs/. "$D"/ && echo "$D"
```
**4-2. 수 비교** (Pi와 PC 두 줄씩, 숫자가 같아야 함):
```bash
ssh pa23@pa23.local 'cd /dev/shm/orbit_runs && find . -type f | wc -l && cat */frames.jsonl | wc -l' && (cd "$D" && find . -type f | wc -l && cat */frames.jsonl | wc -l)
```
**4-3. 같을 때만 Pi 비우기:**
```bash
ssh pa23@pa23.local 'rm -r /dev/shm/orbit_runs/*'
```
**4-4. 팔 전류 최대값:**
```bash
python3 -c "import json,glob;p=sorted(glob.glob('$HOME/waffle-mpx-lyrical/artifacts/arm_watch/watch_*.jsonl'))[-1];L=[json.loads(x) for x in open(p)];print(p);print('팔 전류 최대 mA',[max(abs(l['ma'][i]) for l in L if l['ma'][i]==l['ma'][i]) for i in range(4)]);print('전압',sorted({l['volt'] for l in L if l['volt']})[:1] or '없음(ROS로 안 나옴)')"
```

## 5. 끝낼 때
launch를 Ctrl+C로 한 번 끈다 → 팔을 받친다 → 전원을 끈다.

알려 줄 것:
- 폴더
- 각 실행의 끝 각도·장 수, 멈췄다면 그 이유
- 펴기 횟수·시간, 전압(모르면 모른다고)
- 휴대폰 사진과 한 줄 설명

같은 날·같은 바닥에서 찍은 것은 **"추가 학습용"**이다. 다른 날이나 다른 바닥에서 찍으면 **"독립 검증용"**이다.
