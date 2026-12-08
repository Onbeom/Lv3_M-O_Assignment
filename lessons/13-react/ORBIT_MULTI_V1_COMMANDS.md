# 여러 시점 자동 촬영 v1 명령 (12-07, `orbit_multi_v1.py`)

> **12-08 정정(Lv3 DEMO-FRONT-SMOOTH-01):** Pi `~/p3_capture_runtime_v13l/unfold_only.sh`는 이제 **정면 자세(과제용)** 펴기다. 촬영 B 펴기는 원래 도구 보관본 `unfold_only_v13m.sh`(아래 명령, 검토된 v13m) 또는 시연용 `unfold_only_capture.sh`(새 부드러운 펴기, Lv3 조건부)를 쓴다.

> **⚠ 전원 끄기 전에 반드시 4번(복사)을 한다.** 사진은 Pi 메모리(/dev/shm)에만 있어 전원을 끄면 지워진다. 1회에 1~1.5 GB를 쓰므로 **실행할 때마다 바로 복사**한다.
>
> **Lv3 ORBIT-MULTI-01 조건부 승인(12-07):** 사용자가 "로봇 사용 가능"이라고 한 뒤 사용자가 실행한다.
>
> **펴진 팔 운용(0-EP·0-ES 규칙):**
> - 펴기 성공부터 끝내기까지 10분 안에 마친다. 실제 촬영 1회가 3~4분이므로 **펴기 1회당 품목 2회까지만** 찍는다.
> - 이상(경보·비활성)이 생기면: 움직이는 중이면 Ctrl+C → 팔을 아래에서 받친다 → 전원을 끈다.
> - 끝낼 때: launch를 Ctrl+C 한 번 → 팔을 받치고 전원을 끈다.
> - 다음 묶음은 다시 펴기부터(같은 unfold_only). 멈춘 경우 같은 명령을 반복하지 말고 보고한다.

물품은 바닥에 그대로 두고 **차체만** 움직인다. 두 바퀴를 돌며 세 가지를 바꾼다.
- **거리:** 시작 거리에서 바깥으로 조금씩 멀어진다(나선). 가까우면 위에서 내려다보고, 멀면 옆에서 본다.
- **화면 위치:** 물품이 화면 왼쪽·가운데·오른쪽으로 오가도록 방위를 ±8° 흔든다.
- **보는 면:** 바퀴를 돌며 모든 면·모서리를 본다.

**팔 명령은 0이다.** 카메라는 팔에 고정돼 있어 높이·기울기는 바뀌지 않는다. 팔 자세를 바꾸려면 따로 승인을 받아야 한다.

기존 원주 촬영(`orbit_simple_v2.py`)의 안전 장치는 그대로 있다.
- 띠 검사·앞 장애물 대기
- 팔 처짐·센서 끊김 정지
- 대상 다시 재기
- Ctrl+C
- /dev/shm 저장

달라진 것:
- **띠 검사 끄기(--no-ring-check)를 없앴다.**
- **속도 상한:** 전진 .04 m/s, 회전 .15 rad/s.
- **시작 전 검사:** 시작 때 본 실제 화면 위치로 계산을 보정한 뒤, 끝 거리에서도 물품이 화면 안에 있고 그리퍼 뒤로 숨지 않는지 확인한다. 아니면 시작하지 않는다.

## 0. 처음 한 번: PC → Pi 복사 (로봇 켠 뒤)
> **12-08 정정(Lv3 CAMERA-640x360-01):** lessons의 `orbit_multi_v1.py`는 C2로 바뀌어 `camera_scale.py`를 부르고 Pi용 검토가 없다. 640×480 촬영에는 검토된 판 `artifacts/camera_c2/before_src/orbit_multi_v1.py`(a48a8b61)을 복사하고 Pi SHA를 대조한다(`CRUSHED_CAPTURE_COMMANDS.md` 0단계와 같은 명령). 아래 줄을 그대로 쓰지 않는다.
```bash
scp ~/waffle-mpx-lyrical/lessons/13-react/orbit_multi_v1.py pa23@pa23.local:~/p3_capture_runtime_v13l/
```

## 1. Pi (기존과 같음)
```bash
bash ~/p3_capture_runtime_v13l/unfold_only_v13m.sh
```
```bash
bash ~/p3_capture_runtime_v13l/start_capture_v2t.sh
```

## 2. PC 감시 (기존과 같음)
```bash
cd ~/waffle-mpx-lyrical/lessons/13-react && source ../../tools/lyrical_env.bash && ROS_DOMAIN_ID=23 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$HOME/.config/cyclonedds/cyclonedds_rx.xml python3 arm_watch.py
```

## 3. 촬영 (Pi). 매번 `--dry`를 먼저 돌린다
- 물품을 차체 **왼쪽 옆 약 0.60 m**에 둔다. 0.58 m보다 가까우면 물품 바닥이 그리퍼 뒤로 가서 시작하지 않는다.
- 아래 줄 끝의 `--dry`를 빼면 실제로 촬영한다.

**세운 초코에몽·콜라** (끝 거리 +0.10 m, 기본값. 콜라가 거부되면 `--r-step 0.05`):
```bash
source ~/p3_capture_runtime_v13l/capture_env_v2t.bash && cd ~/p3_capture_runtime_v13l && ROS_LOG_DIR=/dev/shm/ros_log python3 orbit_multi_v1.py --item coke250 --orientation standing --obj-radius 0.02 --hz 4 --dry
```
**눕힌 물품** (낮아서 더 멀리까지 화면에 들어옴: +0.20 m):
```bash
source ~/p3_capture_runtime_v13l/capture_env_v2t.bash && cd ~/p3_capture_runtime_v13l && ROS_LOG_DIR=/dev/shm/ros_log python3 orbit_multi_v1.py --item coke250 --orientation lying --obj-radius 0.02 --hz 4 --r-step 0.2 --dry
```
**포켓볼 소다 세움(17 cm, 키가 커서 거리를 넓힐 수 없음 → 화면 위치만 흔듦):**
```bash
source ~/p3_capture_runtime_v13l/capture_env_v2t.bash && cd ~/p3_capture_runtime_v13l && ROS_LOG_DIR=/dev/shm/ros_log python3 orbit_multi_v1.py --item pokeball_soda220_label --orientation standing --obj-radius 0.02 --hz 4 --r-step 0 --dry
```
**찌그러진 물품:** `--item`에 모양 번호를 붙인다. 예: `coke250_crushed1`, `chocoemong190_choco_crushed1`, `pokeball_soda220_label_crushed1`.
- 자세는 실제 놓인 대로 `standing` 또는 `lying`이라고 적는다.
- **모양마다 휴대폰 사진 1장과 한 줄 설명**(예: "캔 옆면 가운데 눌림, 높이 그대로")을 남긴다.

**`--dry`가 거부하면:**
- "여백 밖"이 나오면 `--r-step`을 줄인다.
- "그리퍼 영역"이 나오면 물품을 약 5 cm 멀리 둔다.
- `--dry` 출력에 "화면 계산 보정 (…) px"가 나오는지 본다. 150 px를 넘으면 TF 이상으로 보고 시작하지 않는다.

**품목별로 넓힐 수 있는 거리** (시작 .60 m 기준, 12-07 실물 사진으로 보정한 계산):
- 눕힘 +.20
- 초코에몽 세움 +.10
- 콜라 세움 +.05~.10
- 포켓볼 세움 0

**한 번에 걸리는 시간:** 약 3~4분, 약 600~900장(메모리 약 1~1.5 GB). 끝나면 바로 4번으로 복사한다. 펴기 1회당 2회까지만 찍는다.

## 4. 복사 → 확인 → Pi 비우기 (PC, 원주 자료와 다른 폴더, 매 실행 뒤 바로)
**4-1. 복사** (4-1·4-2는 같은 PC 터미널에서 연달아 실행 — 4-2가 4-1의 $D를 씀):
```bash
D=~/waffle-mpx-lyrical/artifacts/orbit_multi_v1/run_$(date +%m%d_%H%M) && mkdir -p "$D" && scp -r pa23@pa23.local:/dev/shm/orbit_runs/. "$D"/ && echo "$D"
```
**4-2. 확인:** Pi와 PC의 파일 수와 frames.jsonl 줄 수를 비교한다. 두 줄의 숫자가 같아야 한다.
```bash
ssh pa23@pa23.local 'cd /dev/shm/orbit_runs && find . -type f | wc -l && cat */frames.jsonl | wc -l' && (cd "$D" && find . -type f | wc -l && cat */frames.jsonl | wc -l)
```
**4-3. 같을 때만 Pi 비우기:**
```bash
ssh pa23@pa23.local 'rm -r /dev/shm/orbit_runs/*'
```

**4-4. 전류 기록 확인(PC):** 실행마다 팔 전류 최대값을 본다.
```bash
python3 -c "import json,glob;p=sorted(glob.glob('$HOME/waffle-mpx-lyrical/artifacts/arm_watch/watch_*.jsonl'))[-1];L=[json.loads(x) for x in open(p)];print(p);print('팔 전류 최대 mA',[max(abs(l['ma'][i]) for l in L if l['ma'][i]==l['ma'][i]) for i in range(4)]);print('전압',sorted({l['volt'] for l in L if l['volt']})[:1] or '없음(ROS로 안 나옴)')"
```
- 전압은 /dynamic_joint_states에 있을 때만 남는다. 12-07에는 나오지 않았다.
- 펴기 전에 배터리 상태를 확인하고, 지난 정상값(약 12.3 V)보다 뚜렷이 낮아 보이면 충전한 뒤 진행한다.

## 권장 순서 (같은 바닥)
1. 찌그러진 캔·종이팩·페트 각 1개를 세움·눕힘으로 찍는다. 모양을 바꿔 한 번 더 찍을 수 있으면 `_crushed2`로 찍는다.
2. 여유가 되면 찌그러지지 않은 10라벨도 이 방식으로 한 번씩 더 찍는다.
   - 다른 날이나 다른 바닥에서 찍은 것만 **"독립 검증용"**으로 표시한다.
   - 같은 날·같은 바닥이면 **"추가 학습용"**으로 표시한다.
3. 콜라 세움에서 `--dry`가 거부하면 `--r-step 0.05` → `0` 순서로 줄인다. 물품을 더 멀리 두지는 않는다.
4. 투명 페트는 바닥 오차가 59 px로 크다. `--dry` 거부가 반복되면 그대로 보고한다.

## 한계
- 거리 변화 폭이 작다. 팔이 고정이라 멀어지면 세운 물품의 윗부분이 화면 위로 나간다. 그래서 세움은 0~+10 cm만 넓힌다.
  - 화면 계산은 TF 기울기 때문에 실제보다 약 33~53 px 위로 나온다. 시작 때 본 위치로 보정하면 남는 오차는 윗면 최대 32 px, 바닥 최대 37 px다(투명 페트는 59 px).
- 카메라 높이·기울기를 바꾸려면 팔 자세를 바꿔야 한다. 이 스크립트에는 넣지 않았다(팔 낙하 이력, 따로 승인 필요).
- 시험은 PC 모의로만 했다(순수 11, ROS 모의). 실물에서는 아직 돌려 보지 않았다. **Lv3 판정 뒤에 실물로 찍는다.**
