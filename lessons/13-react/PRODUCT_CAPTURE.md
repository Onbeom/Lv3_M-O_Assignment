# 제품 6회 촬영 — 기록기와 자동 원주 운동을 구분

최신 사용자 선택: 미로 밖 평평한 곳, 대상 하나를 가운데 두고 로봇이 원주 주행.
고정 80cm 반경을 쓰지 않는다. 시작 시 선택 ROI의 유효 깊이와 검증된 카메라 TF로 대상을 추정하고,
그때의 거리를 유지하며 팔/손목 카메라가 안쪽을 주시한다. 세 제품×세움/누움=6회.

## 현재 사용 가능 범위

`capture_products.py`는 **카메라 기록 부품**이다. 바퀴·팔을 움직이지 않고 기존 RealSense ROS 영상만 구독한다.
원주 운동 명령은 포함하지 않는다. 로컬 코드/시험은 승인됐으며 준비 문서 공개는 turn01a2364e-18f2-7553-ba7d-25fe68af33af 승인이다. 아래 기록기 배포·실제 촬영 명령은 아직 별도 실행 검토 대상이다.
아래 명령을 실행했다고 자동으로 원주 주행하지 않는다.

현재 Pi 홈 launch/팔 스크립트는 R6 변경 전 버전으로 확인됐다. R6 TF·관절값·팔 돌출과
controller_manager 계측 절차를 확인하기 전 자동 원주 주행을 시작하지 않는다. pc_all --execute도 별개다.

## 준비할 장면

- 물품 하나만 촬영 중심에 두고 나머지 두 개는 치운다. 몬스터볼 장식은 뺀다.
- 로봇과 팔이 한 바퀴 지나갈 경로를 비운다. 특정 넓이나 시작 반경을 사용자에게 강제하지 않는다.
- 손목 카메라에 대상이 들어오도록 자세를 검증한다. ROI 선택과 깊이 유효성을 확인한다.
- 대상의 깊이가 비거나 다른 물체로 전환되면 주행을 중단한다. 시작 깊이는 광학축 Z이며 차체 원주 반경과 다르다.
- 물품을 눕힐 때는 기록/운동을 끝내고 정지한 뒤 자세를 바꾼다. 한 번 누운 원주로 바닥/윗면이 충분하지 않으면 별도 사진을 보충한다.

## 기록기 복사·명령 (검토 승인 후 사용자 실행)

PC 터미널:

```bash
cd ~/waffle-mpx-lyrical
scp lessons/13-react/capture_products.py pa23@pa23.local:~/capture_products.py
```

Pi의 **새 터미널**에서 환경만 설정한다. 이미 켜진 pi_all을 중복 실행하지 않는다.

```bash
source ~/waffle-mpx-lyrical/install/setup.bash
export ROS_DOMAIN_ID=23 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset ROS_LOCALHOST_ONLY
```

먼저 정지 상태에서 5초만 기록해 수신/디스크 부하/동기화를 확인한다.

```bash
python3 ~/capture_products.py --product can --pose standing --seconds 5 --hz 2
```

이 시험은 차·팔을 움직이지 않는다. 성공(exit 0)과 실제로 저장된 RGB/깊이를 확인한 후 본 촬영으로 진행한다.
무수신/저장 실패/초기화·spin·정리 실패는 exit 2이며 summary를 확인한다. TF/관절이 없으면 해당 프레임 metadata에 명시한다.
TF가 들어 있어도 현재 실물 R6와 정확히 맞는다는 뜻은 아니므로, 원본 사진 수집과 3D 위치 검증을 구분한다.

각 기록 회차 예시(자동 운동을 시작하는 명령이 아님):

```bash
python3 ~/capture_products.py --product can  --pose standing --seconds 60 --hz 2
python3 ~/capture_products.py --product can  --pose lying    --seconds 60 --hz 2
python3 ~/capture_products.py --product pet  --pose standing --seconds 60 --hz 2
python3 ~/capture_products.py --product pet  --pose lying    --seconds 60 --hz 2
python3 ~/capture_products.py --product pack --pose standing --seconds 60 --hz 2
python3 ~/capture_products.py --product pack --pose lying    --seconds 60 --hz 2
```

한 줄씩 실행하고 회차 사이에 정지·제품 자세를 바꾼다. 아직 자동 운동기가 없으므로 이 6줄만으로 모든 면이 촬영됐다고 판단하지 않는다.
촬영 시간은 기록 한도이며 한 바퀴 완료 판정이 아니다. 나중에 승인된 원주 운동 완료와 연결한다.

결과: `~/product_captures/<can|pet|pack>/<standing|lying>/<UTC시각-회차ID>/`.
`*_rgb.png`, `*_depth.png`, `frames.jsonl`, `session.json`, `summary.json`.
32FC1 깊이는 원본 metre NPY도 보존한다. mm PNG는 0=무효/65535mm초과, 16UC1 원본은 mm로 해석한다.
ROI/마스크가 아직 없으므로 저장 프레임은 장면 원본이다. 대상만 잘라낸 사진으로 취급하지 않는다.
동일 회차의 이웃 프레임은 같은 split_group으로 묶어 학습/시험 누출을 막는다.

## 자동 원주 제어의 후속 검증

- 초기 ROI 깊이·K·실측과 맞는 TF로 대상 odom 위치와 차체–대상 반경을 추정한다. 임의 0.8m로 대체하지 않는다.
- 팔 목표는 카메라 위치/방향·손목 하향각을 포함해 계산한다. ±90°는 직관 설명이며 실제 고정 관절값이 아니다.
- 선속도/각속도 관계가 가능한지 확인하고 작은 반경이면 선속도를 줄인다. 각속도만 잘라놓고 원이 유지된다고 하지 않는다.
- 현재와 다음 팔 자세·차체 회전을 포함한 돌출 궤적을 검사한다. scan이 팔/몸에 가려지면 안전 영역을 추정으로 채우지 않는다.
- 대상 주변 부호 있는 각도 누적과 시작 부근 복귀·거리 오차로 한 바퀴를 판정한다. 좌우 흔들림 절댓값으로 한 바퀴라 하지 않는다.
- 센서 지연/누락·깊이 이상치·대상 변경·장애물·관절 한계면 stop+이유. 실제 ROS 운동 adapter와 실물 실행은 모의/완성본 검토 후 별도 승인한다.

## 2026-12-03 원주 메시지 규약 준비 (검토 전)

`orbit_task_packets.py`는 순수 모의 패킷만 만든다. 실제 ROS publisher는 없다.
바퀴는 `/robot_task` JSON만, 팔은 `/arm_task` 상대 관절값만 사용한다.
명목 rig의 raw 목표에서 offsets를 빼 Pi의 상대값으로 바꾸고,
R6 raw 한계·새 관측0.2초 이내·교정/Pi 프로필·속도(최대0.04m/s·0.15rad/s)를 검사한다.
미검증·대상 소실·stale·한계 밖이면 정지 패킷만 반환한다. 항상execution_allowed=false다.
4순수시험 통과. 실제 wheel/arm 명령의 순서·최신 실측 TF/관절 ACK·기록기 연결은
아직 구현/검토하지 않았으므로 이 파일로 실제 자동 원주 촬영을 실행할 수 없다.
초기 대상 깊이를 유지하는 기존 원주 모델과 R6 실물 보정은 구분한다.
