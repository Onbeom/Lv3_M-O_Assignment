# 실물 Waffle: 깊이+IK 교사 → 시연 수집 → VLA 학습·실행

이 폴더에 로컬로 추가한 파일들의 사용 안내입니다(업스트림 저장소에는 없는 파일).

## 구조

```
PC (GPU)                                         Raspberry Pi (pa23)
──────────────────────────────                   ─────────────────────────────────────────
vla_parallel.py  : gemma4 VLM 계획기               bringup (ros2_control, D435, LiDAR)
  └ /robot_task (바퀴 연속/정량)  ──────────────▶  pi_exec_cont.py : /robot_task → /cmd_vel (Pi 시계, 라이다 안전정지)
  └ /pick_task (pick/place 기술)  ──────────────▶  pi_pick_ik.py   : 색+정렬깊이+TF → IK 집기/놓기, 시각 추종 접근,
                                                                    record:=true 이면 시연 기록(~/pick_demos)
                                                  pi_arm_exec.py  : /arm_task → 팔·그리퍼 궤적, 영점(_offsets)·자세 저장
                                                  pi_cam_relay.py : 컬러 영상 → JPEG 5 Hz(/camera/color/jpeg). Wi-Fi로는 원본이 거의 안 옴
vla_run.py       : 학습한 VLA로 직접 제어
  └ /robot_task twist + 팔/그리퍼 관절 목표 ─────▶  (위 노드들 / 컨트롤러)
vla_offline_eval.py : 로봇 없이 시연으로 VLA 평가·비교
arm_ik.py        : OpenMANIPULATOR-X 해석적 IK/FK (Pi에도 복사)
opencr_fw/       : usb_to_dxl 펌웨어 + dxl_check.py (모터 EEPROM 진단/수정)
```

## 환경

- Pi 창마다: `source ~/waffle-mpx-lyrical/install/setup.bash && export ROS_DOMAIN_ID=23 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_STATIC_PEERS=<PC IP> && unset ROS_LOCALHOST_ONLY`
- PC 창마다: `source ~/waffle-mpx-lyrical/tools/lyrical_env.bash && export ROS_DOMAIN_ID=23 ROS_STATIC_PEERS=$(getent hosts pa23.local | awk '{print $1}')` (Pi IP가 자주 바뀌므로 이름으로 조회)
- PC 학습/VLA 실행 파이썬: `PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages" HF_HUB_OFFLINE=1 ~/IsaacLab/.venv/bin/python …`
- Pi 쪽 로컬 설정: `hardware_controller_manager.yaml`에 `enforce_command_limits: false`, xacro 관절 프로파일 vel 38 / acc 8, `~/arm_poses.json`(정면 joint1, joint2~4 영점, 저장 자세).

## 집기 기술 (`/pick_task`)

| 명령 | 동작 |
|---|---|
| `{"action":"detect","color":"red"}` | 3D 위치만 측정 |
| `{"action":"pick","color":"red"}` | 찾기 → 시각 추종 접근(0.10 m/s, 화면 가운데 유지) → 재측정 → 마지막 odom 접근 → IK 집기·들기 |
| `{"action":"approach","color":"red"}` | 집기와 같은 다가가기(회전→화면 가운데 추종→재측정→odom 마지막 접근)만 하고 멈춤 → `approached`(grasp=link1 기준 집을 점, top, floor, height). VLA 집기 전용 실행의 앞단 |
| `{"action":"hover","color":"red"}` | 집기와 같게 가서 윗면 3 cm 위 정지(보정 확인) |
| `{"action":"place"}` / `{"action":"place","height":0.06}` | 앞에 내려놓기(물체 바닥이 5 mm 위) → 팔 접기 |
| `{"action":"move","value":-0.4}` | 팔 접고 odom으로 ±m 이동 |
| `{"action":"cycle","color":"red","n":30,"back":[0.2,0.6],"turn":15}` | 집기(기록)→놓기→무작위 후진·회전 반복 |
| `{"action":"stop"}` | 즉시 중단 |
| `{"action":"snap","label":"can","note":"정면 40cm"}` | 분류기 개발용 장면 저장(`~/obj_snaps/<label>/`: RGB, 정렬 깊이 mm, 카메라 내부값·TF·관절) |

보정 파라미터: `yaw_offset_deg`, `grasp_dx`, `grasp_dy`, `servo_depth`, `approach_link1_x` 등(`--ros-args -p`).

## 시연 → 학습 → 실행

1. Pi: `python3 ~/pi_pick_ik.py --ros-args -p record:=true` 후 `cycle`.
2. PC: `rsync -a pa23@pa23.local:~/pick_demos/ok/ ~/pick_demos_real/`
3. 오프라인 비교(선택): `… vla_offline_eval.py ~/pick_demos_real ~/pick_runs/offline`
4. 학습: `cd ~/waffle-mpx-lyrical/learning && … policy.py ~/pick_demos_real ~/pick_runs/<이름>.pt --kind vla --epochs 50`
5. 실행: `cd ~/waffle-mpx-lyrical/lessons/13-react && … vla_run.py ~/pick_runs/<이름>.pt "Pick up the red block."` (예측만) → `--execute`

### 권장: Δ(변화량) 목표 모델

오프라인 5겹 교차검증(시연 19개, 학습에 안 쓴 시연으로 채점) 결과, 관절·그리퍼를 '현재 자세에서 얼마나 움직일지'로 예측하는 쪽이 가장 좋았습니다.

| 설정 | 평균 오차 | j2 / j3 | 그리퍼 | 너무 일찍 닫음 |
|---|---|---|---|---|
| A policy.py 기본(절대 목표) | 0.122 | 17.2° / 13.9° | 2.8 mm | 8/19 |
| C 부드러운 정답 + 기댓값 출력 | 0.117 | 15.5° / 13.3° | 2.8 mm | 3/19 |
| **I C + Δ 목표** | **0.097** | **12.3° / 11.2°** | **2.2 mm** | **2/19** |
| (참고) 이전 행동 입력 — 실제 조건(자기 출력 되먹임) | 0.157 | 18.3° / 15.9° | 4.5 mm | 6/19 |

이전 행동을 입력으로 주면 교사 정답을 넣을 땐 좋아 보이지만(0.045) 실제 조건에선 직전 행동을 베끼다 단계 전환을 놓쳐 오히려 나빠집니다(copycat). 쓰지 않습니다.

```bash
# 새 시연을 추가했으면 특징 캐시부터 다시
… vla_offline_eval.py ~/pick_demos_real ~/pick_runs/offline
… vla_delta.py ~/pick_runs/offline/features.npz ~/pick_runs/real-pick-vla-delta.pt
… vla_run.py ~/pick_runs/real-pick-vla-delta.pt "Pick up the red block."   # 체크포인트 종류 자동 인식
```

시연 형식은 `learning/policy.py`와 같습니다: `episode.json`(지시문) + `frames.jsonl`(5 Hz, state/action = [전진, 회전, joint1~4 모터값, 그리퍼]) + JPG.

## 알려진 하드웨어 주의

- joint1·2 모터가 속도 모드였던 문제 → `dxl_check.py --fix 11 12`로 위치 모드 복구함.
- joint1 정면 약 0.76 rad, joint3 영점 약 0.70 rad 어긋남 → `set_front`/`set_zero`로 보정.
- 배터리가 떨어지거나 팔을 뻗은 채 오래 두면 OpenCR 통신이 끊겨 컨트롤러가 꺼지고 팔이 떨어짐(bringup 재시작 필요).
- Pi는 재부팅마다 시계가 틀어짐 → `ssh -t pa23@pa23.local "sudo date -s '$(date '+%Y-%m-%d %H:%M:%S')'"`.

## 계층형 에이전트: gemma4 계획 + VLA 실행 (`vla_agent.py`)

```
"빨간 블록을 집어서 왼쪽으로 90도 돌아서 내려놔"
  └ gemma4:e4b (PC) : 카메라 영상·그리퍼 상태·지난 결과를 보고 전체 단계를 한 번에 계획
       vla "Pick up the red block." → turn +90 → place → done
  └ vla   : 학습한 VLA(SmolVLM2 + Δ 출력층, PC GPU)가 바퀴·팔을 직접 제어. 그리퍼 '닫기'가 2.5 s 유지되면 끝(picked/missed)
  └ place / move : Pi pi_pick_ik.py 기술(`/pick_task`), turn : `/robot_task`(then stop), open/home : `/arm_task`
  └ 실패(missed·timeout·error)면 지금까지 결과를 넣어 다시 계획(최대 3회), 연결 문제(no_sensor·no_response)면 멈춤
```

- gemma가 만든 VLA 문장은 학습한 형태(`Pick up the <색> block.`)로 강제로 맞춤.
- 잡은 게 없으면 place는 건너뜀.
- GPU: gemma4 + SmolVLM 동시 6.4 GB / 8 GB, VLA 1회 26 ms(동시 47 ms, 최대 69 ms), gemma 계획 0.4~1 s.
- 로봇 없이 계획만 시험: `python3 vla_agent.py --dry-run <사진.jpg> --goal "…"` (시스템 파이썬, ROS 불필요)

```bash
# 그림자(계획 + VLA 예측만, 안 움직임) → 실제 실행
… vla_agent.py ~/pick_runs/real-pick-vla-delta.pt
… vla_agent.py ~/pick_runs/real-pick-vla-delta.pt --execute
```
대화형: 새 지시 = 즉시 중단 후 재계획, `정지` = 바퀴·기술 정지, `q` = 종료.

## 카메라로 결과 확인 (2026-11-30)

카메라가 정면 하나뿐이고 집는 순간 물체는 사각지대에 있으므로, 확인을 위한 '보여 주기' 동작을 넣었습니다(`verify:=true` 기본).

- **잡기 확인** (`verify_grasp`): 10 cm 후진해 공간 확보 → 그리퍼를 카메라 앞(link1 약 0.37 m, 그리퍼 거의 수평)에 들어 보임 →
  TF로 그리퍼 위치를 화면 좌표로 투영 → 그 주변 원(약 4.5 cm) 안 대상 색 비율 ≥ 0.08 이고 그리퍼가 덜 닫혀 있으면 `grasp_verified`.
  확인 사진 `~/grasp_check.jpg`(초록 원 = 확인, 빨강 = 실패). 확인 중엔 시연 기록을 멈추고, 확인돼야 성공 시연으로 저장.
- **놓기 확인** (`verify_place`): 놓고 팔 접은 뒤 20 cm 후진 → 다시 찾기 → 놓은 자리(odom)에서 7 cm 이내이고 높이가 1.5 cm 이상
  줄지 않았으면 `place_ok`, 아니면 `place_bad`(벗어남/쓰러짐/못 찾음).
- 모의 시험: 실제 잡음 → 비율 0.19 `grasp_verified`, 잡은 척(그리퍼 값만 덜 닫힘) → 0.0 `grasp_unverified`, 놓기 → 1 mm `place_ok`.
- 에이전트: VLA가 `picked`를 내면 `verify_grasp`를 불러 `picked(verified)`/`missed(...)`, place는 `placed(verified)`/`place_bad`까지 기다림.

## Pi 한 번에 켜기 (`pi_all.launch.py`)

```bash
# [12-08 주의] lessons/pi_pick_ik.py는 640×360 C2로 바뀌어 camera_scale.py를 부르고 Pi용 검토가 없다.
# 실물에는 검토된 릴리스 묶음(v13o/v13l)의 pi_pick_ik를 쓰고, 이 줄로 lessons 판을 복사하지 않는다.
# PC → Pi 복사(처음 또는 코드가 바뀌었을 때)
scp ~/waffle-mpx-lyrical/lessons/13-react/{pi_all.launch.py,pi_exec_cont.py,pi_arm_exec.py,pi_pick_ik.py,pi_cam_relay.py,arm_ik.py} pa23@pa23.local:~/
# Pi 창 하나에서 (env 설정 후)
ros2 launch ~/pi_all.launch.py                 # bringup + 바퀴·팔·집기·카메라 중계
ros2 launch ~/pi_all.launch.py record:=true    # 시연 기록 모드
ros2 launch ~/pi_all.launch.py cam_width:=240  # 영상이 PC에 안 오면 더 작게
```
노드는 bringup 12초 뒤에 켜짐(`delay:=`). 한 창에 로그가 섞이므로 문제를 볼 때만 따로 켜기.

## 카메라 해상도와 VLA 정확도

Wi-Fi로 PC에 보내는 영상만 줄임(시연 기록은 Pi 안에서 640×480 원본). 장당 크기: 640 49 KB(UDP 조각 약 37개) / 480 24 KB / 320 13 KB(약 10개) / 240 8 KB.
640으로 학습한 Δ 모델에 작은 영상을 넣었을 때 교차검증 평균 오차: 640 → 0.098, **320 → 0.098**, 240 → 0.102. 재학습 불필요.

## 요청 기록(request_id)·응답속도·LLM 설명

- `vla_run.py`, `vla_agent.py`는 지시 하나마다 `~/robot_requests/<request_id>.json`을 남깁니다(요약은 `index.jsonl`).
  - 지시, 환경(real/offline), 입력 출처(live_model/test_input), 단계별 결과·걸린 시간, 오류, 로그 끝부분, LLM 설명.
  - Pi로 보내는 `/pick_task`에 `request_id`를 넣고, `pi_pick_ik`가 `/pick_status`에 되돌려 줍니다(Pi에 새 `pi_pick_ik.py` 복사 필요).
- 응답속도(`vla` 단계): 추론 지연, 한 주기 처리 시간, 영상 나이(PC 도착 후 경과), 바퀴 명령→odom 움직임 지연, 시작 준비 시간, 첫 행동까지 시간. 기술 단계는 Pi 첫 응답 시간(`pi_ack_s`), 계획 단계는 LLM 시간(`llm_s`).
- 실패·중단(사용자 정지 제외)이면 gemma4가 "무슨 일 / 원인 / 할 일"을 한국어로 설명합니다. 이 로봇에서 확인된 문제 표(`explain.py`의 `KNOWN`)를 먼저 대조해 근거로 줍니다. 끄기: `--no-explain`.

```bash
python3 request_log.py                 # 최근 10건
python3 request_log.py latest          # 가장 최근 기록 전체
python3 explain.py                     # 가장 최근 기록 설명(기록에도 저장)
python3 explain.py --text "There is no status packet!"
ros2 launch ~/pi_all.launch.py 2>&1 | tail -80 | python3 explain.py -   # 아무 로그나
```

### 잡기 확인 판정 (`verify_grasp`, 2026-11-30 개정)
실물 확인: 카메라(link1 기준 약 x 0.22, 높이 0, 정면 수평)가 그리퍼 뒤·아래에 있어, 보여 주기 자세에서 그리퍼 몸통이 블록을 가림(손 쪽 빨간 픽셀 0). 팔이 닿는 범위(앞 0.38 m 이내)로는 블록을 카메라 앞에 보이게 들 수 없음.
→ 주 판정 = 그리퍼가 덜 닫힘(물고 있음) + 원래 자리에서 사라짐(깊이로 3D 확인). 손 사진(손끝 6 cm 안 픽셀)은 보조.

| 원래 자리 | 그리퍼 | case | 결과 / cycle 동작 |
|---|---|---|---|
| 남아 있음 | — | `missed_in_place` (손에도 보이면 `ambiguous`) | 실패 → 후진·회전 없이 바로 다시 잡기 |
| 없음 | 끝까지 닫힘(빈손) | `missed_moved` / 자리 안 보이면 `missed` | 실패 → 다음 회에 다시 찾기 |
| 없음(보임) 또는 손에 보임 | 덜 닫힘 | `held` | `grasp_verified` → 놓기 |
| 안 보임, 손에도 안 보임 | 덜 닫힘 | `unverified` | 실패로 기록 |

`~/grasp_check.jpg`: 원(그리퍼, 초록=손에 있음) + 사각형(원래 자리, 노랑=남아 있음) + 판정 글자. 파라미터 `verify_hand_px`, `verify_floor_px`(기본 150).

## 채택 구성: VLA 다가가기 + IK 집기·놓기 (2026-11-30)
교안 튜터와 같은 역할 분담. 차체 카메라가 로봇 바로 앞(집는 자리)을 못 보므로, 영상이 실제로 쓸모 있는 '다가가기'를 VLA가 맡고, 집기·놓기 팔 동작은 IK 교사가 맡는다. VLA의 그리퍼 열림 예측은 집기 전 벌림 양으로 사용(0.012~0.019 m로 제한, 튜터와 같은 방식).

```bash
~/IsaacLab/.venv/bin/python vla_run.py ~/pick_runs/real-pick-vla-delta-51.pt "Pick up the red block." --execute --grasp ik --place
```
1. `run_vla_approach`: VLA 바퀴 출력으로 접근(팔은 home 고정), 1초 이상 전진한 뒤 1.5초 멈추면 도착. 제자리 회전 6초 넘으면 lost.
2. Pi `pick`(`open_width`=VLA 예측): 교사가 다시 재서 남은 거리 접근 → IK 집기 → 잡기 확인(그리퍼+원래 자리).
3. `--place`: Pi `place`(집을 때 손목 각 유지) → 물러나 재탐지로 놓기 확인.
기록 파일 단계: vla_approach → ik_pick → ik_place.

## 회차 평가 로그 (`stage_eval.py`)
`vla_run.py`가 요청 기록에 Pi 교사의 단계별 상태(`pi_status`: 인식 높이·크기, 그리퍼 벌림, IK 오차, 잡기 판정, 놓기 확인)를 함께 저장한다(2026-11-30 17시 이후 실행분).
`python3 stage_eval.py`(최근 회차 표), `python3 stage_eval.py <request_id>`, `python3 stage_eval.py --all`(단계별 성공률·처음 실패 단계 집계), `--md 파일`(마크다운 저장).
단계: 1 인식 → 2 판정 → 3 접근 → 4 집기 계획(벌림 mm·집을 점·손목 각·IK 오차) → 5 집기 결과(case) → 6 이동 자세 → 7 다음 목적지 → 8 놓기(자리 차·높이 변화). 기준값은 파일 맨 위 `CRIT`.
