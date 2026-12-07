> 최신 로컬 수정(2026-12-02): R1~R3 규약·시험은 PC_SAFETY_FIX.md. 38개 회귀 통과, 로컬 수정 승인·실물 통합 검증 보류. 아래 본문은 이전 설계/과거 실측을 포함한다. 실제 Pi는 구형 스크립트로 확인됐으며 새 프로토콜 배포가 필요하다.

> 최신 상태(2026-12-03): R1~R3 로컬 수정은 승인됐고 회귀38개가 통과했다.
> 실제 실행의 확인 기본값은 always이며 명사만으로 동작을 시작하지 않는다.
> 아래 초기 설계 설명보다 PC_SAFETY_FIX.md·STATUS0-W와 현재 코드가 우선한다.
> 구형 Pi/프로필·R6 자세/TF·실제 음성·동시부하 검증은 남아 있으므로 지금 실물 --execute를 안내하지 않는다.
> 새 제품의 geometry/carry/mission 모듈은 순수 fixture이며 이 실행기에 아직 연결되지 않았다.


# PC 통합 실행기 `pc_all.py` (2026-12-02, Codex 1차 반려 → 수정, 재검토 대기)

> 1차 반려 내용과 수정은 저장소 루트 `ToClaude.md`(결과)·`ToCodex.md` 맨 위(재검토 요청)를 볼 것. 아래 본문에서 바뀐 점: 확인 대답은 전체가 일치해야 함, `--execute`일 때 확인 기본값 always, 속도 상한 0.08/0.20, 발화 세대 무효화, 새 지시 때 Pi 기술 abort 뒤 시작, 시험 13개.

Pi의 `ros2 launch ~/pi_all.launch.py`에 대응하는 PC 쪽 진입점입니다. 명령 하나로 Ollama gemma 확인·적재, VLA 로드, 음성 브리지 실행까지 한 뒤 말로 명령을 받습니다.

## 시작과 종료

```bash
cd ~/waffle-mpx-lyrical/lessons/13-react && source ../../tools/lyrical_env.bash && export ROS_DOMAIN_ID=23
PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages" HF_HUB_OFFLINE=1 ~/IsaacLab/.venv/bin/python pc_all.py ~/pick_runs/real-pick-vla-delta.pt
```

- 기본은 **그림자 모드**입니다. VLA는 예측만 하고 Pi 기술은 보내지 않습니다. 실제로 움직이려면 `--execute`를 붙입니다.
- 로봇 없이 음성과 LLM만 시험: `python3 pc_all.py --no-robot --dry-image <사진.jpg>`. 계획은 그 사진으로 세우고, 단계 결과는 가상 성공으로 처리합니다.
- 종료: **Ctrl+C**, 또는 말로 "로봇아, 프로그램 종료". 종료 순서는 ① 로봇 작업 취소, ② 바퀴 정지와 `/pick_task` stop, ③ 브리지에 quit을 보내고 stdin 닫기(5 s 안에 안 끝나면 SIGTERM, 그다음 SIGKILL), ④ ROS 정리입니다. **Ollama와 다른 프로그램은 끄지 않습니다.**
- 기록: `~/robot_requests/pc_all/pc_all-*.log`(실행기), `voice_bridge-*.stderr.log`(브리지 stderr 전체), 작업마다 `~/robot_requests/` request_id.

## 프로세스와 장치 배치

| 구성 | 프로세스 | 장치 | 설정 |
|---|---|---|---|
| 마이크·VAD·STT·TTS | `voice_bridge.py`(ai-style-mixer `.venv`, 별도 프로세스) | CPU | `--wake 로봇 --listen enrolled --stt-device cpu --stt-model small --stt-compute-type int8 --follow-up 30` |
| gemma4:e4b(계획·분기·대화) | 이미 떠 있는 Ollama(실행기가 띄우거나 끄지 않음) | GPU | 모든 호출에 `num_ctx 4096`, `keep_alive 10m`, temperature 0.2. 시작 때 `/api/ps`로 GPU 적재율을 보여 주고 99% 미만이면 경고 |
| VLA(SmolVLM2 + Δ 출력층) | pc_all 안(IsaacLab venv) | GPU | `--device cuda`, torch 메모리 표시 |

두 Python 환경은 합치지 않았습니다. 브리지와는 stdin/stdout JSON Lines로만 연결합니다. stdout은 메시지만 읽고, stderr는 따로 스레드를 두어 계속 파일에 씁니다(5000줄 × 200자를 넣은 모의 시험에서도 막히지 않음).

**같은 gemma를 중복 관리하지 않습니다.** 계획·분기·대화가 모두 `vla_agent.LLM` 설정 하나를 씁니다. 챗봇 앱을 같이 쓴다면 `.env`에 `PERSONA_LLM_NUM_CTX=4096`을 두어 값을 맞춥니다. 값이 다르면 Ollama가 모델을 다시 올립니다.

## 대화 재사용 범위와 로봇 명령 분기 정책

- **마이크와 STT는 브리지 하나만 씁니다.** `voice_agent.py`는 같이 실행하지 않습니다. 둘 다 켜면 마이크·STT·에코 제거가 겹칩니다.
- **재사용 범위:** 브리지의 듣기·호출어·정지어·말하기·needs_confirm·등록 목소리(`--listen enrolled`)는 그대로 씁니다. 챗봇의 캐릭터 DB·대화 기억·웹 검색(`ChatService`)은 이번 버전에서 쓰지 않습니다. 쓰려면 ai-style-mixer venv에서 도는 보조 프로세스가 필요하고, 사용자 DB에 대화 기록이 쌓입니다. 일반 대화는 같은 gemma에 짧은 로봇 말동무 프롬프트를 주고, 최근 6턴만 메모리에 들고 답합니다.
- **분기 순서**(utterance 하나마다, 브리지 읽기 스레드와 분리된 스레드에서 처리):
  1. 정지어는 브리지가 먼저 `stop`으로 보내므로 여기까지 오지 않습니다(아래 '정지').
  2. "프로그램 종료"면 종료합니다.
  3. 확인을 기다리는 명령이 있으면: 긍정(네·응·해 줘…)은 실행, 부정(아니·취소…)은 버림, 다른 말은 새 지시로 다시 판단합니다. 30 s가 지나면 확인은 없어집니다.
  4. 상태 질문(뭐 하고 있어·몇 개·끝났어…)은 현재 작업 상태로 바로 답합니다(LLM 없음).
  5. 로봇 동작 낱말(집어·넣어·앞으로·돌아·캔·페트…)이 있으면 로봇 명령입니다(LLM 없음, 빠르고 결과가 일정함).
  6. 그 밖은 gemma 한 번 호출(JSON 스키마 `intent robot|chat, goal, reply`)로 가릅니다. 대화면 그 reply를 읽습니다.
- **확인 정책:** `--confirm auto`(기본)는 브리지 `needs_confirm`이 true인 로봇 명령만 "…라고 들었어요. 할까요?"로 묻고, 대답을 들으려고 `listen`을 켭니다. 대화는 묻지 않습니다. `always`는 모든 로봇 명령을 확인하고, `never`는 확인하지 않습니다.
- **새 지시가 오면 이전 작업은 바로 취소합니다**(끼어들기 유지).
- 안내 문장에는 정지어(멈춰·정지·그만…)를 넣지 않습니다. 로봇 자신의 TTS를 정지어로 잘못 듣는 문제(R032 한계)를 피하려는 것입니다. 정지 뒤 안내는 "작업을 취소했어요"입니다.

## 정지

- 브리지 `stop` → 읽기 스레드 안에서 바로 처리합니다. LLM·계획 완료·작업 스레드 join을 기다리지 않습니다. 순서는 `pub_lock` 잡기 → 현재 작업 `cancelled=True`와 `stop` Event 설정, 확인 대기 지우기 → 원본 io로 `stop_base()`(twist 0 + stop)와 `/pick_task {"action":"stop"}`입니다.
- **늦은 명령 차단:** 작업마다 `GuardedIO`로 RobotIO를 감쌉니다. 발행(send_json·twist·joints)과 취소가 같은 `pub_lock`을 쓰므로, 취소 시점에 진행 중이던 발행은 끝나고 그 뒤 그 작업의 발행은 모두 버려집니다(정지 명령만 통과). 버린 것은 로그 `[차단]`과 요약에 남습니다. LLM이 생각(계획) 중이어도 정지는 따로 처리되고, 나중에 계획이 돌아와도 그 작업은 명령을 낼 수 없습니다.
- thinking 중 정지: thinking은 LLM 호출이 길어질 뿐이고 정지 경로는 LLM과 상관없어서 같게 동작합니다.

## thinking (`--think`, `--chat-think`: off·on·low·medium·high)

- `vla_agent.py`의 `think: False`는 **추론을 안 한다는 뜻이 아닙니다.** gemma는 매번 계획을 추론해 JSON을 냅니다. 별도의 생각 토큰(thinking 출력)을 먼저 쓰지 않을 뿐입니다. 이제 `vla_agent.LLM['think']`로 명시적으로 정하고, 호출마다 지연·출력 토큰·생각 글자 수를 request 기록(`llm`)에 남깁니다.
- 실측(2026-12-02, 합성 장면 사진 1장, 지시 3개, `pc_all.py --bench-think off,on --dry-image …`):

| think | 지연 | 출력 토큰 | 계획 결과 |
|---|---|---|---|
| off | 1.0~1.3 s | 80~104 | 3개 모두 지시와 맞음. 단 '캔 찾아서 집고 20 cm 물러나'에 done이 빠짐(단계는 다 실행되므로 결과는 all_steps_done) |
| on | 3.6~5.5 s | 435~582(생각 0.9~1.7천 자) | 3개 모두 맞고 done 포함. 그런데 캔 지시의 vla 문장을 'green object'로 바꿈(vla_text가 색만 뽑아 green 블록 문장이 됨 → 오히려 나빠질 수 있음) |

- 지연 차이(약 4배)는 확실합니다. **과제 결과 차이는 이 3개로는 판단할 수 없습니다**(실물 과제로 확인하지 않음). 기본값은 off로 두고, 복잡한 여러 단계 지시에서 off가 틀리는 사례가 쌓이면 그때 `--think low`부터 비교합니다.

## 시험

- 모의(네트워크·마이크·GPU·ROS 없음): `python3 -m unittest test_pc_all -v`, 7개 통과(약 30 s). `voice_bridge_mock.py`가 같은 JSON Lines 규약을 흉내 냅니다.
  1. 브리지 인자(CPU·small·int8·follow-up 30·enrolled) 전달, 일반 대화(LLM 분기), needs_confirm 확인 후 "네" → 실행·"아니" → 안 함, 상태 질문, 말로 종료, stderr 대량 출력.
  2. 계획(LLM 2 s) 중 정지: 처리 < 50 ms(실제 0.03 ms), 작업 결과 stopped, 정지 뒤 움직임 명령 0, base·pick_task stop 발행.
  3. 실행 중 정지: stop을 무시하는 모의 실행기의 늦은 twist 6개 차단, 정지 뒤 움직임 명령 0.
  4. 새 지시가 앞 작업을 취소하고, 앞 작업의 늦은 명령을 차단.
  5. 브리지 fatal → 종료 코드 2, 정지.
  6. 브리지 비정상 종료(EOF) → 종료 코드 2, 정지.
  7. Ctrl+C → 종료 코드 130, 우리가 띄운 브리지 프로세스가 사라짐, 정지.
- 실제 장치(이번에 한 것): Ollama 확인·적재(GPU 100%), think 비교(위 표). **안 한 것:** 실제 마이크·스피커로 브리지를 연결한 실행, ROS·Pi와 연결한 그림자·실행 모드, 브리지와 VLA를 동시에 돌릴 때의 CPU·GPU 부하, 실제 목소리 needs_confirm 비율.

## 실제 장치에서 확인할 것

1. `--no-robot --dry-image`로 '로봇아' → 대화 한 번, 명령 한 번, 확인 질문에 "네"·"아니"로 답하기, 상태 질문 하기.
2. 그림자 모드(Pi `pi_all` 켠 상태)로 명령을 내린 뒤 '멈춰' → 로그 `[정지] … 처리 … ms`, `bridge_to_handled_ms`, Pi 로그에 stop 도착.
3. 같은 상태에서 `nvidia-smi`(CPU STT 선택 시 브리지는 0 MiB, CUDA 선택 시 실제 사용량 기록), STT 지연(1.5 s에서 얼마나 늘었는지).
4. 브리지 강제 종료(`kill <브리지 pid>`) → 실행기가 로봇을 멈추고 끝나는지.
5. `--execute`는 위 4가지가 된 뒤, 팔을 받칠 준비를 하고 진행.

## 알려진 한계

- 정지 지연의 대부분은 브리지 쪽입니다(말 끝 침묵 0.7 s + STT 시간). 하드웨어 비상 정지를 대신하지 못합니다.
- 작업 스레드가 LLM 응답(최대 60 s)을 기다리는 중에 종료하면 3 s만 기다리고 끝냅니다. 그 스레드의 명령은 차단된 상태로 남습니다.
- `--listen enrolled`는 먼저 목소리를 등록해야 합니다(`voice_agent.py --enroll 이름`). 등록이 없으면 브리지가 시작에 실패할 수 있습니다. 그때는 `--listen all`을 씁니다.
- Ollama `/api/ps`의 size는 llamacpp 실행기에서 작게 나옵니다(gemma4:e4b가 349 MB로 표시됨). 그래서 GPU 적재율과 nvidia-smi 값을 함께 봅니다.

## STT GPU 선택 옵션 (2026-12-02, 실제 동시 실행 미검증)

기본은 기존 CPU small/int8이다. `--stt-device cuda`를 명시하면 같은 small을 GPU int8_float16으로 시작한다.
`--stt-model`·`--stt-compute-type`으로 명시할 수 있고, 장치와 맞지 않는 계산형식은 모델/ROS 시작 전에 거부한다.
이 세 옵션은 `--bridge-arg`로 중복 지정하지 않는다(축약형도 거부). 호출어 전후 자동 전환·작업 중 재적재·CUDA 실패 은폐는 하지 않는다.
요약의 `placement.stt_requested`는 요청값, `placement.stt`는 브리지 ready의 관측값이다. ready에 없는 계산형식 등은 null로 남겨 추정하지 않는다.

캐시 small 리비전 536b0662742c02347bc0e980a01041f333bce120을 local_files_only/HF_HUB_OFFLINE으로 측정:
1초 무음 16kHz, VAD 끔, beam5, temperature0, iterator 끝까지 소비. GPU int8_float16 적재0.728초,
첫 추론0.2629초, 워밍업 뒤0.0824/0.0790/0.0761초. nvidia-smi 11표본에서 해당 프로세스 **관측 최대530 MiB**.
이는 단독 자원 측정이며 실제 음성 지연·정확도·Gemma+VLA 동시 실행을 검증하지 않았다. 측정 프로세스는 종료했다.

향후 동시 검증 시 기존 명령에 `--stt-device cuda`를 추가한다. 현재 PC R1~R3 및 R6/실물 전제의 반려·보류 상태는 그대로이며,
이 옵션 추가만으로 --execute가 승인되는 것은 아니다. CUDA 메모리 부족은 CPU로 조용히 바꾸지 않고 기존 fatal/정리 경로로 알린다.
모의 회귀: `python3 -m unittest test_pc_all_stt test_pc_all -v`.

- STT GPU 옵션 한정 패치: 「Lv3 검토」 turn 01a23563-ee0c-72e0-aa29-273a544926bd 승인. 기본 CPU 유지·명시 CUDA 선택만 승인; 전체 실행기 반려와 실제 동시 실행 미검증은 유지.
