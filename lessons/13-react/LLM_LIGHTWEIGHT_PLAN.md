# 작은 LLM·문맥 비교 계획 — 검토 전, 모델 호출 없음

이미 승인된 SmolVLM int8 실험에서는 약376MiB가 줄었지만 지연이 증가했다.
다음 큰 절감 후보는 Gemma 상주를 줄일 수 있는지 확인하는 것이다.
캐시 qwen2.5:1.5b Q4_K_M manifest/config를 읽었고 새 모델 다운로드는 필요하지 않다.
디스크 가중치986MB를 실제 VRAM 수치로 보고하지 않는다.

## 비교 대상과 범위

- 기존 gemma4:e4b: context4096/2048.
- 캐시 qwen2.5:1.5b: context4096/2048.
- text-only 한국어 router24문항은 `eval/router_ko_v1.jsonl`에 고정했다.
  지시/대화 각12개, 동일순서·동일프롬프트·동일JSONschema·temperature0·고정seed·출력128토큰.
  추가 긴문맥 fixture와 정확한 provider 옵션 호환성은 실제 실행 도구 검토 전에 고정한다.
- 순수 `router_eval.py`는 JSON중복key/비표준숫자/스키마·빈goal/대화goal을 거절하고,
  intent일치/자기TTS정지어/오류를 기록한다(3시험).
  이 점수만으로 목표의 종류·수량·순서가 보존됐다고 채점하지 않으며 원문/goal을 별도 수동 검토한다.
- active_job=false인 분류 문제다. 실제 정지·취소·확인(R1~R3)은 모델 바깥의 기존 안전 경로가 맡는다.
  새 LLM이 이를 우회하거나 "네"만 보고 작업을 시작하게 만들지 않는다.

## 시각 모델과 혼동하지 않는다

qwen2.5:1.5b는 현재 후보에서 text-only다. 기존 Gemma 영상 계획과 직접 동등 비교하거나
Gemma의 image 입력 자리에 그대로 넣지 않는다. 작은 LLM과 Gemma를 동시에 올리면
메모리 절감이 사라질 수 있다. 실제 적용 후보는 검증된 인식/3D scene description과
미션 상태기계로 작업을 한정하고 text router/대화만 작은 LLM이 맡는 방식이다.
이 경우에도 기존 VLA의 영상→접근 경로는 유지·검증해야 한다.

## 실제 실행 전 격리 요건

현재 공유 Ollama의 모델 unload·서비스 변경·재시작·사용자 작업 중단은 하지 않는다.
후속 도구는 프로젝트 임시 model manifest와 기존 blob의 읽기 참조를 사용하는
별도 loopback endpoint/자신이 생성한 server·runner만 관리하도록 설계·검토한다.
새 download/pull을 금지하고, 다른 GPU 모델이 있으면 시작하지 않는다.
각설정은 모델1개만·시작/종료/PID소유권·실패/timeout·VRAM(장치/프로세스)/warm,cold지연을 기록한다.
자기server의 모델만 설정 사이 해제하고 모든 자식을 종료 확인한다.

실제 명령·포트 충돌 검사·로그/시간 상한·provider options·고정 긴문맥 입력·정리 시험을
완성한 뒤 별도 Lv3 승인을 받아야 실행할 수 있다. 현재 모델 호출/서버 시작/서비스 변경0이다.
한국어 JSON 과제에서 우위가 확인되지 않으면 작은 LLM으로 바꾸지 않는다.

## 실행 도구 v1 (2026-12-07, Lv3 L3-45 요청, 실행 0)

- `llm_light_bench.py`(시험 `test_llm_light_bench.py` 8 + router_eval 3 통과). 기본은 dry-run(서버 시작·모델 호출 0), `--run 새폴더`는 Lv3 승인 뒤에만.
- 격리: 프로젝트 임시 OLLAMA_MODELS(manifest 복사·blob 심볼릭 링크, 없는 blob이면 거부·NOPRUNE), 자기 포트 11534(사용 중이거나 11434면 거부), `ollama serve` setsid·PGID 기록, 끝에 그 그룹만 SIGTERM→10 s→SIGKILL·남은 PID 0 확인·임시 폴더 삭제.
- 시작 전 조건: nvidia-smi 정상, GPU compute 프로세스 0, 공유 Ollama 적재 모델 0(내리지 않음 → 시작 안 함), 포트 비어 있음.
- 설정 4개(qwen2.5:1.5b·gemma4:e4b × num_ctx 4096/2048), 설정마다 cold 적재·VRAM(장치·자기 그룹)·/api/ps·24문항+긴 문맥 2개 지연·토큰, 설정 사이 자기 서버 keep_alive 0 → /api/ps 빈 것 확인.
- provider 옵션: temperature 0·seed 42·num_predict 128·format=ROUTER_SCHEMA, gemma think=false, qwen은 think 키 미전송. 프롬프트·schema는 pc_all 원문과 AST로 대조(시험). 운영값(.2/256)과 차이는 결과에 기록.
- 긴 문맥 `eval/router_longctx_v1.json`(SHA a73d1b0f): 최근 6턴을 길게 채운 A(816자, robot)·B(3237자, chat, 2048에서 잘림 관찰용).
- 요청 timeout 120 s, 전체 40 분. 결과 `results.json`+`manual_goal_review.json`(goal 의미 수동 검토 칸).
- **현재 막힘:** dry-run 결과 nvidia-smi "Driver/library version mismatch"(NVML 595.112) → 시작 조건 불충족. 사용자 재부팅 뒤 dry-run 재확인 필요.
