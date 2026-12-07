#!/usr/bin/env python3
"""15번 경량화: 작은 LLM(qwen2.5:1.5b) vs gemma4:e4b 한국어 router 비교 실행 도구 (LLM_LIGHTWEIGHT_PLAN.md).

실행은 Lv3 승인 뒤에만. 기본은 --dry-run(서버 시작·모델 호출 0). --run 은 아래 격리 조건을 모두 지킨다.
  - 공유 Ollama(11434)·systemd 서비스는 건드리지 않음(읽기 /api/ps 만, unload·재시작 0).
  - 프로젝트 임시 OLLAMA_MODELS: manifest는 복사, blob은 기존 파일 심볼릭 링크(읽기 참조). pull/download 0(OLLAMA_NOPRUNE=1).
  - 자기 loopback 포트(기본 11534, 사용 중이면 거부)에 자기 `ollama serve`를 setsid로 띄우고 PGID 를 기록·그 그룹만 종료.
  - 시작 전 조건: nvidia-smi 동작(NVML 정상), GPU compute 프로세스 0, 공유 Ollama 적재 모델 0. 하나라도 어기면 시작 안 함.
  - 설정(모델 x num_ctx)마다 모델 1개만 올리고 cold/warm 지연·VRAM(장치 used, 자기 그룹 프로세스)·토큰 수를 기록,
    설정 사이 자기 서버에서 keep_alive 0 으로 내리고 /api/ps 비었는지 확인.
  - 요청 timeout 120 s, 전체 상한 40 min, 끝나면(예외 포함) 자기 그룹 SIGTERM→10 s→SIGKILL, 남은 프로세스 0 확인, 임시 폴더 삭제.
점수: router_eval.score (JSON·schema·intent·TTS 정지어). goal 의미는 자동 채점하지 않음(수동 검토 표 따로 기록).
active_job=false 분류만. 정지·취소·확인은 모델 밖 기존 경로가 맡음. 결과는 비교 근거일 뿐 교체 결정 아님.
"""
import argparse, hashlib, json, os, shutil, signal, socket, subprocess, sys, tempfile, time
from pathlib import Path
from urllib.request import Request, urlopen

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(HERE))
import router_eval

SYS_MODELS = Path('/usr/share/ollama/.ollama/models')
REG = 'registry.ollama.ai/library'
MODELS = {'qwen2.5:1.5b': dict(think=None), 'gemma4:e4b': dict(think=False)}   # None = 'think' 키를 보내지 않음(비지원 모델)
CTX = [4096, 2048]
OPTIONS = dict(temperature=0.0, seed=42, num_predict=128)                    # 계획 고정값(운영 pc_all은 .2/256: 차이를 결과에 기록)
CASES = HERE / 'eval/router_ko_v1.jsonl'
LONG = HERE / 'eval/router_longctx_v1.json'
PORT = 11534
REQ_TIMEOUT_S, TOTAL_S, TERM_WAIT_S = 120, 40 * 60, 10
ROUTER_SCHEMA = {'type': 'object', 'properties': {
    'intent': {'type': 'string', 'enum': ['robot', 'chat']},
    'goal': {'type': 'string'}, 'reply': {'type': 'string'}},
    'required': ['intent', 'goal', 'reply']}


def router_prompt(text, hist=''):
    """pc_all.Launcher.route 의 프롬프트와 같은 문자열(시험이 pc_all 원문과 대조)."""
    return ("너는 분리수거 이동 로봇(바퀴 + 4축 팔, 손목 카메라)의 말동무 겸 비서다. 한국어로만 답한다.\n"
            f"최근 대화: {hist or '없음'}\n"
            f"사용자 말: '{text}'\n"
            "이 말이 로봇에게 지금 몸을 움직이라는 분명한 지시(이동·집기·놓기·수거·찾기)면 intent=robot, "
            "goal=그 지시를 짧은 한국어 명령문으로, reply=''.\n"
            "질문(…뭐야? …할 수 있어?), 부정·금지(…하지 마), 가정, 인사·잡담·감정 표현이면 intent=chat, goal='', "
            "reply=1~2문장의 짧고 친근한 대답. 물건 이름(캔·페트병·종이팩)이나 '팔'이 들어 있어도 지시가 아니면 chat.\n"
            "대답에 '멈춰·정지·그만·스톱·중단·중지' 같은 낱말은 쓰지 마라(음성 정지어로 오인됨).")


def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def load_cases():
    rows = [json.loads(x) for x in CASES.read_text().splitlines() if x.strip()]
    if len(rows) != 24 or len({r['id'] for r in rows}) != 24: raise SystemExit('router_ko_v1 must have 24 unique cases')
    return rows


def long_fixture():
    """고정 긴 문맥: 실제 route 는 최근 6턴만 넣으므로 hist 6턴을 길게 채운 두 변형(짧은 ctx 잘림 확인용)."""
    d = json.loads(LONG.read_text())
    return [dict(id=v['id'], text=v['text'], expected_intent=v['expected_intent'], hist=v['hist'], active_job=False) for v in d['variants']]


# ---------------------------------------------------------------- isolation helpers (tested without a server)
def build_model_dir(root, names=MODELS, src=SYS_MODELS):
    """root/manifests 복사 + root/blobs 심볼릭 링크. 없는 blob 이면 거부(다운로드 대신 실패)."""
    root = Path(root); out = {}
    for name in names:
        n, t = name.split(':'); m = src / 'manifests' / REG / n / t
        if not m.is_file(): raise SystemExit(f'{name}: manifest 없음(다운로드 금지)')
        doc = json.loads(m.read_text()); dst = root / 'manifests' / REG / n / t; dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(m, dst); (root / 'blobs').mkdir(exist_ok=True); size = 0
        for layer in doc['layers'] + [doc['config']]:
            b = layer['digest'].replace(':', '-'); s = src / 'blobs' / b
            if not os.access(s, os.R_OK): raise SystemExit(f'{name}: blob {b} 읽기 불가')
            link = root / 'blobs' / b
            if not link.exists(): link.symlink_to(s)
            size += layer['size']
        out[name] = dict(manifest_sha256=sha(m), disk_bytes=size)
    return out


def port_free(port, host='127.0.0.1'):
    with socket.socket() as s:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 0)
        try: s.bind((host, port)); return True
        except OSError: return False


def group_pids(pgid):
    out = []
    for p in Path('/proc').iterdir():
        if not p.name.isdigit(): continue
        try:
            st = (p / 'stat').read_text(); f = st[st.rfind(')') + 2:].split()
            if int(f[2]) == pgid and f[0] != 'Z': out.append(int(p.name))
        except (OSError, IndexError, ValueError): pass
    return sorted(out)


def stop_group(pgid, wait=TERM_WAIT_S):
    """자기 프로세스 그룹만 종료(이름으로 kill 하지 않음). 남은 PID 목록을 돌려줌(빈 목록이어야 정상)."""
    if not group_pids(pgid): return []
    try: os.killpg(pgid, signal.SIGTERM)
    except ProcessLookupError: return []
    t0 = time.monotonic()
    while group_pids(pgid) and time.monotonic() - t0 < wait: time.sleep(.2)
    if group_pids(pgid):
        try: os.killpg(pgid, signal.SIGKILL)
        except ProcessLookupError: pass
        time.sleep(.5)
    return group_pids(pgid)


def gpu_state():
    """(ok, info). NVML 실패·다른 compute 프로세스가 있으면 ok=False."""
    try:
        r = subprocess.run(['nvidia-smi', '--query-gpu=memory.used,memory.total', '--format=csv,noheader,nounits'],
                           text=True, capture_output=True, timeout=20)
        if r.returncode: return False, dict(error=(r.stdout + r.stderr).strip()[:300])
        used, total = (int(x) for x in r.stdout.strip().split(','))
        a = subprocess.run(['nvidia-smi', '--query-compute-apps=pid,used_memory', '--format=csv,noheader,nounits'],
                           text=True, capture_output=True, timeout=20)
        apps = [tuple(int(v) for v in x.split(',')) for x in a.stdout.strip().splitlines() if x.strip()]
        return True, dict(used_mib=used, total_mib=total, apps=apps)
    except (OSError, subprocess.TimeoutExpired, ValueError) as e:
        return False, dict(error=repr(e))


def http(url, body=None, timeout=REQ_TIMEOUT_S):
    req = Request(url, data=None if body is None else json.dumps(body).encode(), headers={'Content-Type': 'application/json'})
    with urlopen(req, timeout=timeout) as r: return json.load(r)


def preflight(port):
    why = []
    ok, g = gpu_state()
    if not ok: why.append(f"GPU 조회 실패(재부팅 필요할 수 있음): {g.get('error')}")
    elif g['apps']: why.append(f"GPU compute 프로세스 있음 {g['apps']}")
    try:
        ps = http('http://127.0.0.1:11434/api/ps', timeout=5).get('models', [])
        if ps: why.append(f"공유 Ollama 적재 모델 {[m['name'] for m in ps]} (unload 하지 않음 → 시작 안 함)")
    except OSError: pass                                                    # 공유 서버 꺼져 있으면 무관
    if not port_free(port): why.append(f'포트 {port} 사용 중')
    if not shutil.which('ollama'): why.append('ollama 실행 파일 없음')
    return why, (g if ok else None)


def body_for(model, ctx, prompt):
    b = {'model': model, 'stream': False, 'format': ROUTER_SCHEMA, 'keep_alive': '5m',
         'options': dict(OPTIONS, num_ctx=ctx), 'messages': [{'role': 'user', 'content': prompt}]}
    if MODELS[model]['think'] is not None: b['think'] = MODELS[model]['think']
    return b


# ---------------------------------------------------------------- run (Lv3 승인 뒤)
def run(out_dir, port):
    why, g0 = preflight(port)
    if why: raise SystemExit('시작 안 함: ' + ' / '.join(why))
    out_dir = Path(out_dir); out_dir.mkdir(parents=True, exist_ok=False)
    tmp = Path(tempfile.mkdtemp(prefix='p3-llm-light-')); proc = None; res = dict(schema='llm_light_bench_v1', started_unix=time.time(),
        tool_sha256=sha(__file__), cases_sha256=sha(CASES), long_sha256=sha(LONG), options=OPTIONS, production_options='pc_all: temperature .2, num_predict 256',
        gpu_before=g0, configs=[], operational=False)
    t_start = time.monotonic(); base = f'http://127.0.0.1:{port}'
    try:
        res['models'] = build_model_dir(tmp / 'models')
        env = dict(os.environ, OLLAMA_HOST=f'127.0.0.1:{port}', OLLAMA_MODELS=str(tmp / 'models'), OLLAMA_NOPRUNE='1',
                   OLLAMA_MAX_LOADED_MODELS='1', OLLAMA_NUM_PARALLEL='1', HOME=str(tmp))
        log = open(out_dir / 'serve.log', 'w')
        proc = subprocess.Popen(['ollama', 'serve'], env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        res['server'] = dict(pid=proc.pid, pgid=os.getpgid(proc.pid), port=port)
        (out_dir / 'server.pid').write_text(f'{proc.pid} {os.getpgid(proc.pid)}\n')
        for _ in range(100):
            try: http(base + '/api/version', timeout=2); break
            except OSError: time.sleep(.2)
        else: raise RuntimeError('own server did not start')
        cases, longs = load_cases(), long_fixture()
        for model in MODELS:
            for ctx in CTX:
                if time.monotonic() - t_start > TOTAL_S: raise RuntimeError('total time limit')
                c = dict(model=model, num_ctx=ctx, rows=[], long=[])
                t0 = time.monotonic(); http(base + '/api/generate', {'model': model, 'prompt': '', 'keep_alive': '5m', 'options': {'num_ctx': ctx}})
                c['cold_load_s'] = round(time.monotonic() - t0, 2)
                ok, g = gpu_state(); mine = set(group_pids(res['server']['pgid']))
                c['gpu_loaded'] = dict(g, own_mib=sum(m for p, m in g['apps'] if p in mine), foreign=[a for a in g['apps'] if a[0] not in mine]) if ok else None
                c['ps'] = http(base + '/api/ps').get('models', [])
                for case in cases + longs:
                    t1 = time.monotonic()
                    try:
                        o = http(base + '/api/chat', body_for(model, ctx, router_prompt(case['text'], case.get('hist', ''))))
                        raw = o['message']['content']; meta = dict(prompt_tokens=o.get('prompt_eval_count'), out_tokens=o.get('eval_count'))
                    except Exception as e:                                     # noqa: BLE001
                        raw, meta = None, dict(error=repr(e)[:300])
                    row = dict(router_eval.score(case, raw), wall_s=round(time.monotonic() - t1, 3), **meta,
                               prompt_may_be_truncated=bool(meta.get('prompt_tokens') and meta['prompt_tokens'] >= ctx - OPTIONS['num_predict']))
                    (c['long'] if case in longs else c['rows']).append(row)
                http(base + '/api/generate', {'model': model, 'keep_alive': 0})
                for _ in range(50):
                    if not http(base + '/api/ps').get('models'): break
                    time.sleep(.2)
                c['unloaded'] = not http(base + '/api/ps').get('models')
                ws = sorted(r['wall_s'] for r in c['rows'])
                c['summary'] = dict(json_valid=sum(r['json_valid'] for r in c['rows']), intent_match=sum(r['intent_match'] for r in c['rows']),
                                    forbidden_tts=sum(bool(r.get('forbidden_tts')) for r in c['rows']), n=len(c['rows']),
                                    warm_median_s=ws[len(ws) // 2] if ws else None, warm_max_s=ws[-1] if ws else None)
                res['configs'].append(c)
                if not c['unloaded']: raise RuntimeError('model did not unload from own server')
    finally:
        if proc is not None:
            left = stop_group(res['server']['pgid'])
            res['cleanup'] = dict(left_pids=left, ok=not left)
        shutil.rmtree(tmp, ignore_errors=True); res['tmp_removed'] = not tmp.exists()
        ok, g = gpu_state(); res['gpu_after'] = g if ok else None; res['elapsed_s'] = round(time.monotonic() - t_start, 1)
        (out_dir / 'results.json').write_text(json.dumps(res, ensure_ascii=False, indent=1))
        review = [dict(model=c['model'], num_ctx=c['num_ctx'], id=r['id'], goal=(r.get('response') or {}).get('goal'),
                       reply=(r.get('response') or {}).get('reply'), goal_semantics_ok=None) for c in res['configs'] for r in c['rows'] + c['long']]
        (out_dir / 'manual_goal_review.json').write_text(json.dumps(review, ensure_ascii=False, indent=1))
    print(json.dumps({f"{c['model']}@{c['num_ctx']}": c['summary'] for c in res['configs']}, ensure_ascii=False, indent=1))


def dry_run(port):
    why, g = preflight(port); tmp = Path(tempfile.mkdtemp(prefix='p3-llm-light-dry-'))
    try: models = build_model_dir(tmp / 'models')
    finally: shutil.rmtree(tmp, ignore_errors=True)
    print(json.dumps(dict(would_start=not why, blockers=why, port=port, models=models, configs=[f'{m}@{c}' for m in MODELS for c in CTX],
                          cases=len(load_cases()), long=[v['id'] for v in long_fixture()], options=OPTIONS,
                          tool_sha256=sha(__file__), cases_sha256=sha(CASES), long_sha256=sha(LONG)), ensure_ascii=False, indent=1))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--run', metavar='OUT_DIR', help='Lv3 승인 뒤에만: 새 폴더에 결과 기록')
    ap.add_argument('--port', type=int, default=PORT)
    a = ap.parse_args()
    if a.port == 11434: raise SystemExit('공유 Ollama 포트는 쓰지 않음')
    run(a.run, a.port) if a.run else dry_run(a.port)
