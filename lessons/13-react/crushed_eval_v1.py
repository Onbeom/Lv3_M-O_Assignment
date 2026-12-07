#!/usr/bin/env python3
"""CRUSHED-EVAL-01 (plan CRUSHED_EVAL_PLAN_V1.md 0a7a093b, Lv3 conditional approval C1-C7). Inputs are only read.

Order (approved): code -> fake tests -> prereg -> E0 once -> (crushed photos + user box review) -> E1/E2 once -> report.

    python3 lessons/13-react/crushed_eval_v1.py prereg                       # CPU, writes artifacts/crushed_eval_v1/prereg_v1.json
    HF_HUB_OFFLINE=1 ~/IsaacLab/.venv/bin/python lessons/13-react/crushed_eval_v1.py extract_synth   # E0 GPU once
    ~/IsaacLab/.venv/bin/python lessons/13-react/crushed_eval_v1.py freeze   # E0: frozen 'current models' (C6), GPU ~1 min
    ~/IsaacLab/.venv/bin/python lessons/13-react/crushed_eval_v1.py e0ref    # E0 reference table (report only), CPU
    --- only after crushed photos are captured and their boxes reviewed by the user ---
    ~/IsaacLab/.venv/bin/python lessons/13-react/crushed_eval_v1.py extract_crushed <index.jsonl> <src_root>   # GPU once
    ~/IsaacLab/.venv/bin/python lessons/13-react/crushed_eval_v1.py eval     # E1 + E2, CPU (box head on GPU if present)

Every mode checks that this file's SHA equals the SHA written in the latest prereg (no change after prereg).
A new prereg version is refused once any crushed lap exists under artifacts/orbit_multi_v1 (C1: no change after photos).

Features are identical to ridge_v2 (SmolVLM2-500M rev 4cde9d20 frozen, last token 960, prompt, square crop max(w,h)*1.8
>= 160 px resized to 512, 'main' and 'box_only'); ridge models are trained on main crops (as ridge_v2) and scored on
main and box_only crops. Synthetic crops use bbox2d (visible part) of targets with visible_px >= 1500.
Synthetic meshes are generic shapes: synthetic rows are used only for the 3-type task (can / pet / pack).
"""
import hashlib, json, os, re, subprocess, sys, time
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import orbit_ridge_v2 as RV          # noqa: E402  (crop rule, constants, real features)
import orbit_box_head_v1 as BH       # noqa: E402  (frozen box head settings 466cb30c)

REPO = RV.REPO
OUT = REPO / 'artifacts/crushed_eval_v1'
PLAN = REPO / 'lessons/13-react/CRUSHED_EVAL_PLAN_V1.md'
SYN = Path.home() / 'recycle_synth_data/v1'
MULTI = REPO / 'artifacts/orbit_multi_v1'
REAL_FEAT = RV.OUT / 'features.npz'
BOX_FEAT = BH.OUT / 'patch_feats.npy'
MIN_VIS = 1500
SYN_CHUNK = 1000                       # synthetic scene groups for alpha CV: id // 1000
BPRIME_SEED = 0
TYPES = ('can', 'pet', 'pack')
POSES = ('lying', 'standing')
TYPE_OF_ITEM = {'coke250': 'can', 'pokeball_soda220_label': 'pet', 'pokeball_soda220_nolabel': 'pet',
                'chocoemong190_choco': 'pack', 'chocoemong190_matcha': 'pack'}
VARS = ('main', 'box_only')
PRIMARY = ('rev', 'box_only')          # primary condition for verdicts: user box, main-trained model scored on box_only
CEIL, GAIN1, DROP2, GAIN3 = .95, .05, .02, .03
LIMITS = ['합성 사진은 640×480 안의 작은 물체를 512로 키운 crop이라 실물 crop과 배율이 다르다.',
          '합성 메시는 일반 캔·병·팩 모양이다(실제 제품 3종의 치수·라벨 아님).',
          '찌그러짐 정량 범위를 모른다(사용자 사진·설명만).']


# ---------------------------------------------------------------- small helpers
def sha(p):
    return BH.sha(p)


def base_item(item):
    b = re.sub(r'_crushed\d+$', '', item)
    assert b in TYPE_OF_ITEM, item
    return b


def crushed_laps_present(root=None):
    root = Path(root or MULTI)
    if not root.exists():
        return []
    return sorted(str(p.relative_to(root)) for p in root.glob('*/*') if p.is_dir() and '_crushed' in p.name)


def latest_prereg(out=None):
    out = Path(out or OUT)
    v = sorted(out.glob('prereg_v*.json'), key=lambda p: int(p.stem.split('_v')[1]))
    return (json.loads(v[-1].read_text()), v[-1]) if v else (None, None)


def check_prereg(out=None, code=None):
    pr, path = latest_prereg(out)
    assert pr is not None, 'no prereg: run "prereg" first (C1)'
    assert pr['code_sha256'] == sha(Path(code or __file__)), f'code changed after {path.name} (C1)'
    assert pr['crushed_laps_at_prereg'] == [], 'prereg written after crushed photos arrived (C1)'
    return pr


def gpu_check():
    """C7: no Isaac process on the GPU right before a GPU run. Returns the compute-app list for the record."""
    q = subprocess.run(['nvidia-smi', '--query-compute-apps=pid,process_name,used_memory', '--format=csv,noheader'],
                       capture_output=True, text=True, check=True).stdout.strip().splitlines()
    bad = [x for x in q if re.search(r'isaac|kit|omni', x, re.I)]
    if bad:
        sys.exit(f'stop: Isaac on GPU {bad} (C7)')
    return q


# ---------------------------------------------------------------- crops (identical to ridge_v2 main / box_only)
def crop2(im, box):
    from PIL import Image
    cut = lambda img, a, b, s: img.crop((a, b, a + s, b + s)).resize((512, 512))
    x0, y0, s = RV.square(box)
    g = np.asarray(im).copy()
    x, y, w, h = box
    m = np.ones(g.shape[:2], bool)
    m[max(y, 0):y + h, max(x, 0):x + w] = False
    g[m] = RV.GREY
    return {'main': cut(im, x0, y0, s), 'box_only': cut(Image.fromarray(g), x0, y0, s)}


def synth_rows(labels=None):
    R = []
    for line in Path(labels or SYN / 'labels.jsonl').read_text().splitlines():
        d = json.loads(line)
        for k, o in enumerate(d['objects']):
            if o['kind'] != 'target' or o['visible_px'] < MIN_VIS:
                continue
            x0, y0, x1, y1 = o['bbox2d']
            R.append(dict(id=d['id'], k=k, cls=o['cls'], state=o['state'], crush_mode=o['crush_mode'],
                          lying=bool(o['lying']), box=[int(x0), int(y0), int(x1 - x0), int(y1 - y0)],
                          group=f"S{int(d['id']) // SYN_CHUNK}"))
    return R


# ---------------------------------------------------------------- weighted ridge (== ridge_v2 fit_ridge when rw is None)
def fit_ridge_w(x, y, K, alpha, rw=None):
    rw = np.ones(len(y)) if rw is None else np.asarray(rw, float)
    wc = np.bincount(y, weights=rw, minlength=K)
    w = rw * rw.sum() / (K * np.maximum(wc[y], 1e-12))
    mean, std = x.mean(0), x.std(0)
    std = np.where(std == 0, 1., std)
    z = (x - mean) / std
    t = 2 * np.eye(K)[y] - 1
    xm, ym = np.average(z, 0, w), np.average(t, 0, w)
    a, b = (z - xm) * np.sqrt(w[:, None]), (t - ym) * np.sqrt(w[:, None])
    coef = np.linalg.solve(a.T @ a + alpha * np.eye(a.shape[1]), a.T @ b)
    return dict(mean=mean, std=std, coef=coef, intercept=ym - xm @ coef)


def choose_alpha_w(x, y, K, groups, rw=None):
    """Grouped CV inside the training rows (as ridge_v2): mean balanced accuracy of held-out groups, ties -> larger."""
    rw = np.ones(len(y)) if rw is None else np.asarray(rw, float)
    best = None
    for a in RV.ALPHAS:
        sc = []
        for g in sorted(set(groups)):
            te = groups == g
            if len(set(y[~te])) < 2 or not te.any():
                continue
            m = fit_ridge_w(x[~te], y[~te], K, a, rw[~te])
            sc.append(RV.bal_acc(y[te], RV.predict(m, x[te]), K))
        s = float(np.mean([v for v in sc if v is not None])) if sc else 0.
        if best is None or s >= best[1]:
            best = (a, s)
    return best[0]


def synth_weight(n_real, n_synth):
    """C3: total synthetic weight = total real weight (fixed in advance, never tuned)."""
    return n_real / n_synth


def bprime_sample(S, seed=BPRIME_SEED):
    """C2: synthetic intact rows matched to synthetic crushed rows in count per (cls, lying). Returns sorted indices."""
    rng = np.random.default_rng(seed)
    idx = []
    for c in TYPES:
        for ly in (False, True):
            n = sum(1 for r in S if r['state'] == 'crushed' and r['cls'] == c and r['lying'] == ly)
            pool = [i for i, r in enumerate(S) if r['state'] == 'intact' and r['cls'] == c and r['lying'] == ly]
            assert len(pool) >= n, (c, ly, n, len(pool))
            idx += rng.choice(pool, n, replace=False).tolist()
    return sorted(idx)


# ---------------------------------------------------------------- metrics and verdict (C4)
def c4(lap, cls, hit, classes=TYPES):
    """Per class: mean of per-lap accuracy; score = mean over classes that have laps. Missing classes reported."""
    lap, cls, hit = np.asarray(lap), np.asarray(cls), np.asarray(hit, float)
    per_lap = {l: dict(cls=str(cls[lap == l][0]), n=int((lap == l).sum()), acc=float(hit[lap == l].mean()))
               for l in sorted(set(lap.tolist()))}
    per_class = {}
    for c in classes:
        v = [d['acc'] for d in per_lap.values() if d['cls'] == c]
        if v:
            per_class[c] = dict(laps=len(v), acc=float(np.mean(v)))
    score = float(np.mean([d['acc'] for d in per_class.values()])) if per_class else None
    return dict(score=score, per_class=per_class, per_lap=per_lap,
                missing=[c for c in classes if c not in per_class])


def decide(a, b, bp, a_lofo, b_lofo):
    """a, b, bp: c4() on crushed real laps for (a), (b), (b'); a_lofo, b_lofo: c4() leave-one-lap-out on uncrushed real."""
    reference = bool(a['missing']) or any(d['laps'] < 2 for d in a['per_class'].values())
    gains = {c: b['per_class'][c]['acc'] - a['per_class'][c]['acc'] for c in a['per_class']}
    out = dict(a=a['score'], b=b['score'], bprime=bp['score'], a_lofo=a_lofo['score'], b_lofo=b_lofo['score'],
               gain_b_a=b['score'] - a['score'], gain_b_bprime=b['score'] - bp['score'],
               drop_lofo=a_lofo['score'] - b_lofo['score'], gain_per_class=gains,
               gain_per_lap={l: b['per_lap'][l]['acc'] - a['per_lap'][l]['acc'] for l in a['per_lap']},
               reference=reference, missing_classes=a['missing'])
    pos = [c for c, g in gains.items() if g > 0]
    out['gain_one_class_only'] = len(pos) == 1 and len(gains) > 1
    if a['score'] >= CEIL:
        v = '판정 불가(천장)'
    else:
        c1, c2, c3 = out['gain_b_a'] >= GAIN1, out['drop_lofo'] <= DROP2, out['gain_b_bprime'] >= GAIN3
        out.update(cond1=c1, cond2=c2, cond3=c3)
        v = ('합성 찌그러짐이 도움 됨' if c1 and c2 and c3 else
             '합성 추가의 일반 효과, 찌그러짐 특유 근거 없음' if c1 and c2 else '근거 없음')
    out['verdict'] = v + (' (참고)' if reference else '')
    return out


# ---------------------------------------------------------------- E2 core (pure numpy; fake-tested)
def _fit_pred(Xtr, ytr, gtr, rwtr, Xte, K=3):
    al = choose_alpha_w(Xtr, ytr, K, gtr, rwtr)
    return RV.predict(fit_ridge_w(Xtr, ytr, K, al, rwtr), Xte), al


def e2_core(Xr, yr, lapr, Xc_by_var, yc, lapc, Xs, ys, gs, crushed_s, bprime_idx):
    """Xr: real uncrushed main features; Xc_by_var: {variant: crushed real features}; Xs: synthetic main features.
    ys: synthetic type ids, gs: synthetic groups, crushed_s: bool mask, bprime_idx: matched intact rows (C2)."""
    nr = len(yr)
    sc = np.where(crushed_s)[0]
    bpi = np.asarray(bprime_idx)
    ws = synth_weight(nr, len(sc))
    assert len(bpi) == len(sc)
    cls_r = np.array([TYPES[k] for k in yr])
    cls_c = np.array([TYPES[k] for k in yc])
    sets = {'a': (Xr, yr, lapr, np.ones(nr)),
            'b': (np.r_[Xr, Xs[sc]], np.r_[yr, ys[sc]], np.r_[lapr, gs[sc]], np.r_[np.ones(nr), np.full(len(sc), ws)]),
            'bprime': (np.r_[Xr, Xs[bpi]], np.r_[yr, ys[bpi]], np.r_[lapr, gs[bpi]],
                       np.r_[np.ones(nr), np.full(len(bpi), synth_weight(nr, len(bpi)))]),
            'c': (Xs, ys, gs, np.ones(len(ys)))}
    res = {'synth_weight': ws, 'n_synth_crushed': int(len(sc)), 'n_bprime': int(len(bpi)), 'crushed': {}}
    for name, (X, y, g, w) in sets.items():
        al = choose_alpha_w(X, y, 3, g, w)
        m = fit_ridge_w(X, y, 3, al, w)
        res['crushed'][name] = {'alpha': al}
        for v, Xc in Xc_by_var.items():
            res['crushed'][name][v] = c4(lapc, cls_c, RV.predict(m, Xc) == yc)
    # condition 2: leave one uncrushed real lap out, (a) vs (b)
    hit = {'a': np.zeros(nr, bool), 'b': np.zeros(nr, bool)}
    for l in sorted(set(lapr.tolist())):
        te = lapr == l
        p, _ = _fit_pred(Xr[~te], yr[~te], lapr[~te], np.ones((~te).sum()), Xr[te])
        hit['a'][te] = p == yr[te]
        p, _ = _fit_pred(np.r_[Xr[~te], Xs[sc]], np.r_[yr[~te], ys[sc]], np.r_[lapr[~te], gs[sc]],
                         np.r_[np.ones((~te).sum()), np.full(len(sc), synth_weight((~te).sum(), len(sc)))], Xr[te])
        hit['b'][te] = p == yr[te]
    res['lofo'] = {k: c4(lapr, cls_r, h) for k, h in hit.items()}
    res['decision'] = {v: decide(res['crushed']['a'][v], res['crushed']['b'][v], res['crushed']['bprime'][v],
                                 res['lofo']['a'], res['lofo']['b']) for v in Xc_by_var}
    return res


# ---------------------------------------------------------------- C5 box table
def box_table(rows, head_pred, prior_a):
    """Head / auto / prior_a vs user box, split by user-edited (conclusion) and unedited (circular: truth == auto)."""
    out = {}
    for name, sel in (('edited', lambda r: r['box_edited']), ('unedited_circular', lambda r: not r['box_edited'])):
        k = [i for i, r in enumerate(rows) if sel(r)]
        if not k:
            out[name] = dict(n=0)
            continue
        res = dict(n=len(k))
        for m, get in (('head', lambda i: head_pred[i]), ('auto', lambda i: rows[i]['box_auto']), ('prior_a', lambda i: prior_a)):
            ious = np.array([BH.iou(get(i), rows[i]['box_rev']) for i in k])
            ce = np.array([BH.centre_err(get(i), rows[i]['box_rev']) for i in k])
            res[m] = dict(iou_mean=round(float(ious.mean()), 3), iou50=round(float((ious >= .5).mean()), 3),
                          centre_px_median=round(float(np.median(ce)), 1))
        out[name] = res
    out['conclusion_rows'] = 'edited'
    return out


# ---------------------------------------------------------------- modes
def prereg():
    found = crushed_laps_present()
    if found:
        sys.exit(f'stop: crushed laps already present {found[:3]} -> no new prereg (C1)')
    OUT.mkdir(exist_ok=True)
    pr, path = latest_prereg()
    n = 1 if pr is None else int(path.stem.split('_v')[1]) + 1
    d = dict(version=n, created=time.strftime('%Y-%m-%d %H:%M:%S'), plan_sha256=sha(PLAN), code_sha256=sha(Path(__file__)),
             ridge_v2_code_sha256=sha(Path(RV.__file__)), box_head_code_sha256=sha(Path(BH.__file__)),
             synth_labels_sha256=sha(SYN / 'labels.jsonl'), real_features_sha256=sha(REAL_FEAT),
             real_index_sha256=sha(RV.INDEX), crushed_laps_at_prereg=found,
             model=dict(name=RV.MODEL, revision=RV.REV, offline=True, prompt=RV.PROMPT, feature='last token hidden 960'),
             crop='square centred on box, side max(w,h)*1.8 >= 160 px, black outside, resized 512; box_only = outside box grey 128',
             synth=dict(min_visible_px=MIN_VIS, box='bbox2d (visible part) -> x,y,w,h', variants=list(VARS),
                        groups=f'scene id // {SYN_CHUNK}', used_for='3-type only (can/pet/pack); not item 5-class'),
             alphas=list(RV.ALPHAS), alpha_rule='grouped CV inside training rows; groups = real lap, synthetic scene group; '
                                                'mean held-out balanced accuracy; ties -> larger alpha',
             weights='C3: synthetic row weight = N_real / N_synth (total synthetic weight = total real weight); '
                     'class balance on weighted counts; never tuned',
             class_map=TYPE_OF_ITEM, crushed_item_rule='item = <base>_crushed<N>; base item/type from base',
             primary=dict(cond=PRIMARY[0], variant=PRIMARY[1], note='models trained on main crops, scored on main and box_only'),
             e0=['extract synthetic main/box_only features (crushed + intact), npz SHA recorded',
                 'freeze C6 models: ridge item5/pose2/type3 on all 12 real laps for rev and auto (alpha by lap-grouped CV), '
                 'box head on all 12 laps with orbit_box_head_v1 settings; SHAs recorded',
                 'reference table (report only): (c) synthetic -> 12 real uncrushed laps, C4 metric'],
             e1='frozen models applied to crushed laps, no refit: item5 (base item), pose2, type3 per lap and pooled; '
                'box head vs auto v2 vs prior_a, edited and unedited rows separately, conclusion on edited only (C5)',
             e2=dict(sets={'a': 'real 12 uncrushed laps', 'b': 'a + synthetic crushed', 'bprime': 'a + synthetic intact matched '
                           'per (cls, lying) to the crushed count, same weight rule (C2)', 'c': 'synthetic only (reference)'},
                     metric='C4: per class mean of per-lap accuracy, then mean over classes with laps; missing class -> '
                            'computed without it and marked reference; class with < 2 crushed laps -> reference',
                     cond1=f'b - a >= {GAIN1} on crushed real', cond2=f'a_lofo - b_lofo <= {DROP2} (leave one uncrushed real lap out)',
                     cond3=f'b - bprime >= {GAIN3}', ceiling=f'a >= {CEIL} on crushed -> 판정 불가(천장)',
                     verdicts=['합성 찌그러짐이 도움 됨 (1, 2, 3)', '합성 추가의 일반 효과, 찌그러짐 특유 근거 없음 (1, 2)', '근거 없음'],
                     extra='per-lap and per-class b - a in the table; gain from one class only is stated'),
             labels=dict(same_day_floor='환경 독립 아님 (추가 학습용)', other_day_floor='독립 검증용',
                         crushed='찌그러짐은 학습에 없던 새 조건 (환경 독립과 구분)'),
             limits=LIMITS, changes='new prereg version only before crushed photos; after photos no change at all')
    p = OUT / f'prereg_v{n}.json'
    assert not p.exists()
    p.write_text(json.dumps(d, indent=1, ensure_ascii=False))
    print(p, sha(p)[:8])


def _load_vlm():
    os.environ.update(HF_HUB_OFFLINE='1', TRANSFORMERS_OFFLINE='1')
    import torch
    from transformers import AutoProcessor, SmolVLMModel
    proc = AutoProcessor.from_pretrained(RV.MODEL, revision=RV.REV, local_files_only=True)
    proc.image_processor.do_image_splitting = False
    proc.image_processor.size = {'longest_edge': 512}
    model = SmolVLMModel.from_pretrained(RV.MODEL, revision=RV.REV, local_files_only=True, dtype=torch.float16).to('cuda').eval()
    model.requires_grad_(False)
    prompt = proc.apply_chat_template([{'role': 'user', 'content': [{'type': 'image'}, {'type': 'text', 'text': RV.PROMPT}]}],
                                      add_generation_prompt=True, tokenize=False)

    def feat(img):
        b = proc(text=prompt, images=[img], return_tensors='pt').to(device='cuda', dtype=torch.float16)
        with torch.inference_mode():
            return model(**b, use_cache=False).last_hidden_state[0, -1].float().cpu().numpy()
    return torch, model, feat


def extract_synth():
    check_prereg()
    from PIL import Image
    apps = gpu_check()
    dst = OUT / 'synth_features.npz'
    if dst.exists():
        sys.exit('stop: synth_features.npz exists (new run -> new folder)')
    S = synth_rows()
    torch, model, feat = _load_vlm()
    F = {v: np.full((len(S), 960), np.nan, np.float32) for v in VARS}
    t0 = time.monotonic()
    (OUT / 'extract_synth.pid').write_text(str(os.getpid()))
    cur, im = None, None
    for i, r in enumerate(S):
        if r['id'] != cur:
            cur, im = r['id'], Image.open(SYN / 'frames' / f"{r['id']}_rgb.jpg").convert('RGB')
        for v, img in crop2(im, r['box']).items():
            F[v][i] = feat(img)
        if (i + 1) % 500 == 0:
            print(f'{i + 1}/{len(S)} {time.monotonic() - t0:.0f}s', flush=True)
    np.savez_compressed(dst, keys=np.array([f"{r['id']}/{r['k']}" for r in S]), **F)
    with open(OUT / 'synth_rows.jsonl', 'w') as f:
        for r in S:
            f.write(json.dumps(r) + '\n')
    import transformers
    (OUT / 'extract_synth.json').write_text(json.dumps(dict(
        n=len(S), counts={f'{c}_{s}': sum(1 for r in S if r['cls'] == c and r['state'] == s) for c in TYPES for s in ('crushed', 'intact')},
        gpu_apps_before=apps, transformers=transformers.__version__, torch=torch.__version__,
        labels_sha256=sha(SYN / 'labels.jsonl'), synth_features_sha256=sha(dst), synth_rows_sha256=sha(OUT / 'synth_rows.jsonl'),
        peak_mib=round(torch.cuda.max_memory_allocated() / 2 ** 20), seconds=round(time.monotonic() - t0), pid=os.getpid()), indent=1))
    print('done', sha(dst)[:8], flush=True)


def _real():
    R = RV.rows()
    Z = np.load(REAL_FEAT)
    assert list(Z['keys']) == [f"{r['lap']}/{r['i']}" for r in R], 'real index changed since ridge_v2 extraction'
    return R, Z


def _labels(R, task):
    if task == 'item':
        return np.array([RV.ITEMS.index(base_item(r['item'])) for r in R]), list(RV.ITEMS)
    if task == 'pose':
        return np.array([POSES.index('standing' if r['orientation'] == 'standing' else 'lying') for r in R]), list(POSES)
    return np.array([TYPES.index(TYPE_OF_ITEM[base_item(r['item'])]) for r in R]), list(TYPES)


def freeze():
    """C6: the 'current models', fitted once on all 12 real laps before any crushed photo exists."""
    check_prereg()
    dst = OUT / 'frozen_ridge.npz'
    if dst.exists():
        sys.exit('stop: frozen models exist')
    R, Z = _real()
    lap = np.array([r['lap'] for r in R])
    arrays, meta = {}, {}
    for cond in ('rev', 'auto'):
        X = Z[f'{cond}_main'].astype(np.float64)
        for task in ('item', 'pose', 'type'):
            y, names = _labels(R, task)
            al = choose_alpha_w(X, y, len(names), lap)
            m = fit_ridge_w(X, y, len(names), al)
            for k, v in m.items():
                arrays[f'{cond}_{task}_{k}'] = v
            meta[f'{cond}_{task}'] = dict(alpha=al, classes=names, n=len(y))
    np.savez(dst, **arrays)
    prior_a = np.mean([r['box_rev'] for r in R], 0).tolist()
    info = dict(ridge=meta, frozen_ridge_sha256=sha(dst), real_features_sha256=sha(REAL_FEAT), prior_a=prior_a)
    import torch
    info['gpu_apps_before'] = gpu_check()
    Xb = np.load(BOX_FEAT, mmap_mode='r')
    assert Xb.shape[0] == len(R)
    ex = json.loads((BH.OUT / 'extract.json').read_text())
    assert sha(BOX_FEAT) == ex['feats_sha256'], 'box patch features changed'
    h = BH.Head(Xb.shape[-1], 'cuda').fit(Xb, np.arange(len(R)), [r['box_rev'] for r in R])
    torch.save({'net': h.net.state_dict(), 'bias': h.bias.detach().cpu()}, OUT / 'frozen_box_head.pt')
    info.update(box_head=dict(code_sha256=sha(Path(BH.__file__)), epochs=BH.EPOCHS, lr=BH.LR, batch=BH.BATCH, seed=BH.SEED,
                              feats_sha256=ex['feats_sha256'], n=len(R)), frozen_box_head_sha256=sha(OUT / 'frozen_box_head.pt'))
    (OUT / 'frozen.json').write_text(json.dumps(info, indent=1))
    print('frozen', info['frozen_ridge_sha256'][:8], info['frozen_box_head_sha256'][:8])


def _synth():
    ex = json.loads((OUT / 'extract_synth.json').read_text())
    assert sha(OUT / 'synth_features.npz') == ex['synth_features_sha256']
    S = [json.loads(x) for x in (OUT / 'synth_rows.jsonl').read_text().splitlines()]
    Zs = np.load(OUT / 'synth_features.npz')
    assert list(Zs['keys']) == [f"{r['id']}/{r['k']}" for r in S]
    return S, Zs


def e0ref():
    """C1: reference only. (c) synthetic (crushed + intact) -> 12 real uncrushed laps, 3-type, C4 metric."""
    check_prereg()
    dst = OUT / 'e0_reference.json'
    if dst.exists():
        sys.exit('stop: e0_reference.json exists')
    S, Zs = _synth()
    R, Z = _real()
    ys = np.array([TYPES.index(r['cls']) for r in S])
    gs = np.array([r['group'] for r in S])
    Xs = Zs['main'].astype(np.float64)
    al = choose_alpha_w(Xs, ys, 3, gs)
    m = fit_ridge_w(Xs, ys, 3, al)
    yr, _ = _labels(R, 'type')
    lap = np.array([r['lap'] for r in R])
    cls = np.array([TYPES[k] for k in yr])
    out = dict(note='reference only (C1); synthetic -> real uncrushed; same day/floor real laps', alpha=al, n_synth=len(S),
               synth_features_sha256=sha(OUT / 'synth_features.npz'))
    for cond in ('rev', 'auto'):
        for v in VARS:
            p = RV.predict(m, Z[f'{cond}_{v}'].astype(np.float64))
            cm = np.zeros((3, 3), int)
            for a, b in zip(yr, p):
                cm[a, b] += 1
            out[f'{cond}_{v}'] = dict(c4=c4(lap, cls, p == yr), confusion=cm.tolist())
    # synthetic within-synthetic sanity: hold out scene groups, crushed vs intact rows
    hit = np.zeros(len(S), bool)
    for g in sorted(set(gs.tolist())):
        te = gs == g
        p, _ = _fit_pred(Xs[~te], ys[~te], gs[~te], np.ones((~te).sum()), Xs[te])
        hit[te] = p == ys[te]
    cr = np.array([r['state'] == 'crushed' for r in S])
    out['synth_group_out'] = dict(crushed=float(hit[cr].mean()), intact=float(hit[~cr].mean()))
    dst.write_text(json.dumps(out, indent=1, ensure_ascii=False))
    print(json.dumps({k: (v['c4']['score'] if isinstance(v, dict) and 'c4' in v else v) for k, v in out.items()}, ensure_ascii=False))


def extract_crushed(index_path, src_root):
    """After photos + user box review only. index rows in index_v1c schema (lap, i, item=<base>_crushedN, orientation,
    rgb, box_rev, box_auto, box_edited, review, split)."""
    check_prereg()
    from PIL import Image
    apps = gpu_check()
    dst = OUT / 'crushed_features.npz'
    if dst.exists():
        sys.exit('stop: crushed_features.npz exists')
    index_path, src_root = Path(index_path), Path(src_root)
    R = [json.loads(x) for x in index_path.read_text().splitlines()]
    R = [r for r in R if r['split'] != 'excluded' and r['review'] == 'ok']
    for r in R:
        base_item(r['item'])
    torch, model, feat = _load_vlm()
    F = {f'{c}_{v}': np.full((len(R), 960), np.nan, np.float32) for c in ('rev', 'auto') for v in VARS}
    P = np.lib.format.open_memmap(OUT / 'crushed_patch.npy', 'w+', np.float16, (len(R), BH.G, BH.G, BH.C))
    vis = model.vision_model
    t0 = time.monotonic()
    for i, r in enumerate(R):
        im = Image.open(src_root / r['rgb']).convert('RGB')
        for c in ('rev', 'auto'):
            for v, img in crop2(im, r[f'box_{c}']).items():
                F[f'{c}_{v}'][i] = feat(img)
        x = torch.from_numpy(BH.prep(im)[None]).to('cuda', torch.float16)
        with torch.inference_mode():
            P[i] = vis(pixel_values=x).last_hidden_state.reshape(BH.G, BH.G, BH.C).cpu().numpy()
    P.flush()
    del P
    np.savez_compressed(dst, keys=np.array([f"{r['lap']}/{r['i']}" for r in R]), **F)
    (OUT / 'extract_crushed.json').write_text(json.dumps(dict(
        n=len(R), index=str(index_path), index_sha256=sha(index_path), src_root=str(src_root), gpu_apps_before=apps,
        crushed_features_sha256=sha(dst), crushed_patch_sha256=sha(OUT / 'crushed_patch.npy'),
        peak_mib=round(torch.cuda.max_memory_allocated() / 2 ** 20), seconds=round(time.monotonic() - t0)), indent=1))
    print('done', sha(dst)[:8])


def evaluate_all():
    pr = check_prereg()
    dst = OUT / 'results.json'
    if dst.exists():
        sys.exit('stop: results.json exists (E1/E2 once)')
    fz = json.loads((OUT / 'frozen.json').read_text())
    assert sha(OUT / 'frozen_ridge.npz') == fz['frozen_ridge_sha256']
    exc = json.loads((OUT / 'extract_crushed.json').read_text())
    assert sha(OUT / 'crushed_features.npz') == exc['crushed_features_sha256']
    Rc = [json.loads(x) for x in Path(exc['index']).read_text().splitlines()]
    Rc = [r for r in Rc if r['split'] != 'excluded' and r['review'] == 'ok']
    Zc = np.load(OUT / 'crushed_features.npz')
    assert list(Zc['keys']) == [f"{r['lap']}/{r['i']}" for r in Rc]
    FR = np.load(OUT / 'frozen_ridge.npz')
    lapc = np.array([r['lap'] for r in Rc])
    res = dict(prereg_version=pr['version'], prereg_code_sha256=pr['code_sha256'], limits=LIMITS, e1={}, e2={})
    # E1 ridge (frozen, no refit)
    for cond in ('rev', 'auto'):
        for task in ('item', 'pose', 'type'):
            y, names = _labels(Rc, task)
            m = {k: FR[f'{cond}_{task}_{k}'] for k in ('mean', 'std', 'coef', 'intercept')}
            for v in VARS:
                p = RV.predict(m, Zc[f'{cond}_{v}'].astype(np.float64))
                per_lap = {l: round(float((p[lapc == l] == y[lapc == l]).mean()), 3) for l in sorted(set(lapc.tolist()))}
                res['e1'][f'{cond}_{task}_{v}'] = dict(acc=round(float((p == y).mean()), 3), bal_acc=RV.bal_acc(y, p, len(names)),
                                                        per_lap=per_lap, classes=names)
    # E1 box head (frozen)
    import torch
    h = BH.Head(BH.C, 'cuda' if torch.cuda.is_available() else 'cpu')
    st = torch.load(OUT / 'frozen_box_head.pt')
    h.net.load_state_dict(st['net'])
    h.bias.data.copy_(st['bias'].to(h.dev))
    Pc = np.load(OUT / 'crushed_patch.npy', mmap_mode='r')
    res['e1']['box'] = box_table(Rc, h.predict(Pc, np.arange(len(Rc))), fz['prior_a'])
    # E2 (3-type)
    S, Zs = _synth()
    R, Z = _real()
    yr, _ = _labels(R, 'type')
    yc, _ = _labels(Rc, 'type')
    ys = np.array([TYPES.index(r['cls']) for r in S])
    for cond in ('rev', 'auto'):
        res['e2'][cond] = e2_core(Z[f'{cond}_main'].astype(np.float64), yr, np.array([r['lap'] for r in R]),
                                  {v: Zc[f'{cond}_{v}'].astype(np.float64) for v in VARS}, yc, lapc,
                                  Zs['main'].astype(np.float64), ys, np.array([r['group'] for r in S]),
                                  np.array([r['state'] == 'crushed' for r in S]), bprime_sample(S))
    res['verdict_primary'] = res['e2'][PRIMARY[0]]['decision'][PRIMARY[1]]['verdict']
    dst.write_text(json.dumps(res, indent=1, ensure_ascii=False, default=float))
    print('verdict (rev, box_only):', res['verdict_primary'])


if __name__ == '__main__':
    mode = sys.argv[1]
    {'prereg': prereg, 'extract_synth': extract_synth, 'freeze': freeze, 'e0ref': e0ref,
     'extract_crushed': lambda: extract_crushed(sys.argv[2], sys.argv[3]), 'eval': evaluate_all}[mode]()
