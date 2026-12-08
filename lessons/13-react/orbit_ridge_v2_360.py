#!/usr/bin/env python3
"""[640x360 COPY, Lv3 CAMERA-640x360-01 C4] Same code as the source script except: inputs = orbit_real_v1_360 / orbit_train_v1_360
(index_v1c_360, gripper_mask_360, converted by orbit_convert_360.py), outputs under orbit_train_v1_360, image height 360
where 480 was hard-coded. Pixel constants (crop floor 160 px, 20 px steps, cell 20 px) are kept in pixels: they now span
.75x the angle. Converted frames have grey side bands that a real 640x360 frame does not have.
Real orbit recognition baseline v2 (Lv3 ORBIT-TRAIN-01 T1-T6 + follow-up 1-3). Inputs are only read.

    ~/IsaacLab/.venv/bin/python lessons/13-react/orbit_ridge_v2.py extract   # GPU, one process, SmolVLM2-500M FP16 frozen
    ~/IsaacLab/.venv/bin/python lessons/13-react/orbit_ridge_v2.py fit       # CPU: ridge + every table -> RESULTS.md

Data: artifacts/orbit_train_v1/index_v1c.jsonl, every reviewed row (train+val+gap; 'excluded' align frames dropped).
No crushed items were captured: every result is for uncrushed items only.
Box conditions (Lv3 follow-up 1): rev = the user's reviewed box (upper bound, a robot never has it);
auto = boxes_v2 as computed (closer to real use; src depth+colour or colour_at_target_uv when the depth box failed).
Crop: square around the box centre, side = max(w, h) * 1.8 (>= 160 px), black outside the image, resized to 512.
Variants per condition: main; carpet (same-size square not touching the box +-20 px, < 5 % gripper; T3a);
box_only (outside the box grey; T3b); no_gripper (fixed gripper mask grey; T3c).
Feature: last-token hidden state (960) of the frozen model, same as the WaRP baseline. HF offline, local cache only.
Ridge: class-balanced, standardised on training rows, K classes; alpha from a fixed grid chosen by grouped CV inside
the training rows only (T2): within-lap = leave one 60-deg sector (same sector of every lap) out, cross-lap = laps grouped as stated per test.
Evaluations:
  T1 (main metric, "generalisation when the lap and pose change: same day, same floor"):
    (i)  item 5-class: train standing laps -> test lying laps, and lying -> standing (choco/matcha both lying laps).
    (ii) standing/lying: leave one item out (5 folds); inner CV = leave one of the other items out.
    Test laps contribute 0 rows to training. All frames of the training laps are used (gap included).
  T2 (reference only): within-lap, train split -> val split once (gap unused), tasks item / pose / label.
  T3: every model is also scored on carpet / box_only / no_gripper crops; first line = carpet-trained carpet-tested.
  T4: scores split by auto box source (depth failed vs found) and by user-edited vs unchanged.
  Strata: scores and counts per view stratum (index view: odom angle, coarse, NOT a target).
Scores are one lap per label, one room/carpet/gripper/day: NOT real performance.
"""
import hashlib, json, os, sys, time
from pathlib import Path
import numpy as np
from PIL import Image

REPO = Path(__file__).resolve().parents[2]
SRC, D = REPO / 'artifacts/orbit_real_v1_360', REPO / 'artifacts/orbit_train_v1_360'
OUT = D / 'ridge_v2'
INDEX = D / 'index_v1c_360.jsonl'
MODEL, REV = 'HuggingFaceTB/SmolVLM2-500M-Video-Instruct', '4cde9d208e19519c36917aa170fffc7e381aa0ad'
PROMPT = 'What is this object? Answer with one word: can, bottle, carton, or other.'
CONDS, VARIANTS = ('rev', 'auto'), ('main', 'carpet', 'box_only', 'no_gripper')
GREY = (128, 128, 128)
ALPHAS = (0.1, 1., 10., 100., 1000., 10000.)
ITEMS = ('chocoemong190_choco', 'chocoemong190_matcha', 'coke250', 'pokeball_soda220_label', 'pokeball_soda220_nolabel')
sha = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()


def rows():
    R = [json.loads(x) for x in INDEX.read_text().splitlines()]
    return [r for r in R if r['split'] != 'excluded' and r['review'] == 'ok']


def square(box):
    x, y, w, h = box
    s = max(int(max(w, h) * 1.8), 160)
    return int(x + w / 2 - s / 2), int(y + h / 2 - s / 2), s


def carpet_square(box, s, gm):
    x, y, w, h = box
    bx0, by0, bx1, by1 = x - 20, y - 20, x + w + 20, y + h + 20
    s = min(s, 360)
    for sy in range(0, 360 - s + 1, 20):
        for sx in range(80, 560 - s + 1, 20):   # 360 copy: carpet only inside the real image (x 80..560), not the grey bands
            if sx < bx1 and sx + s > bx0 and sy < by1 and sy + s > by0:
                continue
            if gm[sy:sy + s, sx:sx + s].mean() < .05:
                return sx, sy, s
    return None


def crops(im, box, gm):
    cut = lambda img, a, b, s: img.crop((a, b, a + s, b + s)).resize((512, 512))   # PIL pads outside with black
    x0, y0, s = square(box)
    out = {'main': cut(im, x0, y0, s)}
    c = carpet_square(box, s, gm)
    out['carpet'] = cut(im, *c) if c else None
    g = np.asarray(im).copy()
    x, y, w, h = box
    m = np.ones(g.shape[:2], bool)
    m[max(y, 0):y + h, max(x, 0):x + w] = False
    bo = g.copy(); bo[m] = GREY
    out['box_only'] = cut(Image.fromarray(bo), x0, y0, s)
    ng = g.copy(); ng[gm] = GREY
    out['no_gripper'] = cut(Image.fromarray(ng), x0, y0, s)
    return out


def extract():
    os.environ.update(HF_HUB_OFFLINE='1', TRANSFORMERS_OFFLINE='1')
    import torch
    from transformers import AutoProcessor, SmolVLMModel
    OUT.mkdir(parents=True, exist_ok=False)          # one run per folder (T5); a rerun needs a new folder/decision
    R = rows()
    gm = np.asarray(Image.open(D / 'gripper_mask_360.png')) > 0
    proc = AutoProcessor.from_pretrained(MODEL, revision=REV, local_files_only=True)
    proc.image_processor.do_image_splitting = False
    proc.image_processor.size = {'longest_edge': 512}
    model = SmolVLMModel.from_pretrained(MODEL, revision=REV, local_files_only=True, dtype=torch.float16).to('cuda').eval()
    model.requires_grad_(False)
    prompt = proc.apply_chat_template([{'role': 'user', 'content': [{'type': 'image'}, {'type': 'text', 'text': PROMPT}]}],
                                      add_generation_prompt=True, tokenize=False)
    F = {f'{c}_{v}': np.full((len(R), 960), np.nan, np.float32) for c in CONDS for v in VARIANTS}
    t0 = time.monotonic()
    (OUT / 'extract.pid').write_text(str(os.getpid()))
    for i, r in enumerate(R):
        im = Image.open(SRC / r['rgb']).convert('RGB')
        for c in CONDS:
            for v, img in crops(im, r[f'box_{c}'], gm).items():
                if img is None:
                    continue
                b = proc(text=prompt, images=[img], return_tensors='pt').to(device='cuda', dtype=torch.float16)
                with torch.inference_mode():
                    F[f'{c}_{v}'][i] = model(**b, use_cache=False).last_hidden_state[0, -1].float().cpu().numpy()
        if (i + 1) % 100 == 0:
            print(f'{i + 1}/{len(R)} {time.monotonic() - t0:.0f}s', flush=True)
    np.savez_compressed(OUT / 'features.npz', keys=np.array([f"{r['lap']}/{r['i']}" for r in R]), **F)
    import transformers
    (OUT / 'extract.json').write_text(json.dumps(dict(
        n=len(R), model=MODEL, revision=REV, hf_cache=os.environ.get('HF_HOME', str(Path.home() / '.cache/huggingface')),
        offline=True, transformers=transformers.__version__, torch=torch.__version__, index_sha256=sha(INDEX),
        features_sha256=sha(OUT / 'features.npz'), peak_mib=round(torch.cuda.max_memory_allocated() / 2 ** 20),
        seconds=round(time.monotonic() - t0), pid=os.getpid()), indent=1))
    print('done', sha(OUT / 'features.npz')[:8])


def fit_ridge(x, y, K, alpha):
    counts = np.bincount(y, minlength=K)
    mean, std = x.mean(0), x.std(0)
    std = np.where(std == 0, 1., std)
    z = (x - mean) / std
    t = 2 * np.eye(K)[y] - 1
    w = len(y) / (K * np.maximum(counts[y], 1))
    xm, ym = np.average(z, 0, w), np.average(t, 0, w)
    a, b = (z - xm) * np.sqrt(w[:, None]), (t - ym) * np.sqrt(w[:, None])
    coef = np.linalg.solve(a.T @ a + alpha * np.eye(a.shape[1]), a.T @ b)   # primal (960 x 960), same solution
    return dict(mean=mean, std=std, coef=coef, intercept=ym - xm @ coef)


def predict(m, x):
    return (((x - m['mean']) / m['std']) @ m['coef'] + m['intercept']).argmax(1)


def bal_acc(y, p, K):
    acc = [float((p[y == k] == k).mean()) for k in range(K) if (y == k).any()]
    return round(float(np.mean(acc)), 3) if acc else None


def choose_alpha(x, y, K, groups):
    """Grouped CV inside the training rows only (T2); balanced accuracy, ties -> larger alpha."""
    best = None
    for a in ALPHAS:
        sc = []
        for g in sorted(set(groups)):
            te = groups == g
            if len(set(y[~te])) < 2 or not te.any():
                continue
            m = fit_ridge(x[~te], y[~te], K, a)
            sc.append(bal_acc(y[te], predict(m, x[te]), K))
        s = float(np.mean([v for v in sc if v is not None])) if sc else 0.
        if best is None or s >= best[1]:
            best = (a, s)
    return best[0], round(best[1], 3)


def score(R, Z, cond, tr, te, fn, names, groups, extra_rows=True):
    """Train on main crops of rows tr (alpha by grouped CV), score rows te on every variant + strata/T4 splits."""
    K = len(names)
    y = np.array([names.index(fn(r)) for r in R])
    X = Z[f'{cond}_main'].astype(np.float64)
    alpha, cv = choose_alpha(X[tr], y[tr], K, groups[tr])
    m = fit_ridge(X[tr], y[tr], K, alpha)
    out = dict(classes=names, chance=round(1 / K, 3), alpha=alpha, cv_bal_acc=cv, train_n=int(tr.sum()))
    for v in VARIANTS:
        ok = te & np.isfinite(Z[f'{cond}_{v}']).all(1)
        p = predict(m, Z[f'{cond}_{v}'][ok].astype(np.float64))
        cm = np.zeros((K, K), int)
        for a, b in zip(y[ok], p):
            cm[a, b] += 1
        out[v] = dict(n=int(ok.sum()), acc=round(float((p == y[ok]).mean()), 3) if ok.any() else None,
                      bal_acc=bal_acc(y[ok], p, K), confusion=cm.tolist())
    if extra_rows:
        p = predict(m, X[te])
        hit = p == y[te]
        Rt = [r for r, t in zip(R, te) if t]
        def split_by(key):
            d = {}
            for r, h in zip(Rt, hit):
                d.setdefault(str(key(r)), []).append(int(h))
            return {k: dict(n=len(v), acc=round(sum(v) / len(v), 3)) for k, v in sorted(d.items())}
        out['by_view'] = split_by(lambda r: r['view'])
        out['by_auto_src'] = split_by(lambda r: r['box_auto_src'])
        out['by_user_edited'] = split_by(lambda r: r['box_edited'])
        out['by_lap'] = split_by(lambda r: r['label'])
    return out


def carpet_only(R, Z, cond, tr, te, fn, names, groups):
    """T3 first line: train AND test on carpet crops (no object) -> above chance = background differs per class."""
    ok_tr, ok_te = tr & np.isfinite(Z[f'{cond}_carpet']).all(1), te & np.isfinite(Z[f'{cond}_carpet']).all(1)
    K = len(names)
    y = np.array([names.index(fn(r)) for r in R])
    X = Z[f'{cond}_carpet'].astype(np.float64)
    alpha, _ = choose_alpha(X[ok_tr], y[ok_tr], K, groups[ok_tr])
    m = fit_ridge(X[ok_tr], y[ok_tr], K, alpha)
    p = predict(m, X[ok_te])
    return dict(n=int(ok_te.sum()), acc=round(float((p == y[ok_te]).mean()), 3), bal_acc=bal_acc(y[ok_te], p, K),
                chance=round(1 / K, 3), alpha=alpha)


def fit():
    t0 = time.monotonic()
    R = rows()
    Z = np.load(OUT / 'features.npz')
    assert list(Z['keys']) == [f"{r['lap']}/{r['i']}" for r in R], 'index changed since extraction'
    pose = lambda r: 'standing' if r['orientation'] == 'standing' else 'lying'
    item = lambda r: r['item']
    label = lambda r: r['label']
    sector_only = np.array([str(int(r['angle_deg'] % 360 // 60)) for r in R])
    lap = np.array([r['lap'] for r in R])
    it = np.array([r['item'] for r in R])
    st = np.array([pose(r) == 'standing' for r in R])
    sp = np.array([r['split'] for r in R])
    res = dict(note='one lap per label, same room/carpet/gripper/day, no crushed items: NOT real performance',
               index_sha256=sha(INDEX), features_sha256=sha(OUT / 'features.npz'))
    for cond in CONDS:
        C = res[cond] = {}
        # T1 (i) item, standing <-> lying. Inner CV groups: 60-deg sector index across the training laps.
        C['T1_item_standing_to_lying'] = score(R, Z, cond, st, ~st, item, list(ITEMS), sector_only)
        C['T1_item_lying_to_standing'] = score(R, Z, cond, ~st, st, item, list(ITEMS), sector_only)
        C['T1_carpet_item_standing_to_lying'] = carpet_only(R, Z, cond, st, ~st, item, list(ITEMS), sector_only)
        # T1 (ii) pose, leave one item out; inner CV = leave one of the remaining items out.
        lo = {}
        for held in ITEMS:
            te = it == held
            lo[held] = score(R, Z, cond, ~te, te, pose, ['lying', 'standing'], it)
            lo[held]['carpet_only'] = carpet_only(R, Z, cond, ~te, te, pose, ['lying', 'standing'], it)
        C['T1_pose_leave_item_out'] = lo
        # T2 within lap (reference only): train split -> val split once; inner CV = leave one 60-deg sector out.
        tr, va = sp == 'train', sp == 'val'
        C['T2_within_lap'] = {}
        for task, fn in (('item', item), ('pose', pose), ('label', label)):
            names = sorted({fn(r) for r in R})
            C['T2_within_lap'][task] = score(R, Z, cond, tr, va, fn, names, sector_only)
            C['T2_within_lap'][task]['carpet_only'] = carpet_only(R, Z, cond, tr, va, fn, names, sector_only)
    res['seconds'] = round(time.monotonic() - t0)
    (OUT / 'results.json').write_text(json.dumps(res, indent=1, ensure_ascii=False))
    report(res)


def report(res):
    L = ['# 실물 원주 인식 기준선 v2 결과', '', f"- {res['note']}", f"- index {res['index_sha256'][:8]}, features {res['features_sha256'][:8]}, fit {res['seconds']} s", '']
    for cond in CONDS:
        C = res[cond]
        L += [f'## 상자 조건 {cond} ({"사용자 검토 상자 = 상한" if cond == "rev" else "자동 상자 v2 = 실사용에 가까움"})', '']
        L += ['| 시험 | 카펫만(학습·시험 모두 카펫) | main | carpet(main 모델) | box_only | no_gripper | 우연 |', '|---|---|---|---|---|---|---|']
        def line(name, s, co):
            f = lambda v: f"{s[v]['acc']} (bal {s[v]['bal_acc']}, n {s[v]['n']})"
            L.append(f"| {name} | {co['acc']} (bal {co['bal_acc']}) | {f('main')} | {f('carpet')} | {f('box_only')} | {f('no_gripper')} | {s['chance']} |")
        line('T1 품목 세움→눕힘', C['T1_item_standing_to_lying'], C['T1_carpet_item_standing_to_lying'])
        s = C['T1_item_lying_to_standing']
        L.append(f"| T1 품목 눕힘→세움 | - | {s['main']['acc']} (bal {s['main']['bal_acc']}) | {s['carpet']['acc']} | {s['box_only']['acc']} | {s['no_gripper']['acc']} | {s['chance']} |")
        for held, s in C['T1_pose_leave_item_out'].items():
            line(f'T1 자세, {held} 빼고', s, s['carpet_only'])
        for task, s in C['T2_within_lap'].items():
            line(f'T2 같은 바퀴 {task} (참고)', s, s['carpet_only'])
        L += ['', '보는 각도 층별 main 정답률 (T1 품목 세움→눕힘 / 눕힘→세움):', '']
        for k in ('T1_item_standing_to_lying', 'T1_item_lying_to_standing'):
            L.append(f"- {k}: " + ', '.join(f"{v}: {d['acc']} (n {d['n']})" for v, d in C[k]['by_view'].items()))
            L.append(f"  - 자동 상자 출처: " + ', '.join(f"{v}: {d['acc']} (n {d['n']})" for v, d in C[k]['by_auto_src'].items()))
            L.append(f"  - 사용자 수정 여부: " + ', '.join(f"{v}: {d['acc']} (n {d['n']})" for v, d in C[k]['by_user_edited'].items()))
            L.append(f"  - 라벨별: " + ', '.join(f"{v}: {d['acc']}" for v, d in C[k]['by_lap'].items()))
        L.append('')
    (OUT / 'RESULTS.md').write_text('\n'.join(L) + '\n')
    print('\n'.join(L))


if __name__ == '__main__':
    {'extract': extract, 'fit': fit, 'report': lambda: report(json.loads((OUT / 'results.json').read_text()))}[sys.argv[1]]()
