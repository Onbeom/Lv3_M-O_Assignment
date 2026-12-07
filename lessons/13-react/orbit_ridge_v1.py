#!/usr/bin/env python3
"""Real orbit recognition baseline v1 (ORBIT_TRAIN_PLAN_V1.md). Run only after review approval.

    ~/IsaacLab/.venv/bin/python lessons/13-react/orbit_ridge_v1.py extract   # GPU, SmolVLM2-500M FP16 frozen
    python3 lessons/13-react/orbit_ridge_v1.py fit                            # CPU, ridge + evaluation

Input: artifacts/orbit_train_v1/index_v1.jsonl (train/val rows with a depth box). Originals are only read.
Crop: square around the box centre, side = max(w, h) * 1.8 (>= 160 px), black outside the image, resized to 512.
Variants (same frames): main crop; (a) carpet: same-size square that does not touch the dilated box and has < 5 %
gripper; (b) box_only: main crop with everything outside the box painted grey; (c) no_gripper: main crop with the
fixed gripper mask painted grey. Feature = last-token hidden state (960), same as the WaRP baseline.
Ridge: class-balanced, alpha 1, standardised (same maths as sim/recycle_synth/external_ridge.py, K classes).
Scores are same-lap angle interpolation on one room/carpet/gripper: NOT real performance.
"""
import hashlib, json, os, sys, time
from pathlib import Path
import numpy as np
from PIL import Image

REPO = Path(__file__).resolve().parents[2]
SRC, D = REPO / 'artifacts/orbit_real_v1', REPO / 'artifacts/orbit_train_v1'
OUT = D / 'ridge_v1'
MODEL, REV = 'HuggingFaceTB/SmolVLM2-500M-Video-Instruct', '4cde9d208e19519c36917aa170fffc7e381aa0ad'
PROMPT = 'What is this object? Answer with one word: can, bottle, carton, or other.'
VARIANTS = ('main', 'carpet', 'box_only', 'no_gripper')
GREY = (128, 128, 128)
TASKS = {'item': lambda r: r['item'], 'pose': lambda r: 'standing' if r['orientation'] == 'standing' else 'lying',
         'label': lambda r: r['label']}


def rows():
    R = [json.loads(x) for x in (D / 'index_v1.jsonl').read_text().splitlines()]
    return [r for r in R if r['split'] in ('train', 'val') and r['box']]


def square(box, W=640, H=480):
    x, y, w, h = box
    s = max(int(max(w, h) * 1.8), 160)
    cx, cy = x + w / 2, y + h / 2
    return int(cx - s / 2), int(cy - s / 2), s


def carpet_square(box, s, gm):
    x, y, w, h = box
    bx0, by0, bx1, by1 = x - 20, y - 20, x + w + 20, y + h + 20
    for sy in range(0, 480 - min(s, 480) + 1, 20):
        for sx in range(0, 640 - min(s, 640) + 1, 20):
            if sx < bx1 and sx + s > bx0 and sy < by1 and sy + s > by0:
                continue
            if gm[sy:sy + s, sx:sx + s].mean() < .05:
                return sx, sy
    return None


def crops(r, gm):
    im = Image.open(SRC / r['rgb']).convert('RGB')
    x0, y0, s = square(r['box'])
    cut = lambda img, a, b: img.crop((a, b, a + s, b + s)).resize((512, 512))   # PIL pads outside with black
    out = {'main': cut(im, x0, y0)}
    c = carpet_square(r['box'], s, gm)
    out['carpet'] = cut(im, *c) if c else None
    g = np.asarray(im).copy()
    x, y, w, h = r['box']
    m = np.ones(g.shape[:2], bool); m[y:y + h, x:x + w] = False
    bo = g.copy(); bo[m] = GREY
    out['box_only'] = cut(Image.fromarray(bo), x0, y0)
    ng = g.copy(); ng[gm] = GREY
    out['no_gripper'] = cut(Image.fromarray(ng), x0, y0)
    return out


def extract():
    import torch
    from transformers import AutoProcessor, SmolVLMModel
    os.environ.update(HF_HUB_OFFLINE='1', TRANSFORMERS_OFFLINE='1')
    OUT.mkdir(parents=True, exist_ok=False)          # one run per folder; a rerun needs a new folder/decision
    R = rows()
    gm = np.asarray(Image.open(D / 'gripper_mask.png')) > 0
    proc = AutoProcessor.from_pretrained(MODEL, revision=REV, local_files_only=True)
    proc.image_processor.do_image_splitting = False
    proc.image_processor.size = {'longest_edge': 512}
    model = SmolVLMModel.from_pretrained(MODEL, revision=REV, local_files_only=True, dtype=torch.float16).to('cuda').eval()
    model.requires_grad_(False)
    prompt = proc.apply_chat_template([{'role': 'user', 'content': [{'type': 'image'}, {'type': 'text', 'text': PROMPT}]}],
                                      add_generation_prompt=True, tokenize=False)
    F = {v: np.full((len(R), 960), np.nan, np.float32) for v in VARIANTS}
    t0 = time.monotonic()
    for i, r in enumerate(R):
        for v, img in crops(r, gm).items():
            if img is None:
                continue
            b = proc(text=prompt, images=[img], return_tensors='pt').to(device='cuda', dtype=torch.float16)
            with torch.inference_mode():
                F[v][i] = model(**b, use_cache=False).last_hidden_state[0, -1].float().cpu().numpy()
        if (i + 1) % 100 == 0:
            print(f'{i + 1}/{len(R)} {time.monotonic() - t0:.0f}s', flush=True)
    np.savez_compressed(OUT / 'features.npz', keys=np.array([f"{r['lap']}/{r['i']}" for r in R]), **F)
    (OUT / 'extract.json').write_text(json.dumps(dict(
        n=len(R), model=MODEL, revision=REV, index_sha256=hashlib.sha256((D / 'index_v1.jsonl').read_bytes()).hexdigest(),
        peak_mib=torch.cuda.max_memory_allocated() / 2 ** 20, seconds=time.monotonic() - t0), indent=1))


def fit_ridge(x, y, K):
    counts = np.bincount(y, minlength=K)
    mean, std = x.mean(0), x.std(0)
    std = np.where(std == 0, 1., std)
    z = (x - mean) / std
    t = 2 * np.eye(K)[y] - 1
    w = len(y) / (K * counts[y])
    xm, ym = np.average(z, 0, w), np.average(t, 0, w)
    a, b = (z - xm) * np.sqrt(w[:, None]), (t - ym) * np.sqrt(w[:, None])
    coef = a.T @ np.linalg.solve(a @ a.T + np.eye(len(y)), b)
    return dict(mean=mean, std=std, coef=coef, intercept=ym - xm @ coef)


def predict(m, x):
    return (((x - m['mean']) / m['std']) @ m['coef'] + m['intercept']).argmax(1)


def fit():
    R = rows()
    Z = np.load(OUT / 'features.npz')
    assert list(Z['keys']) == [f"{r['lap']}/{r['i']}" for r in R], 'index changed since extraction'
    tr = np.array([r['split'] == 'train' for r in R])
    res = {}
    for task, fn in TASKS.items():
        names = sorted({fn(r) for r in R})
        y = np.array([names.index(fn(r)) for r in R])
        m = fit_ridge(Z['main'][tr].astype(np.float64), y[tr], len(names))
        res[task] = dict(classes=names, chance=round(1 / len(names), 3))
        for v in VARIANTS:
            ok = ~tr & np.isfinite(Z[v]).all(1)
            p = predict(m, Z[v][ok].astype(np.float64))
            cm = np.zeros((len(names), len(names)), int)
            for a, b in zip(y[ok], p):
                cm[a, b] += 1
            res[task][v] = dict(n=int(ok.sum()), acc=round(float((p == y[ok]).mean()), 3), confusion=cm.tolist())
        per_lap = {}
        ok = ~tr
        p = predict(m, Z['main'][ok].astype(np.float64))
        for r, a, b in zip([r for r, t in zip(R, tr) if not t], y[ok], p):
            per_lap.setdefault(r['lap'], []).append(int(a == b))
        res[task]['main_per_lap'] = {k: round(sum(v) / len(v), 3) for k, v in per_lap.items()}
    res['note'] = 'val = 6x6 deg blocks of the SAME lap (angle interpolation), one room/carpet/gripper: not real performance'
    res['train_n'], res['val_n'] = int(tr.sum()), int((~tr).sum())
    (OUT / 'results.json').write_text(json.dumps(res, indent=1, ensure_ascii=False))
    for task in TASKS:
        print(task, 'chance', res[task]['chance'], {v: res[task][v]['acc'] for v in VARIANTS})


if __name__ == '__main__':
    {'extract': extract, 'fit': fit}[sys.argv[1]]()
