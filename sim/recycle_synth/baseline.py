#!/usr/bin/env python3
"""합성 데이터로 물품 판별·위치 기준선 3가지 (로봇 없이, 오프라인).

(a) zero-shot: SmolVLM2-500M에 영어 질문 → 다음 토큰 점수로 can/bottle/carton/other 중 고름(물체 잘라낸 사진)
(b) 고정 특징 + 작은 출력층: 같은 forward의 마지막 토큰(960) 또는 영상 토큰 4×4 격자(16×960, 32층)
      → 선형 / 작은 MLP로 종류 분류(물체 사진), 위치 회귀(전체 사진 320폭 + 찾을 종류)
(c) 깊이 규칙: 물체 마스크(정답 마스크 사용) 안 깊이 점들의 높이·폭으로 종류 판정, 위치 = 깊이 점 중앙

SmolVLM 설정은 learning/policy.py와 같다(do_image_splitting=False, longest_edge 512 → 영상 토큰 64개).

실행(PC, Isaac 렌더와 동시에 돌리지 않음):
  cd ~/waffle-mpx-lyrical && HF_HUB_OFFLINE=1 ~/IsaacLab/.venv/bin/python sim/recycle_synth/baseline.py extract ~/recycle_synth_data/v1
  ~/IsaacLab/.venv/bin/python sim/recycle_synth/baseline.py report ~/recycle_synth_data/v1     # 표 → v1/results.md
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
MODEL = 'HuggingFaceTB/SmolVLM2-500M-Video-Instruct'
REV = '4cde9d208e19519c36917aa170fffc7e381aa0ad'
CLS4 = ('can', 'pet', 'pack', 'other')
NAME = {'can': 'aluminum can', 'pet': 'plastic bottle', 'pack': 'paper milk carton'}
REF_H = {'can': .134, 'pet': .210, 'pack': .095}
REF_W = {'can': (.040, .068), 'pet': (.052, .080), 'pack': (.045, .090)}   # 보이는 폭 허용 범위(대각선 포함)
H_TOL = .015                                                                # policy lab 전략 B와 같은 높이 허용 오차
ASK_CROP = 'What is this object? Answer with one word: can, bottle, carton, or other.'
ASK_FIND = 'Where is the {}?'
MIN_PX, MIN_H, MIN_VIS = 250, 20, .4


# ---------------------------------------------------------------- 표본 목록
def load_rows(root):
    return [json.loads(l) for l in (root / 'labels.jsonl').read_text().splitlines()]


def vis_ratio(o):
    if not o.get('bbox2d') or not o.get('bbox2d_proj'):
        return 0.
    x0, y0, x1, y1 = o['bbox2d_proj']
    cx0, cy0, cx1, cy1 = max(x0, 0), max(y0, 0), min(x1, 640), min(y1, 480)
    a = max(cx1 - cx0, 1) * max(cy1 - cy0, 1)
    b = (o['bbox2d'][2] - o['bbox2d'][0]) * (o['bbox2d'][3] - o['bbox2d'][1])
    return min(1., b / a)


def frame_conds(r):
    return dict(dark=r['mean_rgb'] < 90, bright=r['mean_rgb'] > 170, textured_floor=r['floor']['kind'] != 'solid',
                floor=r['floor']['kind'], partitions=r['n_partitions'] > 0,
                has_distractor=any(o['kind'] == 'distractor' for o in r['objects']),
                has_stand=any(o['kind'] == 'stand' for o in r['objects']))


def crop_samples(rows):
    out = []
    for fi, r in enumerate(rows):
        fc = frame_conds(r)
        for k, o in enumerate(r['objects']):
            if o['kind'] not in ('target', 'distractor') or not o['bbox2d']:
                continue
            h = o['bbox2d'][3] - o['bbox2d'][1]
            vr = vis_ratio(o)
            if o['visible_px'] < MIN_PX or h < MIN_H or vr < MIN_VIS:
                continue
            y = o['cls'] if o['kind'] == 'target' else 'other'
            c = dict(fc, crushed=o.get('state') == 'crushed', stand=o.get('placement') == 'stand', lying=bool(o.get('lying')),
                     color_shift=bool(o.get('color_shift')), size_big=abs(o.get('dh_mm', 0)) > 10,
                     occluded=vr < .8, dist=o['center_cam'][2], distractor_obj=o['kind'] == 'distractor',
                     dtype=o['cls'] if o['kind'] == 'distractor' else None, crush_mode=o.get('crush_mode'))
            out.append(dict(frame=fi, id=r['id'], k=k, y=CLS4.index(y), bbox=o['bbox2d'], cond=c,
                            center=o['center_cam'], top=o.get('top_above_support_m')))
    return out


def find_samples(rows):
    """전체 사진 위치 질의: 프레임에 그 종류가 하나만 보이면 질의 1개."""
    out = []
    for fi, r in enumerate(rows):
        fc = frame_conds(r)
        vis = [(k, o) for k, o in enumerate(r['objects']) if o['kind'] in ('target', 'distractor')
               and o['visible_px'] >= MIN_PX and o['bbox2d'] and (o['bbox2d'][3] - o['bbox2d'][1]) >= MIN_H]
        for cls in ('can', 'pet', 'pack'):
            same = [(k, o) for k, o in enumerate(r['objects']) if o['kind'] == 'target' and o['cls'] == cls]
            if len(same) != 1:
                continue
            k, o = same[0]
            if o['visible_px'] < MIN_PX or vis_ratio(o) < MIN_VIS:
                continue
            others = [oo['center_cam'] for kk, oo in vis if kk != k]
            c = dict(fc, crushed=o.get('state') == 'crushed', stand=o.get('placement') == 'stand', lying=bool(o.get('lying')),
                     color_shift=bool(o.get('color_shift')), size_big=abs(o.get('dh_mm', 0)) > 10, dist=o['center_cam'][2],
                     occluded=vis_ratio(o) < .8)
            out.append(dict(frame=fi, id=r['id'], k=k, q=('can', 'pet', 'pack').index(cls), center=o['center_cam'],
                            others=others, cond=c))
    return out


# ---------------------------------------------------------------- SmolVLM 특징
class VLM:
    def __init__(self, device='cuda'):
        import torch
        from transformers import AutoProcessor, SmolVLMForConditionalGeneration
        self.torch = torch
        self.proc = AutoProcessor.from_pretrained(MODEL, revision=REV)
        self.proc.image_processor.do_image_splitting = False
        self.proc.image_processor.size = {'longest_edge': 512}
        self.model = SmolVLMForConditionalGeneration.from_pretrained(MODEL, revision=REV, dtype=torch.float16).to(device).eval()
        self.device = device
        self.img_tok = self.model.config.image_token_id
        tok = self.proc.tokenizer
        words = {'can': ['can', 'Can', 'CAN', 'tin', 'Tin', 'soda', 'Soda'],
                 'pet': ['bottle', 'Bottle', 'plastic', 'Plastic'],
                 'pack': ['carton', 'Carton', 'milk', 'Milk', 'box', 'Box', 'paper', 'Paper'],
                 'other': ['other', 'Other', 'cup', 'Cup', 'mug', 'Mug', 'jar', 'Jar']}
        self.cand = {}
        for c, ws in words.items():
            ids = set()
            for w in ws:
                for v in (w, ' ' + w):
                    t = tok(v, add_special_tokens=False)['input_ids']
                    if t:
                        ids.add(t[0])
            self.cand[c] = sorted(ids)

    def run(self, images, texts):
        """→ last [B,960], grid32 [B,16,960], grid16 [B,16,960], zero-shot 점수 [B,4]."""
        torch = self.torch
        prompts = [self.proc.apply_chat_template([{'role': 'user', 'content': [{'type': 'image'}, {'type': 'text', 'text': t}]}],
                                                 add_generation_prompt=True, tokenize=False) for t in texts]
        self.proc.tokenizer.padding_side = 'left'
        b = self.proc(text=prompts, images=[[im] for im in images], return_tensors='pt', padding=True).to(self.device)
        with torch.inference_mode():
            out = self.model(**b.to(dtype=torch.float16), use_cache=False, output_hidden_states=True)
        hs = out.hidden_states
        last = hs[-1][:, -1].float()
        logits = out.logits[:, -1].float()
        zs = torch.stack([logits[:, ids].max(1).values for ids in self.cand.values()], 1)
        grids = []
        for L in (32, 16):
            g = []
            for i in range(len(images)):
                pos = (b['input_ids'][i] == self.img_tok).nonzero().flatten()
                side = int(round(len(pos) ** .5))
                t = hs[L][i, pos].float().reshape(4, side // 4, 4, side // 4, -1).mean((1, 3)).reshape(16, -1)
                g.append(t)
            grids.append(torch.stack(g))
        return last.cpu().numpy(), grids[0].cpu().numpy(), grids[1].cpu().numpy(), zs.cpu().numpy()

    def generate(self, image, text, n=6):
        torch = self.torch
        p = self.proc.apply_chat_template([{'role': 'user', 'content': [{'type': 'image'}, {'type': 'text', 'text': text}]}],
                                          add_generation_prompt=True, tokenize=False)
        b = self.proc(text=p, images=[image], return_tensors='pt').to(self.device)
        with torch.inference_mode():
            g = self.model.generate(**b.to(dtype=torch.float16), max_new_tokens=n, do_sample=False)
        return self.proc.batch_decode(g[:, b['input_ids'].shape[1]:], skip_special_tokens=True)[0].strip()


def square_crop(img, bbox, margin=.25):
    from PIL import Image
    x0, y0, x1, y1 = bbox
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    s = max(x1 - x0, y1 - y0) * (1 + 2 * margin)
    s = max(s, 32)
    box = (int(round(cx - s / 2)), int(round(cy - s / 2)), int(round(cx + s / 2)), int(round(cy + s / 2)))
    out = Image.new('RGB', (box[2] - box[0], box[3] - box[1]), (0, 0, 0))
    out.paste(img.crop((max(box[0], 0), max(box[1], 0), min(box[2], img.width), min(box[3], img.height))),
              (max(-box[0], 0), max(-box[1], 0)))
    return out


def extract(root, bs=16, gen_n=60):
    from PIL import Image
    rows = load_rows(root)
    cs, fs = crop_samples(rows), find_samples(rows)
    print(f'물체 사진 {len(cs)}개, 위치 질의 {len(fs)}개', flush=True)
    vlm = VLM()
    feat = root / 'feats'
    feat.mkdir(exist_ok=True)
    t0 = time.time()
    # 물체 사진
    LAST, G32, G16, ZS = [], [], [], []
    cache = {}

    def img(i):
        if i not in cache:
            cache.clear()
            cache[i] = Image.open(root / 'frames' / f'{rows[i]["id"]}_rgb.jpg').convert('RGB')
        return cache[i]
    for s in range(0, len(cs), bs):
        chunk = cs[s:s + bs]
        ims = [square_crop(img(c['frame']), c['bbox']) for c in chunk]
        a, g, g2, z = vlm.run(ims, [ASK_CROP] * len(ims))
        LAST.append(a.astype(np.float16)); G32.append(g.astype(np.float16)); G16.append(g2.astype(np.float16)); ZS.append(z)
        if (s // bs) % 50 == 0:
            print(f'  물체 {s + len(chunk)}/{len(cs)}  {(time.time() - t0) / (s + len(chunk)) * 1000:.1f} ms/장', flush=True)
    np.savez(feat / 'crops.npz', last=np.concatenate(LAST), grid32=np.concatenate(G32), grid16=np.concatenate(G16),
             zs=np.concatenate(ZS), y=np.array([c['y'] for c in cs]), frame=np.array([c['frame'] for c in cs]))
    (feat / 'crops.json').write_text(json.dumps(cs))
    # 자유 생성 확인(일부)
    rng = np.random.default_rng(0)
    gen = []
    for j in rng.choice(len(cs), min(gen_n, len(cs)), replace=False):
        c = cs[int(j)]
        gen.append(dict(i=int(j), y=CLS4[c['y']], text=vlm.generate(square_crop(img(c['frame']), c['bbox']), ASK_CROP)))
    (feat / 'crops_generate.json').write_text(json.dumps(gen, indent=1))
    # 전체 사진(실행 때처럼 가로 320으로 줄임)
    t0 = time.time()
    LAST, G32 = [], []
    for s in range(0, len(fs), bs):
        chunk = fs[s:s + bs]
        ims = [img(c['frame']).resize((320, 240), Image.BILINEAR) for c in chunk]
        a, g, _, _ = vlm.run(ims, [ASK_FIND.format(NAME[('can', 'pet', 'pack')[c['q']]]) for c in chunk])
        LAST.append(a.astype(np.float16)); G32.append(g.astype(np.float16))
        if (s // bs) % 50 == 0:
            print(f'  위치 {s + len(chunk)}/{len(fs)}  {(time.time() - t0) / (s + len(chunk)) * 1000:.1f} ms/장', flush=True)
    np.savez(feat / 'find.npz', last=np.concatenate(LAST), grid32=np.concatenate(G32),
             q=np.array([c['q'] for c in fs]), xz=np.array([[c['center'][0], c['center'][2]] for c in fs]),
             frame=np.array([c['frame'] for c in fs]))
    (feat / 'find.json').write_text(json.dumps(fs))
    print('저장', feat)


# ---------------------------------------------------------------- (c) 깊이 규칙
def depth_points(root, row, k, noise_rng=None):
    import cv2
    d = cv2.imread(str(root / 'frames' / f'{row["id"]}_depth.png'), -1).astype(np.float32) / 1000
    m = cv2.imread(str(root / 'frames' / f'{row["id"]}_mask.png'), -1)
    v, u = np.nonzero((m == k + 1) & (d > 0))
    z = d[v, u]
    if noise_rng is not None:   # D435 비슷한 잡음: σ = 1 mm + 2 mm·z², 가장자리 2 px는 버림
        er = cv2.erode((m == k + 1).astype(np.uint8), np.ones((5, 5), np.uint8))
        keep = er[v, u] > 0
        v, u, z = v[keep], u[keep], z[keep]
        z = z + noise_rng.normal(0, 1, len(z)) * (.001 + .002 * z ** 2)
    fx = fy = 457.6
    X, Y = (u - 320) * z / fx, (v - 240) * z / fy
    # 로봇이 아는 고정 외부 파라미터(수평 카메라, 높이 0.0875 m) — 장마다 흔들림은 모른다고 가정
    return np.stack([X, Y, z], 1), np.stack([z, -X, .0875 - Y], 1)   # 카메라, 세계(앞, 왼쪽, 위)


def rule_measure(root, rows, samples, noise=False):
    rng = np.random.default_rng(0) if noise else None
    out = []
    for s in samples:
        pc, pw = depth_points(root, rows[s['frame']], s['k'], rng)
        if len(pw) < 30:
            out.append(None)
            continue
        h = np.percentile(pw[:, 2], 99.5) - np.percentile(pw[:, 2], .5)
        w = np.percentile(pc[:, 0], 99) - np.percentile(pc[:, 0], 1)
        ctr = np.median(pc, 0)
        ctr[2] += w / 2 * .8     # 앞면 → 중심(대략 반지름만큼 뒤)
        out.append(dict(h=float(h), w=float(w), ctr=ctr.tolist(), n=len(pw), zero_frac=0.))
    return out


def rule_class(m, use_width=True):
    """높이(±15 mm) [+ 보이는 폭] → 0..2 종류, 3 = 해당 없음(other/보류)."""
    if m is None:
        return 3
    best, bd = 3, 9
    for i, c in enumerate(('can', 'pet', 'pack')):
        dh = abs(m['h'] - REF_H[c])
        if dh <= H_TOL and dh < bd and (not use_width or REF_W[c][0] <= m['w'] <= REF_W[c][1]):
            best, bd = i, dh
    return best


# ---------------------------------------------------------------- (b) 작은 출력층
def fit(Xtr, ytr, Xte, kind, task, epochs=60, seed=0):
    import torch
    from torch import nn
    torch.manual_seed(seed)
    dev = 'cuda'
    Xtr = torch.tensor(Xtr, dtype=torch.float32)
    Xte = torch.tensor(Xte, dtype=torch.float32)
    mu, sd = Xtr.mean(0), Xtr.std(0) + 1e-4
    Xtr, Xte = ((Xtr - mu) / sd).to(dev), ((Xte - mu) / sd).to(dev)
    out = 4 if task == 'cls' else 2
    ytr = torch.tensor(ytr, dtype=torch.long if task == 'cls' else torch.float32, device=dev)
    D = Xtr.shape[1]
    if kind == 'linear':
        net = nn.Linear(D, out)
        wd = 1e-2
    else:
        net = nn.Sequential(nn.Dropout(.2), nn.Linear(D, 256), nn.SiLU(), nn.Dropout(.1), nn.Linear(256, out))
        wd = 1e-2
    net = net.to(dev)
    opt = torch.optim.AdamW(net.parameters(), lr=1e-3, weight_decay=wd)
    n = len(Xtr)
    steps = epochs * max(1, n // 128)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, steps)
    if task == 'cls':
        cnt = torch.bincount(ytr, minlength=4).float()
        wcls = (cnt.sum() / (4 * cnt.clamp(min=1)))
    for _ in range(epochs):
        net.train()
        perm = torch.randperm(n, device=dev)
        for i in range(0, n, 128):
            idx = perm[i:i + 128]
            p = net(Xtr[idx])
            if task == 'cls':
                loss = nn.functional.cross_entropy(p, ytr[idx], weight=wcls)
            else:
                loss = nn.functional.smooth_l1_loss(p, ytr[idx], beta=.05)
            opt.zero_grad(); loss.backward(); opt.step(); sched.step()
    net.eval()
    with torch.no_grad():
        p = torch.cat([net(Xte[i:i + 1024]) for i in range(0, len(Xte), 1024)])
    return p.argmax(1).cpu().numpy() if task == 'cls' else p.cpu().numpy()


def crop_X(z, kind):
    if kind == 'last':
        return z['last'].astype(np.float32)
    return z['grid32'].reshape(len(z['grid32']), -1).astype(np.float32)


def find_X(z, kind):
    q = np.eye(3, dtype=np.float32)[z['q']]
    base = z['last'].astype(np.float32) if kind == 'last' else z['grid32'].reshape(len(z['grid32']), -1).astype(np.float32)
    if kind == 'grid':   # 격자는 질문과 무관(영상 토큰이 글보다 앞) → 찾을 종류를 곱해 넣음
        base = np.concatenate([base * q[:, i:i + 1] for i in range(3)], 1)
    return np.concatenate([base, q * 10], 1)


# ---------------------------------------------------------------- 보고
COND_ROWS = [('전체', lambda c: True), ('멀쩡함', lambda c: not c['crushed']), ('찌그러짐', lambda c: c['crushed']),
             ('받침대 위', lambda c: c['stand']), ('바닥', lambda c: not c['stand']), ('누움', lambda c: c['lying']),
             ('색 바뀜', lambda c: c['color_shift']), ('크기 ±10~20 mm', lambda c: c['size_big']),
             ('방해물 있는 장면', lambda c: c['has_distractor']), ('가려짐 20~60 %', lambda c: c['occluded']),
             ('어두움', lambda c: c['dark']), ('밝음', lambda c: c['bright']), ('질감 바닥', lambda c: c['textured_floor']),
             ('칸막이 있음', lambda c: c['partitions']), ('거리 < 0.6 m', lambda c: c['dist'] < .6),
             ('거리 > 1.0 m', lambda c: c['dist'] > 1.0)]


def pct(x):
    return f'{100 * x:.0f}' if x == x else '-'


def report(root, epochs=60):
    rows = load_rows(root)
    feat = root / 'feats'
    cs = json.loads((feat / 'crops.json').read_text())
    zc = np.load(feat / 'crops.npz')
    fs = json.loads((feat / 'find.json').read_text())
    zf = np.load(feat / 'find.npz')
    y = zc['y']
    test = np.array([r % 5 == 0 for r in zc['frame']])
    md = []
    md.append(f'# 분리수거 합성 데이터 기준선 ({root.name})\n')
    nt = sum(1 for c in cs if c['y'] < 3)
    md.append(f'- 장면 {len(rows)}장, 물체 사진 {len(cs)}개(물품 {nt}, 방해물 {len(cs) - nt}), 위치 질의 {len(fs)}개. '
              f'시험 = 장 번호 % 5 == 0 (20 %), 나머지 학습. 정확도 %, 4종(can·pet·pack·other).\n')
    # ---- 예측 모음
    preds = {}
    preds['(a) zero-shot'] = zc['zs'].argmax(1)
    for fk in ('last', 'grid'):
        X = crop_X(zc, fk)
        for hk in ('linear', 'mlp'):
            p = np.full(len(y), -1)
            p[test] = fit(X[~test], y[~test], X[test], hk, 'cls', epochs)
            preds[f'(b) {fk}+{hk}'] = p
            print('fit', fk, hk, (p[test] == y[test]).mean(), flush=True)
    meas = rule_measure(root, rows, cs)
    meas_n = rule_measure(root, rows, cs, noise=True)
    preds['(c) 높이만'] = np.array([rule_class(m, False) for m in meas])
    preds['(c) 높이+폭'] = np.array([rule_class(m, True) for m in meas])
    preds['(c) 높이+폭, 깊이 잡음'] = np.array([rule_class(m, True) for m in meas_n])
    # ---- 조건별 표(시험 장만)
    names = list(preds)
    md.append('\n## 1. 조건별 종류 판별 정확도 (물품만, 시험 장)\n')
    md.append('| 조건 | n | ' + ' | '.join(names) + ' |')
    md.append('|---|---|' + '---|' * len(names))
    for title, f in COND_ROWS:
        sel = np.array([test[i] and y[i] < 3 and f(c['cond']) for i, c in enumerate(cs)])
        if sel.sum() == 0:
            continue
        md.append(f'| {title} | {sel.sum()} | ' + ' | '.join(pct((preds[n][sel] == y[sel]).mean()) for n in names) + ' |')
    # 방해물 → other로 거르는 비율, 물품을 other로 버린 비율
    md.append('\n## 2. 방해물 거르기 (시험 장)\n')
    md.append('| 항목 | n | ' + ' | '.join(names) + ' |')
    md.append('|---|---|' + '---|' * len(names))
    dsel = np.array([test[i] and y[i] == 3 for i in range(len(y))])
    md.append(f'| 방해물을 other로 (높을수록 좋음) | {dsel.sum()} | ' + ' | '.join(pct((preds[n][dsel] == 3).mean()) for n in names) + ' |')
    for dt in ('cup', 'mug', 'tall_cyl', 'short_cyl', 'box', 'glass_bottle'):
        s2 = np.array([dsel[i] and cs[i]['cond']['dtype'] == dt for i in range(len(y))])
        if s2.sum():
            md.append(f'| └ {dt} | {s2.sum()} | ' + ' | '.join(pct((preds[n][s2] == 3).mean()) for n in names) + ' |')
    tsel = np.array([test[i] and y[i] < 3 for i in range(len(y))])
    md.append(f'| 물품을 other로 버림 (낮을수록 좋음) | {tsel.sum()} | ' + ' | '.join(pct((preds[n][tsel] == 3).mean()) for n in names) + ' |')
    # 혼동 행렬(가장 좋은 b, zero-shot)
    for n in ('(a) zero-shot', '(b) grid+mlp', '(c) 높이+폭'):
        cm = np.zeros((4, 4), int)
        sel = test
        for a, b in zip(y[sel], preds[n][sel]):
            cm[a, b] += 1
        md.append(f'\n{n} 혼동(행 = 정답, 열 = 예측 {"/".join(CLS4)}): ' + '; '.join(f'{CLS4[i]} {list(cm[i])}' for i in range(4)))
    gen = json.loads((feat / 'crops_generate.json').read_text())
    md.append('\n(a) 자유 생성 예(정답 → 답): ' + ', '.join(f'{g["y"]}→"{g["text"]}"' for g in gen[:20]))
    # 규칙 측정값 요약
    md.append('\n## 3. 깊이 규칙 측정값 (물품, 전체 장)\n')
    md.append('| 종류 | 상태 | n | 높이 중앙값 mm | 높이 ±15 mm 안 % | 폭 중앙값 mm |')
    md.append('|---|---|---|---|---|---|')
    for ci, c in enumerate(('can', 'pet', 'pack')):
        for st in ('intact', 'crushed', 'lying'):
            idx = [i for i, s in enumerate(cs) if s['y'] == ci and meas[i] and
                   ((st == 'lying' and s['cond']['lying']) or (st != 'lying' and not s['cond']['lying'] and s['cond']['crushed'] == (st == 'crushed')))]
            if not idx:
                continue
            h = np.array([meas[i]['h'] for i in idx]) * 1000
            w = np.array([meas[i]['w'] for i in idx]) * 1000
            md.append(f'| {c} | {st} | {len(idx)} | {np.median(h):.0f} | {pct((abs(h - REF_H[c] * 1000) <= 15).mean())} | {np.median(w):.0f} |')
    # ---- 처음 보는 조건(분류)
    md.append('\n## 4. 처음 보는 조건 — 종류 판별 (학습에서 그 조건을 뺐을 때 vs 넣었을 때, 같은 시험 표본)\n')
    md.append('| 뺀 조건 | 시험 n | grid+mlp 넣음 | grid+mlp 뺌 | last+mlp 넣음 | last+mlp 뺌 | (c) 높이+폭 |')
    md.append('|---|---|---|---|---|---|---|')
    holds = [('찌그러짐', lambda c, yy: c['crushed']), ('색 바뀜', lambda c, yy: c['color_shift']),
             ('받침대 위', lambda c, yy: c['stand']), ('누움', lambda c, yy: c['lying']),
             ('바닥 무늬 wood·carpet·rubber', lambda c, yy: c['floor'] in ('wood', 'carpet', 'rubber')),
             ('어두움', lambda c, yy: c['dark']),
             ('방해물 cup·box(팩과 비슷)', lambda c, yy: c['dtype'] in ('cup', 'box')),
             ('방해물 tall_cyl·glass_bottle(캔·페트와 비슷)', lambda c, yy: c['dtype'] in ('tall_cyl', 'glass_bottle'))]
    Xs = {fk: crop_X(zc, fk) for fk in ('last', 'grid')}
    unseen = {}
    for title, f in holds:
        has = np.array([f(c['cond'], c['y']) for c in cs])
        te = test & has
        if te.sum() < 10:
            continue
        row = [title, str(te.sum())]
        for fk in ('grid', 'last'):
            pin = preds[f'(b) {fk}+mlp'][te]
            tr = (~test) & (~has)
            pout = fit(Xs[fk][tr], y[tr], Xs[fk][te], 'mlp', 'cls', epochs)
            row += [pct((pin == y[te]).mean()), pct((pout == y[te]).mean())]
            unseen[(title, fk)] = ((pin == y[te]).mean(), (pout == y[te]).mean())
        row.append(pct((preds['(c) 높이+폭'][te] == y[te]).mean()))
        md.append('| ' + ' | '.join(row) + ' |')
        print('unseen', title, row, flush=True)
    # ---- 위치
    md.append('\n## 5. 위치 (전체 사진 320폭 + "Where is the …?", 카메라 기준 좌우 x·앞 z)\n')
    md.append('오차 = xz 거리 cm 중앙값 / 맞는 물체 지목 % (예측점에 가장 가까운 보이는 물체가 정답인 비율). '
              '(c)는 정답 마스크 + 깊이 규칙으로 물체를 고르고 깊이 점 중앙을 씀(종류를 못 고르면 실패).\n')
    ftest = np.array([r % 5 == 0 for r in zf['frame']])
    XZ = zf['xz']
    ppos = {}
    for fk in ('last', 'grid'):
        X = find_X(zf, fk)
        p = np.full_like(XZ, np.nan)
        p[ftest] = fit(X[~ftest], XZ[~ftest], X[ftest], 'mlp', 'reg', epochs)
        ppos[f'(b) {fk}+mlp'] = p
    # 평균 위치(영상 안 봄) 기준
    p = np.full_like(XZ, np.nan)
    for q in range(3):
        m = zf['q'] == q
        p[m & ftest] = XZ[m & ~ftest].mean(0)
    ppos['영상 안 봄(평균)'] = p
    # (c)
    pc_ = np.full_like(XZ, np.nan)
    for i, s in enumerate(fs):
        if not ftest[i]:
            continue
        r = rows[s['frame']]
        cands = [k for k, o in enumerate(r['objects']) if o['kind'] in ('target', 'distractor') and o['visible_px'] >= MIN_PX]
        best = None
        for k in cands:
            m = rule_measure(root, rows, [dict(frame=s['frame'], k=k)])[0]
            if rule_class(m) == s['q'] and (best is None or m['n'] > best['n']):
                best = m
        if best:
            pc_[i] = [best['ctr'][0], best['ctr'][2]]
    ppos['(c) 깊이 규칙'] = pc_

    def pos_metrics(sel, p):
        e = np.linalg.norm(p[sel] - XZ[sel], axis=1)
        hit = []
        for i in np.nonzero(sel)[0]:
            if np.isnan(p[i]).any():
                hit.append(False)
                continue
            dt = np.linalg.norm(p[i] - XZ[i])
            do = min([np.linalg.norm(p[i] - np.array([o[0], o[2]])) for o in fs[i]['others']] + [9])
            hit.append(dt < do)
        e = e[~np.isnan(e)]
        return (np.median(e) * 100 if len(e) else float('nan')), np.mean(hit)
    pn = list(ppos)
    md.append('| 조건 | n | ' + ' | '.join(pn) + ' |')
    md.append('|---|---|' + '---|' * len(pn))
    for title, f in COND_ROWS:
        sel = ftest & np.array([f(s['cond']) for s in fs])
        if sel.sum() == 0:
            continue
        cells = []
        for n in pn:
            e, h = pos_metrics(sel, ppos[n])
            cells.append(f'{e:.1f} / {pct(h)}')
        md.append(f'| {title} | {sel.sum()} | ' + ' | '.join(cells) + ' |')
    md.append('\n### 5-1. 처음 보는 조건 — 위치 (grid+mlp, 오차 cm / 지목 %)\n')
    md.append('| 뺀 조건 | 시험 n | 넣음 | 뺌 |')
    md.append('|---|---|---|---|')
    Xg = find_X(zf, 'grid')
    for title, f in [('방해물 있는 장면', lambda c: c['has_distractor']), ('찌그러짐', lambda c: c['crushed']),
                     ('받침대 위', lambda c: c['stand']), ('색 바뀜', lambda c: c['color_shift']),
                     ('칸막이 있음', lambda c: c['partitions'])]:
        has = np.array([f(s['cond']) for s in fs])
        te = ftest & has
        tr = (~ftest) & (~has)
        p = np.full_like(XZ, np.nan)
        p[te] = fit(Xg[tr], XZ[tr], Xg[te], 'mlp', 'reg', epochs)
        a, b = pos_metrics(te, ppos['(b) grid+mlp']), pos_metrics(te, p)
        md.append(f'| {title} | {te.sum()} | {a[0]:.1f} / {pct(a[1])} | {b[0]:.1f} / {pct(b[1])} |')
    # 학습 양 곡선(분류 grid+mlp)
    md.append('\n## 6. 학습 장 수에 따른 종류 판별 (grid+mlp, 시험 물품+방해물 전체)\n')
    md.append('| 학습 장 수 | 정확도 % |')
    md.append('|---|---|')
    tr_frames = np.unique(zc['frame'][~test])
    rng = np.random.default_rng(0)
    rng.shuffle(tr_frames)
    Xg = crop_X(zc, 'grid')
    for nf in (50, 200, 800, len(tr_frames)):
        keep = np.isin(zc['frame'], tr_frames[:nf]) & ~test
        p = fit(Xg[keep], y[keep], Xg[test], 'mlp', 'cls', max(epochs, int(epochs * 800 / nf) if nf < 800 else epochs))
        md.append(f'| {nf} | {pct((p == y[test]).mean())} |')
    (root / 'results.md').write_text('\n'.join(md) + '\n')
    np.savez(root / 'feats' / 'preds.npz', **{k.replace(' ', '_'): v for k, v in preds.items()})
    print('\n'.join(md))


def wilson(k, n, z=1.96):
    if n == 0:
        return float('nan'), float('nan')
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return c - h, c + h


def extra(root, epochs=60):
    """검토 반영: 보정 zero-shot, 찌그러짐 변형 단위 분할, 표 각주. results.md 끝에 7절로 덧붙임."""
    rows = load_rows(root)
    feat = root / 'feats'
    cs = json.loads((feat / 'crops.json').read_text())
    zc = np.load(feat / 'crops.npz')
    y = zc['y']
    test = np.array([r % 5 == 0 for r in zc['frame']])
    md = ['\n## 7. 검토 반영 추가 실험\n']
    # 보정 zero-shot: 학습 장에서 구한 클래스별 평균 점수를 빼고 argmax (사전 편향 'bottle' 제거)
    zs = zc['zs']
    raw = zs.argmax(1)
    cal = (zs - zs[~test].mean(0)).argmax(1)
    tsel, dsel = test & (y < 3), test & (y == 3)
    md.append('| zero-shot | 물품 정확도 % | 방해물을 other로 % | 4종 전체 % |')
    md.append('|---|---|---|---|')
    for n, p in (('보정 없음(다음 토큰 점수)', raw), ('클래스 평균 점수 뺀 보정', cal)):
        md.append(f'| {n} | {pct((p[tsel] == y[tsel]).mean())} | {pct((p[dsel] == 3).mean())} | {pct((p[test] == y[test]).mean())} |')
    md.append('\n후보 단어: can(can·tin·soda), pet(bottle·plastic), pack(carton·milk·box·paper), other(other·cup·mug·jar). '
              "'box'·'bottle'이 물품 쪽이라 상자·유리병 방해물은 구조적으로 물품 쪽으로 끌림.\n")
    # 찌그러짐 변형 단위 분할: 변형 31~40을 학습에서 빼고 시험
    var = np.array([rows[c['frame']]['objects'][c['k']].get('variant', -1) for c in cs])
    held = (y < 3) & (var >= 31)
    te = test & held
    md.append('| 찌그러짐 변형 31~40 시험 (n={}) | grid+mlp % [Wilson 95 %] | last+mlp % [Wilson 95 %] |'.format(te.sum()))
    md.append('|---|---|---|')
    res = {}
    for name, trmask in (('같은 변형을 학습에 넣음', ~test), ('그 변형을 학습에서 뺌', (~test) & ~held)):
        cells = []
        for fk in ('grid', 'last'):
            X = crop_X(zc, fk)
            p = fit(X[trmask], y[trmask], X[te], 'mlp', 'cls', epochs)
            k = int((p == y[te]).sum())
            lo, hi = wilson(k, te.sum())
            cells.append(f'{pct(k / te.sum())} [{pct(lo)}~{pct(hi)}]')
            res[(name, fk)] = k / te.sum()
        md.append(f'| {name} | ' + ' | '.join(cells) + ' |')
        print(name, cells, flush=True)
    md.append('\n각주: 멀쩡한 물품은 종류마다 메시 1개(크기만 ±20/±10 mm)라, 표 1의 96 %는 "같은 모양을 학습에서 본 경우"의 상한이다. '
              '실물은 브랜드·용량마다 모양이 달라 이 값을 실물 기대치로 읽으면 안 된다.')
    md.append('\n각주: 표 1 "누움"(n 238)은 시험 장의 물품만, 표 4 "누움"(n 300)은 누운 방해물도 포함(정답 = other)이라 n과 값이 다르다.')
    md.append('\n각주: 위치 (c) 0.9 cm는 정답 마스크를 쓰고 종류도 맞은 경우만 잰 상한, (b) 16 cm는 사진 전체에서 회귀한 값이라 조건이 다르다. '
              '실물에서 마스크·상자를 어디서 얻을지(VLM 격자 → 깊이, 또는 별도 검출기)는 아직 정하지 않았다.')
    # 실물 표본 수 참고: Wilson 구간 폭
    md.append('\n실물 표본 수 참고(정답률 95 %일 때 Wilson 95 % 구간): ' + ', '.join(
        f'n={n}: {pct(wilson(round(.95 * n), n)[0])}~{pct(wilson(round(.95 * n), n)[1])} %' for n in (30, 50, 100, 150)))
    with (root / 'results.md').open('a') as f:
        f.write('\n'.join(md) + '\n')
    print('\n'.join(md))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['extract', 'report', 'extra', 'count'])
    ap.add_argument('root', type=Path)
    ap.add_argument('--epochs', type=int, default=60)
    a = ap.parse_args()
    if a.cmd == 'extract':
        extract(a.root)
    elif a.cmd == 'count':
        rows = load_rows(a.root)
        cs, fs = crop_samples(rows), find_samples(rows)
        print(len(rows), 'frames', len(cs), 'crops', len(fs), 'find', np.bincount([c['y'] for c in cs]))
    elif a.cmd == 'extra':
        extra(a.root, a.epochs)
    else:
        report(a.root, a.epochs)


if __name__ == '__main__':
    main()
