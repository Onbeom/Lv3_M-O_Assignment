#!/usr/bin/env python3
"""[640x360 COPY, Lv3 CAMERA-640x360-01 C4] Same code as the source script except: inputs = orbit_real_v1_360 / orbit_train_v1_360
(index_v1c_360, gripper_mask_360, converted by orbit_convert_360.py), outputs under orbit_train_v1_360, image height 360
where 480 was hard-coded. Pixel constants (crop floor 160 px, 20 px steps, cell 20 px) are kept in pixels: they now span
.75x the angle. Converted frames have grey side bands that a real 640x360 frame does not have.
A. Object box from the full wrist photo (ORBIT_BOX_VIEW_PLAN_V1, Lv3 ORBIT-BOXVIEW-01 BV2-BV5). Inputs only read.

    ~/IsaacLab/.venv/bin/python lessons/13-react/orbit_box_head_v1.py extract   # GPU once: frozen vision encoder -> memmap
    ~/IsaacLab/.venv/bin/python lessons/13-react/orbit_box_head_v1.py train     # GPU: 12 leave-one-lap-out + 5 leave-one-item-out
    (report is written by train)

Image: 640x480 padded at the bottom with black to 640x640, resized to 512 (scale 0.8), SigLIP normalisation (.5/.5).
Feature: SmolVLM2-500M vision encoder last_hidden_state 32x32x768 fp16 (one patch = 20 px of the original), frozen.
Head: conv3x3 768->128, ReLU, conv3x3 128->5 per cell: centre logit + (dx, dy, log w/20, log h/20),\nplus a learnable per-cell bias on the centre logit (the conv alone is translation-equivariant and cannot hold a\nlocation prior; fake test).
Loss: cross entropy over the 1024 cells for the cell holding the box centre + L1 on that cell's box. Adam lr 1e-3,
30 epochs, batch 32, seed 0, fixed in advance (BV3); no early stopping. Test laps give 0 training rows.
Truth: the user-reviewed box (box_rev). Compared in one table with (BV2):
  auto  = boxes_v2 (what the robot computes now)
  prior_a = mean user box of the training laps (one fixed box)
  prior_b = median auto box of the test lap (location-prior upper reference)
If the head is not clearly better than prior_a the conclusion is "not separable from a location prior".
Diagnosis: 100 frames with the user box painted grey (128); centre error of the held-out head on them.
Same day / same floor / one lap per label / no crushed items: NOT real performance.
"""
import hashlib, json, os, shutil, sys, time
from pathlib import Path
import numpy as np

REPO = Path(__file__).resolve().parents[2]
SRC, D = REPO / 'artifacts/orbit_real_v1_360', REPO / 'artifacts/orbit_train_v1_360'
OUT = D / 'box_view_v1'
INDEX = D / 'index_v1c_360.jsonl'
MODEL, REV = 'HuggingFaceTB/SmolVLM2-500M-Video-Instruct', '4cde9d208e19519c36917aa170fffc7e381aa0ad'
G, CELL, SCALE, C = 32, 20.0, 0.8, 768
EPOCHS, LR, BATCH, SEED = 30, 1e-3, 32, 0
N_GREY = 100
MIN_FREE_GB = 10.0


def rows():
    R = [json.loads(x) for x in INDEX.read_text().splitlines()]
    return [r for r in R if r['split'] != 'excluded' and r['review'] == 'ok']


def prep(im):
    """PIL RGB 640x360 (360 copy) -> float32 3x512x512 (bottom black pad, SigLIP .5/.5)."""
    from PIL import Image
    canvas = Image.new('RGB', (640, 640))
    canvas.paste(im, (0, 0))
    a = np.asarray(canvas.resize((512, 512), Image.BILINEAR), np.float32) / 255.
    return ((a - .5) / .5).transpose(2, 0, 1)


def encode(box):
    """[x, y, w, h] px -> (cell index, target dx, dy, lw, lh)."""
    x, y, w, h = box
    cx, cy = (x + w / 2) / CELL, (y + h / 2) / CELL
    j, i = min(G - 1, max(0, int(cx))), min(G - 1, max(0, int(cy)))
    return i * G + j, np.array([cx - j - .5, cy - i - .5, np.log(max(w, 1) / CELL), np.log(max(h, 1) / CELL)], np.float32)


def decode(k, t):
    i, j = divmod(int(k), G)
    cx, cy = (j + .5 + t[0]) * CELL, (i + .5 + t[1]) * CELL
    w, h = np.exp(t[2]) * CELL, np.exp(t[3]) * CELL
    return [cx - w / 2, cy - h / 2, w, h]


def iou(a, b):
    ax1, ay1, bx1, by1 = a[0] + a[2], a[1] + a[3], b[0] + b[2], b[1] + b[3]
    iw, ih = max(0., min(ax1, bx1) - max(a[0], b[0])), max(0., min(ay1, by1) - max(a[1], b[1]))
    inter = iw * ih
    return inter / max(1e-9, a[2] * a[3] + b[2] * b[3] - inter)


def centre_err(a, b):
    return float(np.hypot(a[0] + a[2] / 2 - b[0] - b[2] / 2, a[1] + a[3] / 2 - b[1] - b[3] / 2))


def grey_pick(R):
    rng = np.random.default_rng(SEED)
    return sorted(rng.choice(len(R), N_GREY, replace=False).tolist())


def extract():
    os.environ.update(HF_HUB_OFFLINE='1', TRANSFORMERS_OFFLINE='1')
    import torch
    from PIL import Image
    from transformers import SmolVLMModel
    free0 = shutil.disk_usage(REPO).free / 2 ** 30
    R = rows()
    need = len(R) * G * G * C * 2 / 2 ** 30
    print(f'free {free0:.1f} GiB, need {need:.2f} GiB', flush=True)
    if free0 - need < MIN_FREE_GB:
        sys.exit(f'stop: free after write would be {free0 - need:.1f} GiB < {MIN_FREE_GB} (BV4)')
    OUT.mkdir(parents=True, exist_ok=True)
    if (OUT / 'patch_feats.npy').exists():
        sys.exit('stop: patch_feats.npy exists (new run -> new folder)')
    (OUT / 'extract.pid').write_text(str(os.getpid()))
    model = SmolVLMModel.from_pretrained(MODEL, revision=REV, local_files_only=True, dtype=torch.float16).to('cuda').eval()
    vis = model.vision_model
    vis.requires_grad_(False)
    F = np.lib.format.open_memmap(OUT / 'patch_feats.npy', 'w+', np.float16, (len(R), G, G, C))
    gi = grey_pick(R)
    GF = np.lib.format.open_memmap(OUT / 'grey_feats.npy', 'w+', np.float16, (len(gi), G, G, C))
    t0 = time.monotonic()

    def run(batch):
        x = torch.from_numpy(np.stack(batch)).to('cuda', torch.float16)
        with torch.inference_mode():
            h = vis(pixel_values=x).last_hidden_state
        return h.reshape(len(batch), G, G, C).cpu().numpy()

    for s in range(0, len(R), 16):
        F[s:s + 16] = run([prep(Image.open(SRC / r['rgb']).convert('RGB')) for r in R[s:s + 16]])
        if s % 400 == 0:
            print(f'{s}/{len(R)} {time.monotonic() - t0:.0f}s', flush=True)
    for s in range(0, len(gi), 16):
        b = []
        for k in gi[s:s + 16]:
            a = np.asarray(Image.open(SRC / R[k]['rgb']).convert('RGB')).copy()
            x, y, w, h = R[k]['box_rev']
            a[max(y, 0):y + h, max(x, 0):x + w] = 128
            b.append(prep(Image.fromarray(a)))
        GF[s:s + 16] = run(b)
    F.flush(); GF.flush()
    del F, GF
    import transformers
    (OUT / 'extract.json').write_text(json.dumps(dict(
        n=len(R), grey=gi, model=MODEL, revision=REV, offline=True, transformers=transformers.__version__,
        torch=torch.__version__, index_sha256=sha(INDEX), feats_sha256=sha(OUT / 'patch_feats.npy'),
        grey_sha256=sha(OUT / 'grey_feats.npy'), peak_mib=round(torch.cuda.max_memory_allocated() / 2 ** 20),
        seconds=round(time.monotonic() - t0), pid=os.getpid(), free_gib_before=round(free0, 1),
        free_gib_after=round(shutil.disk_usage(REPO).free / 2 ** 30, 1)), indent=1))
    print('done', flush=True)


def sha(p):
    h = hashlib.sha256()
    with open(p, 'rb') as f:
        for b in iter(lambda: f.read(1 << 24), b''):
            h.update(b)
    return h.hexdigest()


def torch_cat_bias(t, y, bias):
    return t.cat([y[:, :1] + bias[:, None], y[:, 1:]], 1)


class Head:
    """Small conv head (torch). Built lazily so the pure parts import without torch."""

    def __init__(self, c_in, device):
        import torch
        torch.manual_seed(SEED)
        self.t = torch
        self.net = torch.nn.Sequential(torch.nn.Conv2d(c_in, 128, 3, padding=1), torch.nn.ReLU(),
                                       torch.nn.Conv2d(128, 5, 3, padding=1)).to(device)
        self.bias = torch.nn.Parameter(torch.zeros(1, G, G, device=device))   # learnable per-cell location prior
        self.dev = device

    def _fwd(self, x):
        y = self.net(x.permute(0, 3, 1, 2).float())             # B x 5 x G x G
        return torch_cat_bias(self.t, y, self.bias)

    def fit(self, X, idx, boxes):
        t = self.t
        enc = [encode(b) for b in boxes]
        K = t.tensor([e[0] for e in enc], device=self.dev)
        T = t.tensor(np.stack([e[1] for e in enc]), device=self.dev)
        opt = t.optim.Adam(list(self.net.parameters()) + [self.bias], lr=LR)
        rng = np.random.default_rng(SEED)
        for _ in range(EPOCHS):
            order = rng.permutation(len(idx))
            for s in range(0, len(order), BATCH):
                o = order[s:s + BATCH]
                x = t.from_numpy(np.ascontiguousarray(X[np.sort(idx[o])])).to(self.dev)
                srt = np.argsort(idx[o])                       # X rows were read in sorted order
                k, tg = K[o[srt]], T[o[srt]]
                if AUG_SHIFT:   # aux condition: shift whole feature columns by k cells (20 px) inside the grey bands
                    x, k = shift_cols(t, x, k, rng)
                y = self._fwd(x)
                logit = y[:, 0].reshape(len(o), -1)
                reg = y[:, 1:].reshape(len(o), 4, -1).gather(2, k.view(-1, 1, 1).expand(-1, 4, 1))[..., 0]
                loss = t.nn.functional.cross_entropy(logit, k) + t.nn.functional.l1_loss(reg, tg)
                opt.zero_grad(); loss.backward(); opt.step()
        return self

    def predict(self, X, idx):
        t = self.t
        out = []
        with t.no_grad():
            for s in range(0, len(idx), 64):
                ii = idx[s:s + 64]
                y = self._fwd(t.from_numpy(np.ascontiguousarray(X[ii])).to(self.dev))
                logit = y[:, 0].reshape(len(ii), -1)
                k = logit.argmax(1)
                reg = y[:, 1:].reshape(len(ii), 4, -1).gather(2, k.view(-1, 1, 1).expand(-1, 4, 1))[..., 0]
                out += [decode(a, b) for a, b in zip(k.cpu().numpy(), reg.cpu().numpy())]
        return out


def evaluate(R, X, folds, device, Xgrey=None, grey_idx=()):
    """folds: list of (name, test mask). Returns per-row predictions and per-fold tables."""
    pred = [None] * len(R)
    grey_pred = {}
    for name, te in folds:
        tr_idx, te_idx = np.where(~te)[0], np.where(te)[0]
        h = Head(X.shape[-1], device).fit(X, tr_idx, [R[i]['box_rev'] for i in tr_idx])
        for i, p in zip(te_idx, h.predict(X, te_idx)):
            pred[i] = (name, p, np.mean([R[j]['box_rev'] for j in tr_idx], 0).tolist())
        if Xgrey is not None:
            g = [k for k, gi in enumerate(grey_idx) if te[gi]]
            if g:
                for k, p in zip(g, h.predict(Xgrey, np.array(g))):
                    grey_pred[grey_idx[k]] = p
    return pred, grey_pred


def table(R, pred):
    """IoU / centre error of head, auto, prior_a, prior_b on the same rows, split by group."""
    med = {}
    for r in R:
        med.setdefault(r['lap'], []).append(r['box_auto'])
    med = {k: np.median(v, 0).tolist() for k, v in med.items()}
    groups = {'all': lambda r: True, 'transparent': lambda r: r['item'] == 'pokeball_soda220_nolabel',
              'user_edited_not_transparent': lambda r: r['box_edited'] and r['item'] != 'pokeball_soda220_nolabel',
              'rest': lambda r: not r['box_edited'] and r['item'] != 'pokeball_soda220_nolabel'}
    out = {}
    for g, fn in groups.items():
        sel = [(r, p) for r, p in zip(R, pred) if p is not None and fn(r)]
        if not sel:
            continue
        res = {}
        for m, get in (('head', lambda r, p: p[1]), ('auto', lambda r, p: r['box_auto']),
                       ('prior_a', lambda r, p: p[2]), ('prior_b', lambda r, p: med[r['lap']])):
            ious = np.array([iou(get(r, p), r['box_rev']) for r, p in sel])
            ce = np.array([centre_err(get(r, p), r['box_rev']) for r, p in sel])
            res[m] = dict(iou_mean=round(float(ious.mean()), 3), iou50=round(float((ious >= .5).mean()), 3),
                          centre_px_median=round(float(np.median(ce)), 1), centre_px_p90=round(float(np.percentile(ce, 90)), 1))
        res['n'] = len(sel)
        out[g] = res
    return out


AUG_SHIFT = os.environ.get('ORBIT_BOX_AUG_SHIFT') == '1'   # Lv3 C4 aux condition (main result = 0, no augmentation)
AUG_MAX_CELLS = 3                                            # +-60 px, inside the 80 px grey bands of a converted frame


def shift_cols(t, x, k, rng):
    """Training-only aux augmentation on frozen features: per sample shift the 32x32 map by s in [-3, 3] cells along
    the width (vacated columns = copy of the edge column, i.e. grey band features) and move the target cell with it.
    Approximate: the encoder is not exactly translation-equivariant. Samples whose target would leave the map keep s=0."""
    x = x.clone(); k = k.clone()
    for b in range(x.shape[0]):
        sft = int(rng.integers(-AUG_MAX_CELLS, AUG_MAX_CELLS + 1))
        i, j = divmod(int(k[b]), G)
        if sft == 0 or not 0 <= j + sft < G:
            continue
        x[b] = t.roll(x[b], sft, dims=1)
        if sft > 0:
            x[b, :, :sft] = x[b, :, sft:sft + 1]
        else:
            x[b, :, sft:] = x[b, :, sft - 1:sft]
        k[b] = i * G + j + sft
    return x, k


def train():
    import torch
    R = rows()
    X = np.load(OUT / 'patch_feats.npy', mmap_mode='r')
    ex = json.loads((OUT / 'extract.json').read_text())
    res_dir = Path(os.environ.get('ORBIT_BOX_RESULTS_DIR', OUT))      # v1b: new folder, features read from OUT only
    if res_dir != OUT:
        res_dir.mkdir(parents=True, exist_ok=False)
        assert sha(OUT / 'patch_feats.npy') == ex['feats_sha256'], 'features changed since extraction'
    (res_dir / 'train.pid').write_text(str(os.getpid()))
    assert ex['index_sha256'] == sha(INDEX) and X.shape[0] == len(R)
    Xg = np.load(OUT / 'grey_feats.npy', mmap_mode='r')
    t0 = time.monotonic()
    laps = sorted({r['lap'] for r in R})
    items = sorted({r['item'] for r in R})
    lap_a = np.array([r['lap'] for r in R])
    item_a = np.array([r['item'] for r in R])
    res = dict(note='same day, same floor, no crushed items, one lap per label: NOT real performance',
               features_sha256=ex['feats_sha256'], fixed=dict(epochs=EPOCHS, lr=LR, batch=BATCH, seed=SEED),
               aux_shift_augmentation=AUG_SHIFT, aux_shift_max_cells=AUG_MAX_CELLS)
    pred_l, grey = evaluate(R, X, [(l, lap_a == l) for l in laps], 'cuda', Xg, ex['grey'])
    res['leave_one_lap_out'] = table(R, pred_l)
    res['leave_one_lap_out_by_lap'] = {l: table([r for r in R if r['lap'] == l], [p for r, p in zip(R, pred_l) if r['lap'] == l])['all']
                                       for l in laps}
    pred_i, _ = evaluate(R, X, [(i, item_a == i) for i in items], 'cuda')
    res['leave_one_item_out'] = table(R, pred_i)
    ge = [centre_err(grey[k], R[k]['box_rev']) for k in ex['grey']]
    gs = [centre_err(grey[k], pred_l[k][1]) for k in ex['grey']]
    res['grey_box_diagnosis'] = dict(n=len(ge), centre_err_to_truth_px=dict(median=round(float(np.median(ge)), 1),
                                     p90=round(float(np.percentile(ge, 90)), 1)),
                                     centre_err_to_unpainted_prediction_px=dict(median=round(float(np.median(gs)), 1),
                                     p90=round(float(np.percentile(gs, 90)), 1)))
    res['seconds'] = round(time.monotonic() - t0)
    ed = [k for k, r in enumerate(R) if r['box_edited']]               # only rows where truth != auto box
    res['edited_leave_one_lap_out'] = table([R[k] for k in ed], [pred_l[k] for k in ed])
    res['edited_leave_one_item_out'] = table([R[k] for k in ed], [pred_i[k] for k in ed])
    fl = lambda b: None if b is None else [round(float(x), 2) for x in b]
    with open(res_dir / 'box_preds.jsonl', 'w') as f:
        for k, r in enumerate(R):
            f.write(json.dumps(dict(lap=r['lap'], i=r['i'], item=r['item'], box_rev=r['box_rev'], box_auto=r['box_auto'],
                                    box_edited=r['box_edited'], lap_fold=pred_l[k][0], head_lap=fl(pred_l[k][1]),
                                    prior_a_lap=fl(pred_l[k][2]), item_fold=pred_i[k][0], head_item=fl(pred_i[k][1]),
                                    head_lap_grey=fl(grey.get(k)))) + '\n')
    json.dump(res, open(res_dir / 'box_results.json', 'w'), indent=1, ensure_ascii=False)
    print(json.dumps({k: res[k] for k in ('leave_one_lap_out', 'leave_one_item_out', 'grey_box_diagnosis')}, indent=1))


if __name__ == '__main__':
    {'extract': extract, 'train': train}[sys.argv[1]]()
