#!/usr/bin/env python3
"""로봇 없이 VLA 평가·개선 실험 — 기록한 IK 교사 시연(~/pick_demos_real)으로.

1) learning/policy.py의 SmolVLM 인코더로 모든 프레임 특징을 한 번만 뽑아 캐시(npz)
2) 시연 단위 교차검증(k-fold)으로 여러 행동 헤드 설정을 비교
   - 행동별 평균 오차(실제 단위: m/s, rad/s, 도, mm)
   - 그리퍼 '닫기 시점' 오차(프레임) / 너무 일찍 닫는 비율
3) 가장 좋은 설정으로 전체 학습 → policy.py와 같은 형식 체크포인트 저장(vla_run.py로 바로 실행 가능)
4) 시연별 예측 vs 교사 그래프 PNG

실행(PC):
  cd ~/waffle-mpx-lyrical/lessons/13-react && source ../../tools/lyrical_env.bash
  PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages" HF_HUB_OFFLINE=1 \
    ~/IsaacLab/.venv/bin/python vla_offline_eval.py ~/pick_demos_real ~/pick_runs/offline
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
import torch
from torch import nn

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'learning'))
from actions import LOW, HIGH, SCHEMA, normalized  # noqa: E402
import policy as P  # noqa: E402

NAMES = ['전진', '회전', 'j1', 'j2', 'j3', 'j4', '그리퍼']
CLOSE = -0.005     # 그리퍼 목표가 이보다 작으면 '닫기'


def physical_err(e):
    """정규화 오차 → 실제 단위(전진 m/s, 회전 rad/s, 관절 도, 그리퍼 mm)."""
    s = (HIGH - LOW) / 2 * e
    return [s[0], s[1], *np.degrees(s[2:6]), s[6] * 1000]


def load(data, cache, device):
    eps = sorted(p.parent for p in Path(data).glob('*/episode.json'))
    names = [e.name for e in eps]
    if cache.exists():
        z = np.load(cache, allow_pickle=True)
        if list(z['names']) == names:
            print(f'캐시 사용: {cache}')
            return names, z['x'], z['y'], z['ep'], z['task']
    from PIL import Image
    enc = P.Encoder('vla', device)
    xs, ys, ep, task = [], [], [], []
    for i, e in enumerate(eps):
        meta = json.loads((e / 'episode.json').read_text())
        rows = [json.loads(l) for l in (e / 'frames.jsonl').read_text().splitlines()]
        for r in rows:
            with Image.open(e / r['image']) as im:
                xs.append(enc(im, meta['instruction'], r['state']).cpu().numpy().astype(np.float16))
            ys.append(normalized(np.array(r['action'])))
            ep.append(i)
            task.append(meta['instruction'])
        print(f'특징 {i + 1}/{len(eps)} {e.name} ({len(rows)}프레임)', flush=True)
    x, y, ep, task = np.stack(xs), np.stack(ys).astype(np.float32), np.array(ep), np.array(task)
    cache.parent.mkdir(parents=True, exist_ok=True)
    np.savez(cache, x=x, y=y, ep=ep, task=task, names=np.array(names))
    return names, x, y, ep, task


def make_head(width, cfg):
    h = cfg.get('hidden', 128)
    layers = [nn.LayerNorm(width), nn.Linear(width, h), nn.SiLU()]
    if cfg.get('dropout'):
        layers.append(nn.Dropout(cfg['dropout']))
    if cfg.get('depth', 1) > 1:
        layers += [nn.Linear(h, h), nn.SiLU()]
    layers.append(nn.Linear(h, 7 * P.BINS))
    return nn.Sequential(*layers)


def fit(x, y, cfg, device, seed=0):
    torch.manual_seed(seed)
    model = make_head(x.shape[1], cfg).to(device)
    opt = torch.optim.AdamW(model.parameters(), lr=cfg.get('lr', 1e-3), weight_decay=cfg.get('wd', 0.01))
    X, Y = torch.tensor(x, dtype=torch.float32), torch.tensor(y)
    bins = torch.arange(P.BINS, device=device).float()
    for _ in range(cfg.get('epochs', 50)):
        model.train()
        for idx in torch.randperm(len(X)).split(cfg.get('batch', 32)):
            xb, yb = X[idx].to(device), Y[idx].to(device)
            if cfg.get('noise'):
                xb = xb + cfg['noise'] * torch.randn_like(xb)
            logits = model(xb).reshape(-1, P.BINS)
            t = ((yb + 1) * (P.BINS - 1) / 2).flatten()
            if cfg.get('soft'):          # 가까운 구간도 일부 정답으로(이산 회귀 안정화)
                tgt = torch.softmax(-0.5 * ((bins[None] - t[:, None]) / cfg['soft']) ** 2, -1)
                loss = -(tgt * logits.log_softmax(-1)).sum(-1)
            else:
                loss = nn.functional.cross_entropy(logits, t.round().long(), reduction='none')
            w = torch.ones(7, device=device)
            w[6] = cfg.get('grip_w', 1.0)
            loss = (loss.reshape(-1, 7) * w).mean()
            opt.zero_grad()
            loss.backward()
            opt.step()
    model.eval()
    return model


@torch.no_grad()
def predict(model, x, device, cfg):
    out = []
    for b in torch.tensor(x, dtype=torch.float32).split(512):
        logits = model(b.to(device)).reshape(-1, 7, P.BINS)
        if cfg.get('expect'):            # 구간 기댓값(부드러운 출력)
            p = logits.softmax(-1)
            v = (p * torch.linspace(-1, 1, P.BINS, device=device)).sum(-1)
        else:
            v = logits.argmax(-1) * 2 / (P.BINS - 1) - 1
        out.append(v.cpu().numpy())
    return np.concatenate(out)


def grip_timing(pred, y, ep):
    """시연별: 교사가 처음 닫는 프레임 vs 예측이 처음 닫는 프레임."""
    g_lo, g_hi = LOW[6], HIGH[6]
    phys = lambda v: g_lo + (v + 1) * (g_hi - g_lo) / 2
    errs, early = [], 0
    for e in np.unique(ep):
        m = ep == e
        t = np.flatnonzero(phys(y[m, 6]) < CLOSE)
        p = np.flatnonzero(phys(pred[m, 6]) < CLOSE)
        if not len(t):
            continue
        tp = p[0] if len(p) else m.sum()
        errs.append(tp - t[0])
        early += tp < t[0] - 5
    return float(np.mean(np.abs(errs))), early, len(errs)


def cv(x, y, ep, cfg, device, folds=5, seed=0):
    eps = np.unique(ep)
    rng = np.random.default_rng(seed)
    rng.shuffle(eps)
    pred = np.zeros_like(y)
    for k in range(folds):
        test = eps[k::folds]
        tr = ~np.isin(ep, test)
        model = fit(x[tr], y[tr], cfg, device, seed=k)
        pred[~tr] = predict(model, x[~tr], device, cfg)
    mae = np.abs(pred - y).mean(0)
    return mae, grip_timing(pred, y, ep), pred


def plots(out, names, y, pred, ep):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    out.mkdir(parents=True, exist_ok=True)
    phys = lambda v: LOW + (v + 1) * (HIGH - LOW) / 2
    for e in np.unique(ep)[:6]:
        m = ep == e
        t, p = phys(y[m]), phys(pred[m])
        fig, ax = plt.subplots(4, 1, figsize=(9, 8), sharex=True)
        ax[0].plot(t[:, 0], 'k', label='teacher vx'); ax[0].plot(p[:, 0], 'C0--', label='VLA vx')
        ax[0].plot(t[:, 1], 'k:', label='teacher wz'); ax[0].plot(p[:, 1], 'C1--', label='VLA wz')
        for j, c in zip(range(2, 6), ['C2', 'C3', 'C4', 'C5']):
            ax[1 if j < 4 else 2].plot(t[:, j], c, label=f'teacher j{j-1}')
            ax[1 if j < 4 else 2].plot(p[:, j], c + '--', label=f'VLA j{j-1}')
        ax[3].plot(t[:, 6] * 1000, 'k', label='teacher grip mm'); ax[3].plot(p[:, 6] * 1000, 'C6--', label='VLA grip mm')
        for a in ax:
            a.legend(fontsize=7, loc='upper right'); a.grid(alpha=.3)
        ax[3].set_xlabel('frame (5 Hz)')
        fig.suptitle(f'{names[e]}  held-out prediction vs IK teacher')
        fig.tight_layout()
        fig.savefig(out / f'{names[e]}.png', dpi=90)
        plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('data', type=Path)
    ap.add_argument('out', type=Path)
    ap.add_argument('--device', default='cuda')
    ap.add_argument('--folds', type=int, default=5)
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    names, x, y, ep, task = load(a.data, a.out / 'features.npz', a.device)
    x = x.astype(np.float32)
    print(f'에피소드 {len(names)}, 프레임 {len(x)}, 특징 {x.shape[1]}')
    variants = {
        'A 기본(policy.py와 동일)': dict(epochs=50),
        'B 오래 학습(150)': dict(epochs=150),
        'C 부드러운 정답+기댓값 출력': dict(epochs=100, soft=3.0, expect=True),
        'D C+드롭아웃·노이즈': dict(epochs=100, soft=3.0, expect=True, dropout=0.2, noise=0.05, hidden=256),
        'E D+그리퍼 가중치3': dict(epochs=100, soft=3.0, expect=True, dropout=0.2, noise=0.05, hidden=256, grip_w=3.0),
    }
    rows, preds = [], {}
    for name, cfg in variants.items():
        mae, (gt, early, n), pred = cv(x, y, ep, cfg, a.device, a.folds)
        phys = physical_err(mae)
        rows.append(dict(name=name, cfg=cfg, mae=mae.tolist(), phys=[float(v) for v in phys],
                         grip_timing_frames=gt, early=int(early), n=int(n), score=float(mae.mean())))
        preds[name] = pred
        print(f'{name:28s} 평균 {mae.mean():.3f} | 전진 {phys[0]:.3f}m/s 회전 {phys[1]:.3f}rad/s '
              f'j1 {phys[2]:.1f}° j2 {phys[3]:.1f}° j3 {phys[4]:.1f}° j4 {phys[5]:.1f}° 그리퍼 {phys[6]:.1f}mm '
              f'| 닫기시점 오차 {gt:.1f}프레임, 너무 일찍 {early}/{n}', flush=True)
    best = min(rows, key=lambda r: r['score'] + 0.01 * r['grip_timing_frames'])
    print(f'\n가장 좋은 설정: {best["name"]}')
    (a.out / 'results.json').write_text(json.dumps(dict(rows=rows, best=best['name'], episodes=names), ensure_ascii=False, indent=1))
    plots(a.out / 'plots', names, y, preds[best['name']], ep)
    # 전체 데이터로 최종 학습 → policy.py 형식 저장(vla_run.py에서 그대로 사용)
    cfg = best['cfg']
    model = fit(x, y, cfg, a.device)
    if cfg.get('hidden', 128) != 128 or cfg.get('dropout') or cfg.get('expect') or cfg.get('depth', 1) > 1:
        print('※ 최종 모델 구조가 policy.py 기본과 달라 vla_run.py용 저장은 기본 구조(A/B/C)일 때만 합니다.')
    if cfg.get('hidden', 128) == 128 and not cfg.get('dropout') and cfg.get('depth', 1) == 1:
        sd = model.state_dict()
        torch.save(dict(schema=SCHEMA, kind='vla', weights=sd, encoder_revision=P.REV, image_preprocessing='single-512',
                        constant_mask=torch.zeros(7, dtype=torch.bool), constant_value=torch.zeros(7),
                        web_source=None, holdout=[], offline_cfg=cfg), a.out / 'best-policy.pt')
        print(f'저장: {a.out / "best-policy.pt"}')
    print(f'그래프: {a.out / "plots"}')


if __name__ == '__main__':
    main()
