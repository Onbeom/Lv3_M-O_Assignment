#!/usr/bin/env python3
"""[640x360 COPY, Lv3 CAMERA-640x360-01 C4] Same code as the source script except: inputs = orbit_real_v1_360 / orbit_train_v1_360
(index_v1c_360, gripper_mask_360, converted by orbit_convert_360.py), outputs under orbit_train_v1_360, image height 360
where 480 was hard-coded. Pixel constants (crop floor 160 px, 20 px steps, cell 20 px) are kept in pixels: they now span
.75x the angle. Converted frames have grey side bands that a real 640x360 frame does not have.
B. Viewing angle from the object crop (ORBIT_BOX_VIEW_PLAN_V1, Lv3 ORBIT-BOXVIEW-01 BV1, BV3, BV6). CPU only.

    python3 lessons/13-react/orbit_view_ridge_v1.py      # -> artifacts/orbit_train_v1/box_view_v1/view_results.json

Features: ridge_v2/features.npz (read only), rev_* and auto_* (rev = user box crop, upper bound; auto = boxes_v2 crop).
Truth: relative angle a = (angle_deg - lap_ref angle) mod 360 (NOT the p90-folded view_deg of index v1c), folded by
the symmetry period p of the shape and regressed as (cos, sin)(2 pi a / p) with class-balanced-free plain ridge.
Groups (BV1):
  box180   all chocoemong laps (118x50x37 box: 180 deg symmetric in every orientation)      p 180 main, p 90 reference (separate fit)
  pent72   pokeball standing label + nolabel (TRACK_ITEMS_MEASURED: "5각 기둥")            p 72   2 laps -> reference
  bottle360 pokeball lying label + nolabel (cap != base)                                   p 360  2 laps -> reference
  can180   coke lying (ends not separable)                                                 p 180  1 lap -> within-lap only
  coke standing is round -> left out.
Evaluation: leave one lap out inside the group (main); alpha from grouped CV inside the training laps only
(groups = laps if >= 2 training laps, else 60-degree sectors of the relative angle). can180: capture_split train -> val.
A linear ridge cannot learn a period it is not given (fake test): the p 90 reference is its own fit, not a fold of p 180.
Metrics: folded angle error median / p90 (deg), 3-class accuracy (old view rule), chance = majority class of training
laps and uniform-guess angle error (median p/4).
Odom angle truth has a few degrees of error; same day, same floor, no crushed items: NOT real performance.
"""
import hashlib, json, math, os, sys
from pathlib import Path
import numpy as np

REPO = Path(__file__).resolve().parents[2]
D = REPO / 'artifacts/orbit_train_v1_360'
FEAT = D / 'ridge_v2/features.npz'
OUT = D / 'box_view_v1'
ALPHAS = [.1, 1, 10, 100, 1e3, 1e4]

GROUPS = {
    'box180': dict(p=180, ref_p=90, sel=lambda r: r['item'].startswith('chocoemong'), mode='lap', note='main'),
    'pent72': dict(p=72, sel=lambda r: r['item'].startswith('pokeball') and r['orientation'] == 'standing', mode='lap',
                   note='reference: 2 laps, trains on 1 lap'),
    'bottle360': dict(p=360, sel=lambda r: r['item'].startswith('pokeball') and r['orientation'] == 'lying', mode='lap',
                      note='reference: 2 laps, trains on 1 lap'),
    # Lv3 ORBIT-BOXVIEW-01 follow-up 2 (12-07): common rule "cap-right side view = 0 deg". The user face-on frames of the
    # two lying bottle laps point opposite ends (photo box_view_v1/ref_check_bottle_lying.png: label cap right,
    # nolabel cap left) -> nolabel lying reference + 180 deg. lap_ref.json is not changed. bottle360 only.
    'bottle360_capright': dict(p=360, sel=lambda r: r['item'].startswith('pokeball') and r['orientation'] == 'lying',
                               mode='lap', ref_fix={'pokeball_soda220_nolabel_lying_20261207-165306': 180.0},
                               note='reference: 2 laps, trains on 1 lap; reference unified to cap-right = 0'),
    'can180': dict(p=180, sel=lambda r: r['item'] == 'coke250' and r['orientation'] == 'lying', mode='within',
                   note='reference: 1 lap, within-lap train->val only'),
}


def fold(a, p):
    """Any angle (deg) -> [0, p)."""
    return np.mod(a, p)


def to_target(a, p):
    t = 2 * np.pi * fold(a, p) / p
    return np.stack([np.cos(t), np.sin(t)], -1)


def from_target(y, p):
    return np.mod(np.degrees(np.arctan2(y[..., 1], y[..., 0])) * p / 360., p)


def circ_err(a, b, p):
    d = np.abs(np.mod(a - b, p))
    return np.minimum(d, p - d)


def view_class(a, p):
    """Old 3-class rule of index v1c on an angle folded by p (p 180/360 shapes use the p 180 side/oblique/end rule)."""
    if p in (180, 360):
        q = 180
        d = np.abs(np.mod(a + q / 2, q) - q / 2)
        return np.where(d <= 20, 'side', np.where(d >= 70, 'end', 'oblique'))
    d = np.abs(np.mod(a + p / 2, p) - p / 2)
    return np.where(d <= 15, 'face', np.where(d >= p / 2 - 15, 'corner', 'oblique'))


def ridge_fit(X, Y, alpha):
    mu, sd = X.mean(0), X.std(0) + 1e-6
    Z = (X - mu) / sd
    A = np.c_[Z, np.ones(len(Z))]
    reg = alpha * np.eye(A.shape[1])
    reg[-1, -1] = 0
    W = np.linalg.solve(A.T @ A + reg, A.T @ Y)
    return lambda Xt: np.c_[(Xt - mu) / sd, np.ones(len(Xt))] @ W


def pick_alpha(X, a, groups, p):
    best = None
    for al in ALPHAS:
        errs = []
        for g in np.unique(groups):
            te = groups == g
            f = ridge_fit(X[~te], to_target(a[~te], p), al)
            errs.append(circ_err(from_target(f(X[te]), p), fold(a[te], p), p))
        m = float(np.median(np.concatenate(errs)))
        if best is None or m < best[1]:
            best = (al, m)
    return best[0]


def cv_groups(laps, a):
    return laps if len(np.unique(laps)) >= 2 else np.floor(np.mod(a, 360) / 60).astype(int).astype(str)


def summarise(pred, true, p, train_true, ref_p=None):
    e = circ_err(pred, fold(true, p), p)
    pc, tc = view_class(pred, ref_p or p), view_class(true, ref_p or p)
    vals, cnt = np.unique(view_class(train_true, ref_p or p), return_counts=True)
    maj = vals[cnt.argmax()]
    out = dict(n=int(len(true)), err_median=round(float(np.median(e)), 1), err_p90=round(float(np.percentile(e, 90)), 1),
               uniform_guess_median=p / 4, acc3=round(float((pc == tc).mean()), 3),
               chance_majority=round(float((tc == maj).mean()), 3), majority_class=str(maj))
    return out


def run_group(X, rows, g):
    a = np.array([r['rel'] for r in rows])
    laps = np.array([r['lap'] for r in rows])
    p = g['p']
    res = {}
    if g['mode'] == 'within':
        tr = np.array([r['split'] == 'train' for r in rows])
        te = np.array([r['split'] == 'val' for r in rows])
        al = pick_alpha(X[tr], a[tr], cv_groups(laps[tr], a[tr]), p)
        f = ridge_fit(X[tr], to_target(a[tr], p), al)
        res['within_lap'] = dict(alpha=al, **summarise(from_target(f(X[te]), p), a[te], p, a[tr], g.get('ref_p')))
        return res
    allp, allt = [], []
    for lap in sorted(set(laps)):
        te = laps == lap
        al = pick_alpha(X[~te], a[~te], cv_groups(laps[~te], a[~te]), p)
        f = ridge_fit(X[~te], to_target(a[~te], p), al)
        pr = from_target(f(X[te]), p)
        res[lap] = dict(alpha=al, **summarise(pr, a[te], p, a[~te], g.get('ref_p')))
        allp.append(pr); allt.append(a[te])
    res['pooled'] = summarise(np.concatenate(allp), np.concatenate(allt), p, a, g.get('ref_p'))
    return res


def load():
    R = [json.loads(x) for x in (D / 'index_v1c_360.jsonl').read_text().splitlines()]
    R = [r for r in R if r['split'] != 'excluded' and r['review'] == 'ok']
    ref = json.loads((D / 'review/lap_ref.json').read_text())
    for r in R:
        r['rel'] = float(np.mod(r['angle_deg'] - ref[r['lap']]['angle'], 360.))
    Z = np.load(FEAT)
    assert list(Z['keys']) == [f"{r['lap']}/{r['i']}" for r in R], 'index changed since extraction'
    return R, Z


def main():
    R, Z = load()
    res = dict(note='same day, same floor, no crushed items, one lap per label, odom-angle truth: NOT real performance',
               features_sha256=hashlib.sha256(FEAT.read_bytes()).hexdigest(), groups={})
    for name, g in GROUPS.items():
        idx = [k for k, r in enumerate(R) if g['sel'](r)]
        rows = [R[k] for k in idx]
        if g.get('ref_fix'):
            rows = [dict(r, rel=float(np.mod(r['rel'] - g['ref_fix'].get(r['lap'], 0.), 360.))) for r in rows]
        gr = dict(p=g['p'], note=g['note'], ref_fix=g.get('ref_fix'), laps={l: sum(r['lap'] == l for r in rows) for l in sorted({r['lap'] for r in rows})})
        for cond in ('rev_main', 'auto_main', 'rev_box_only', 'auto_box_only'):
            gr[cond] = run_group(Z[cond][idx], rows, g)
            if g.get('ref_p'):                                  # reference: a separate fit at the old period
                gr[cond + f"_p{g['ref_p']}"] = run_group(Z[cond][idx], rows, dict(g, p=g['ref_p']))
        res['groups'][name] = gr
        print(name, {c: gr[c].get('pooled', gr[c].get('within_lap')) for c in ('rev_main', 'auto_main')}, flush=True)
    out = Path(os.environ.get('ORBIT_VIEW_RESULTS_DIR', OUT))
    out.mkdir(exist_ok=True)
    assert not (out / 'view_results.json').exists(), 'new run -> new folder'
    json.dump(res, open(out / 'view_results.json', 'w'), indent=1, ensure_ascii=False)


if __name__ == '__main__':
    sys.exit(main())
