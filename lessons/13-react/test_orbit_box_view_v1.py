#!/usr/bin/env python3
"""Fake-data tests for ORBIT-BOXVIEW-01 (CPU, no real features, no GPU).

    PYTHONPATH=/usr/lib/python3/dist-packages ~/IsaacLab/.venv/bin/python -m pytest -q -p no:cacheprovider \
        lessons/13-react/test_orbit_box_view_v1.py
(venv has torch but no pytest; system python3 has pytest but no torch -> 4 tests fail there.)
"""
import sys
from pathlib import Path
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent))
import orbit_box_head_v1 as A
import orbit_view_ridge_v1 as B


# ---------- A: box head ----------
def test_encode_decode_roundtrip():
    for box in ([169, 112, 83, 146], [0, 0, 20, 20], [600, 440, 40, 40], [301.5, 77.25, 55, 90]):
        k, t = A.encode(box)
        assert np.allclose(A.decode(k, t), box, atol=1e-3)


def test_iou_centre():
    assert A.iou([0, 0, 10, 10], [0, 0, 10, 10]) == pytest.approx(1)
    assert A.iou([0, 0, 10, 10], [5, 0, 10, 10]) == pytest.approx(50 / 150)
    assert A.centre_err([0, 0, 10, 10], [3, 4, 10, 10]) == pytest.approx(5)


def fake_rows(n_laps=4, per=40, seed=1):
    rng = np.random.default_rng(seed)
    R = []
    for l in range(n_laps):
        for i in range(per):
            cx, cy = 210 + rng.normal(0, 40), 200 + rng.normal(0, 30)
            w, h = 80 + rng.normal(0, 8), 130 + rng.normal(0, 10)
            b = [cx - w / 2, cy - h / 2, w, h]
            R.append(dict(lap=f'L{l}', item=f'I{l % 2}', box_rev=b, box_auto=[x + rng.normal(0, 15) for x in b],
                          box_edited=bool(i % 5 == 0)))
    return R


def run_head(R, X):
    lap = np.array([r['lap'] for r in R])
    pred, _ = A.evaluate(R, X, [(l, lap == l) for l in sorted(set(lap))], 'cpu')
    return A.table(R, pred)['all']


def test_head_equals_location_prior_when_features_are_noise():
    """BV2: features with no position information -> head is no better than the training-lap mean box."""
    R = fake_rows()
    X = np.random.default_rng(2).normal(size=(len(R), A.G, A.G, 8)).astype(np.float16)
    t = run_head(R, X)
    assert t['head']['iou_mean'] <= t['prior_a']['iou_mean'] + .05, t
    assert t['head']['centre_px_median'] >= t['prior_a']['centre_px_median'] - 8, t


def test_head_learns_location_prior_from_constant_features():
    """Position-prior only: constant features -> the per-cell bias reproduces the training-lap location prior."""
    R = fake_rows()
    t = run_head(R, np.zeros((len(R), A.G, A.G, 8), np.float16))
    assert abs(t['head']['centre_px_median'] - t['prior_a']['centre_px_median']) < 15, t
    assert t['head']['iou_mean'] <= t['prior_a']['iou_mean'] + .05, t


def test_head_finds_box_when_features_mark_it():
    """Positive control: a feature spike at the box-centre cell -> head clearly beats the location prior."""
    R = fake_rows()
    X = np.random.default_rng(3).normal(0, .3, size=(len(R), A.G, A.G, 8)).astype(np.float32)
    for n, r in enumerate(R):
        k, _ = A.encode(r['box_rev'])
        i, j = divmod(k, A.G)
        X[n, i, j, 0] += 4
    t = run_head(R, X.astype(np.float16))
    assert t['head']['iou_mean'] > t['prior_a']['iou_mean'] + .1, t
    assert t['head']['centre_px_median'] < 15, t


def test_test_lap_never_in_training(monkeypatch):
    R = fake_rows(n_laps=3, per=10)
    X = np.zeros((len(R), A.G, A.G, 4), np.float16)
    seen = []
    orig = A.Head.fit

    def spy(self, X_, idx, boxes):
        seen.append(set(R[i]['lap'] for i in idx))
        return orig(self, X_, idx, boxes)
    monkeypatch.setattr(A, 'EPOCHS', 1)
    monkeypatch.setattr(A.Head, 'fit', spy)
    lap = np.array([r['lap'] for r in R])
    A.evaluate(R, X, [(l, lap == l) for l in sorted(set(lap))], 'cpu')
    assert seen == [{'L1', 'L2'}, {'L0', 'L2'}, {'L0', 'L1'}]


def test_disk_guard_value():
    need = 3479 * A.G * A.G * A.C * 2 / 2 ** 30
    assert 5.0 < need < 5.2 and A.MIN_FREE_GB == 10.0


# ---------- B: view angle ----------
@pytest.mark.parametrize('p', [72, 180, 360])
def test_fold_unfold(p):
    a = np.linspace(-720, 720, 2881)
    back = B.from_target(B.to_target(a, p), p)
    assert np.allclose(B.circ_err(back, B.fold(a, p), p), 0, atol=1e-6)
    assert np.allclose(B.circ_err(a, a + p, p), 0, atol=1e-9)          # one period apart = same view
    assert np.allclose(B.circ_err(np.zeros(1), np.full(1, p / 2), p), p / 2)


@pytest.mark.parametrize('p', [72, 180, 360])
def test_ridge_recovers_known_angles(p):
    """Fake features = random linear map of (cos, sin)(2 pi a / p) + noise; leave-one-lap-out recovers a."""
    rng = np.random.default_rng(p)
    M = rng.normal(size=(2, 64))
    rows, X = [], []
    for l in range(3):
        a = np.mod(np.arange(0, 360, 1.2) + rng.normal(0, 1, 300), 360)
        for x in a:
            rows.append(dict(rel=float(x), lap=f'L{l}', split='train'))
        X.append(B.to_target(a, p) @ M + rng.normal(0, .05, (len(a), 64)))
    res = B.run_group(np.concatenate(X), rows, dict(p=p, mode='lap'))
    assert res['pooled']['err_median'] < 2.0, res['pooled']
    assert res['pooled']['acc3'] > .95, res['pooled']


def test_ridge_noise_is_chance():
    rng = np.random.default_rng(0)
    rows = [dict(rel=float(x), lap=f'L{k % 3}', split='train') for k, x in enumerate(rng.uniform(0, 360, 600))]
    res = B.run_group(rng.normal(size=(600, 32)), rows, dict(p=180, mode='lap'))
    assert res['pooled']['err_median'] > 30, res['pooled']             # uniform guess median = 45


def test_wrong_period_fails_and_separate_fit_recovers():
    """Truth symmetric at p 90: fitting at p 180 is chance (linear ridge cannot double the period);
    a separate fit at p 90 recovers it. Hence the p 90 reference is its own fit."""
    rng = np.random.default_rng(5)
    M = rng.normal(size=(2, 32))
    rows, X = [], []
    for l in range(3):
        a = rng.uniform(0, 360, 300)
        rows += [dict(rel=float(x), lap=f'L{l}', split='train') for x in a]
        X.append(B.to_target(a, 90) @ M + rng.normal(0, .05, (300, 32)))
    X = np.concatenate(X)
    wrong = B.run_group(X, rows, dict(p=180, ref_p=90, mode='lap'))['pooled']
    right = B.run_group(X, rows, dict(p=90, mode='lap'))['pooled']
    assert wrong['err_median'] > 30 and right['err_median'] < 2, (wrong, right)


def test_within_lap_uses_train_val_only():
    rng = np.random.default_rng(7)
    M = rng.normal(size=(2, 16))
    a = np.mod(np.arange(0, 360, 1.0), 360)
    split = np.where(np.mod(a, 60) < 6, 'val', np.where(np.mod(a, 60) < 11, 'gap', 'train'))
    rows = [dict(rel=float(x), lap='C', split=s) for x, s in zip(a, split)]
    res = B.run_group(B.to_target(a, 180) @ M + rng.normal(0, .02, (360, 16)), rows, dict(p=180, mode='within'))
    assert res['within_lap']['n'] == int((split == 'val').sum())


def test_groups_on_real_index():
    """BV1 group membership on the real index (reads index/lap_ref only)."""
    R, _ = B.load()
    laps = {n: sorted({r['lap'].rsplit('_', 1)[0] for r in R if g['sel'](r)}) for n, g in B.GROUPS.items()}
    assert len(laps['box180']) == 6 and len(laps['pent72']) == 2 and len(laps['bottle360']) == 2
    assert laps['can180'] == ['coke250_lying']
    assert not any('coke250_standing' in l for v in laps.values() for l in v)
    r0 = next(r for r in R if r['lap'].startswith('coke250_lying') and r['i'] == 236)
    assert abs(r0['rel']) < 1e-6 or abs(r0['rel'] - 360) < 1e-6         # user face-on frame -> 0


def test_bottle_capright_fix_only_nolabel_lying():
    g = B.GROUPS['bottle360_capright']
    assert g['ref_fix'] == {'pokeball_soda220_nolabel_lying_20261207-165306': 180.0} and g['p'] == 360
    assert all('ref_fix' not in B.GROUPS[n] for n in ('box180', 'pent72', 'bottle360', 'can180'))

