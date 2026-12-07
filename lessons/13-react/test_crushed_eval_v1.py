#!/usr/bin/env python3
"""Fake-data tests for CRUSHED-EVAL-01 (CPU, no GPU, no real crushed photos).

    PYTHONPATH=/usr/lib/python3/dist-packages ~/IsaacLab/.venv/bin/python -m pytest -q -p no:cacheprovider \
        lessons/13-react/test_crushed_eval_v1.py
"""
import json, sys
from pathlib import Path
import numpy as np
import pytest
from PIL import Image

sys.path.insert(0, str(Path(__file__).parent))
import crushed_eval_v1 as E
import orbit_ridge_v2 as RV


def test_crop2_identical_to_ridge_v2():
    rng = np.random.default_rng(0)
    im = Image.fromarray(rng.integers(0, 255, (480, 640, 3), np.uint8))
    gm = np.zeros((480, 640), bool)
    for box in ([200, 150, 60, 120], [0, 0, 30, 30], [600, 420, 50, 70], [-5, 300, 40, 40]):
        a, b = E.crop2(im, box), RV.crops(im, box, gm)
        for v in E.VARS:
            assert np.array_equal(np.asarray(a[v]), np.asarray(b[v])), (box, v)


def test_weighted_ridge_equals_ridge_v2_without_weights():
    rng = np.random.default_rng(1)
    x, y = rng.normal(size=(200, 12)), rng.integers(0, 3, 200)
    m1, m2 = E.fit_ridge_w(x, y, 3, 10.), RV.fit_ridge(x, y, 3, 10.)
    for k in m1:
        assert np.allclose(m1[k], m2[k])
    g = np.array([f'L{i % 4}' for i in range(200)])
    assert E.choose_alpha_w(x, y, 3, g) == RV.choose_alpha(x, y, 3, g)[0]


def test_synth_weight_total_equal():
    w = E.synth_weight(3479, 2915)
    assert np.isclose(w * 2915, 3479)


def fake_synth(n_per=40, seed=0):
    rng = np.random.default_rng(seed)
    S = []
    for c in E.TYPES:
        for st, n in (('crushed', n_per), ('intact', 3 * n_per)):
            for k in range(n):
                S.append(dict(id=f'{len(S):06d}', k=0, cls=c, state=st, lying=bool(rng.random() < .2),
                              group=f'S{len(S) % 3}'))
    return S


def test_bprime_matched_and_fixed():
    S = fake_synth()
    a, b = E.bprime_sample(S), E.bprime_sample(S)
    assert a == b and all(S[i]['state'] == 'intact' for i in a)
    for c in E.TYPES:
        for ly in (False, True):
            n_cr = sum(1 for r in S if r['state'] == 'crushed' and r['cls'] == c and r['lying'] == ly)
            assert sum(1 for i in a if S[i]['cls'] == c and S[i]['lying'] == ly) == n_cr


def test_c4_metric_and_missing_class():
    lap = ['A', 'A', 'B', 'B', 'B', 'B', 'C', 'C']
    cls = ['can', 'can', 'can', 'can', 'can', 'can', 'pet', 'pet']
    hit = [1, 1, 0, 0, 0, 1, 1, 0]
    r = E.c4(lap, cls, hit)
    assert r['per_class']['can']['acc'] == pytest.approx((1 + .25) / 2)       # lap mean, not row mean (.5)
    assert r['score'] == pytest.approx(((1 + .25) / 2 + .5) / 2)
    assert r['missing'] == ['pack']


def _c(score_by_class, laps=2):
    pc = {c: dict(laps=laps, acc=s) for c, s in score_by_class.items()}
    pl = {f'{c}{i}': dict(cls=c, n=10, acc=s) for c, s in score_by_class.items() for i in range(laps)}
    return dict(score=float(np.mean(list(score_by_class.values()))), per_class=pc, per_lap=pl,
                missing=[c for c in E.TYPES if c not in score_by_class])


def test_decide_rules():
    base = _c({'can': .6, 'pet': .6, 'pack': .6})
    up = _c({'can': .7, 'pet': .7, 'pack': .7})
    lo = _c({'can': .9, 'pet': .9, 'pack': .9})
    assert E.decide(base, up, base, lo, lo)['verdict'] == '합성 찌그러짐이 도움 됨'
    assert E.decide(base, up, _c({'can': .69, 'pet': .69, 'pack': .69}), lo, lo)['verdict'] == '합성 추가의 일반 효과, 찌그러짐 특유 근거 없음'
    assert E.decide(base, up, base, lo, _c({'can': .85, 'pet': .85, 'pack': .85}))['verdict'] == '근거 없음'      # cond2 fails
    assert E.decide(base, _c({'can': .64, 'pet': .64, 'pack': .64}), base, lo, lo)['verdict'] == '근거 없음'      # +.04 < .05
    top = _c({'can': .96, 'pet': .96, 'pack': .96})
    assert E.decide(top, top, top, lo, lo)['verdict'] == '판정 불가(천장)'
    d = E.decide(base, _c({'can': .9, 'pet': .6, 'pack': .55}), base, lo, lo)
    assert d['gain_one_class_only'] and set(d['gain_per_lap']) == set(base['per_lap'])
    one = _c({'can': .6, 'pet': .6, 'pack': .6}, laps=1)
    assert E.decide(one, _c({'can': .7, 'pet': .7, 'pack': .7}, 1), one, lo, lo)['verdict'].endswith('(참고)')
    two = _c({'can': .6, 'pet': .6})
    assert E.decide(two, _c({'can': .7, 'pet': .7}), two, lo, lo)['verdict'].endswith('(참고)')


def _e2_world(synth_crushed_informative, seed=0, d=24):
    """Real uncrushed: type signal in dims 0-5. Crushed real: signal moves to dims 6-11 (crushing changes the look).
    Synthetic intact: dims 0-5. Synthetic crushed: dims 6-11 if informative, else noise."""
    rng = np.random.default_rng(seed)
    M1, M2 = np.zeros((3, d)), np.zeros((3, d))
    M1[np.arange(3), np.arange(3)] = 4; M1[np.arange(3), np.arange(3) + 3] = 4
    M2[np.arange(3), np.arange(3) + 6] = 4; M2[np.arange(3), np.arange(3) + 9] = 4
    noise = lambda n: rng.normal(0, 1, (n, d))
    yr = np.repeat(np.arange(3), 80)
    lapr = np.array([f'R{k}_{j}' for k in range(3) for j in range(2) for _ in range(40)])
    Xr = M1[yr] + noise(len(yr))
    yc = np.repeat(np.arange(3), 60)
    lapc = np.array([f'C{k}_{j}' for k in range(3) for j in range(2) for _ in range(30)])
    Xc = M2[yc] + noise(len(yc))
    S = fake_synth(n_per=60, seed=seed)
    ys = np.array([E.TYPES.index(r['cls']) for r in S])
    cr = np.array([r['state'] == 'crushed' for r in S])
    Xs = np.where(cr[:, None], M2[ys] if synth_crushed_informative else 0, M1[ys]) + noise(len(S))
    gs = np.array([r['group'] for r in S])
    return E.e2_core(Xr, yr, lapr, {'main': Xc}, yc, lapc, Xs, ys, gs, cr, E.bprime_sample(S))


def test_e2_synthetic_crushed_helps():
    r = _e2_world(True)
    d = r['decision']['main']
    assert d['verdict'] == '합성 찌그러짐이 도움 됨', d
    assert r['n_bprime'] == r['n_synth_crushed']


def test_e2_uninformative_synthetic_is_no_evidence():
    d = _e2_world(False)['decision']['main']
    assert d['verdict'] == '근거 없음', d


def test_box_table_splits_edited():
    rows = [dict(box_rev=[100, 100, 50, 50], box_auto=[100, 100, 50, 50], box_edited=False),
            dict(box_rev=[100, 100, 50, 50], box_auto=[300, 300, 50, 50], box_edited=True)]
    t = E.box_table(rows, [[102, 100, 50, 50], [102, 100, 50, 50]], [200, 200, 50, 50])
    assert t['edited']['n'] == 1 and t['unedited_circular']['n'] == 1 and t['conclusion_rows'] == 'edited'
    assert t['unedited_circular']['auto']['iou_mean'] == 1.0 and t['edited']['auto']['iou_mean'] == 0.0


def test_base_item_and_type():
    assert E.base_item('coke250_crushed1') == 'coke250'
    assert E.TYPE_OF_ITEM[E.base_item('chocoemong190_choco_crushed2')] == 'pack'
    with pytest.raises(AssertionError):
        E.base_item('sprite_crushed1')


def test_prereg_guards(tmp_path, monkeypatch):
    multi = tmp_path / 'multi'
    assert E.crushed_laps_present(multi) == []
    (multi / 'run_1208_1000' / 'coke250_crushed1_standing_20261208-100000').mkdir(parents=True)
    (multi / 'run_1208_1000' / 'coke250_standing_20261208-100500').mkdir(parents=True)
    assert E.crushed_laps_present(multi) == ['run_1208_1000/coke250_crushed1_standing_20261208-100000']
    out = tmp_path / 'out'
    out.mkdir()
    code = tmp_path / 'code.py'
    code.write_text('x = 1\n')
    with pytest.raises(AssertionError):
        E.check_prereg(out, code)                                          # no prereg
    (out / 'prereg_v1.json').write_text(json.dumps(dict(code_sha256=E.sha(code), crushed_laps_at_prereg=[], version=1)))
    assert E.check_prereg(out, code)['version'] == 1
    (out / 'prereg_v2.json').write_text(json.dumps(dict(code_sha256=E.sha(code), crushed_laps_at_prereg=['x'], version=2)))
    with pytest.raises(AssertionError):
        E.check_prereg(out, code)                                          # latest written after photos
    (out / 'prereg_v2.json').unlink()
    code.write_text('x = 2\n')
    with pytest.raises(AssertionError):
        E.check_prereg(out, code)                                          # code changed after prereg


def test_synth_rows_on_real_labels():
    S = E.synth_rows()
    n = {(c, s): sum(1 for r in S if r['cls'] == c and r['state'] == s) for c in E.TYPES for s in ('crushed', 'intact')}
    assert n == {('can', 'crushed'): 888, ('can', 'intact'): 1832, ('pet', 'crushed'): 1108, ('pet', 'intact'): 2199,
                 ('pack', 'crushed'): 919, ('pack', 'intact'): 1780}
    assert all(r['box'][2] > 0 and r['box'][3] > 0 for r in S)
    assert len({r['group'] for r in S}) == 6
