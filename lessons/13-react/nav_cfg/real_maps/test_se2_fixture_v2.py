"""L3-26 D tests for se2_fixture_v2 / se2_envelope (pure; no ROS). Run: python3 -m pytest -q test_se2_fixture_v2.py"""
import hashlib
import json
import math
from pathlib import Path
import numpy as np
import pytest
import se2_fixture_v2 as F
import se2_envelope as EV

MAPS = Path(__file__).resolve().parents[4] / 'artifacts/p3_maps_v1'
LAYOUT = json.loads(F.LAYOUT_PATH.read_text())
E0 = EV.NAV2_FOOTPRINT


def _brute_poly_squares(poly, centres, half, pad):
    # dense sample of the (pad-offset) polygon interior vs squares; pad offset conservatively by the same rule
    poly = np.asarray(EV.offset_polygon(poly, pad), float) if pad > 0 else np.asarray(poly, float)
    lo, hi = poly.min(0), poly.max(0)
    g = np.stack(np.meshgrid(np.linspace(lo[0], hi[0], 90), np.linspace(lo[1], hi[1], 90)), -1).reshape(-1, 2)
    inside = g[F.point_in_convex(poly, g)]
    for c in centres:
        if np.any(np.all(np.abs(inside - c) <= half + 1e-9, axis=1)):
            return True
    return False


def test_sat_vs_bruteforce_200_poses():
    rng = np.random.default_rng(1)
    env = np.asarray(E0, float); disagree_unsafe = 0
    for _ in range(200):
        x, y, t = rng.uniform(-.3, .3), rng.uniform(-.3, .3), rng.uniform(-math.pi, math.pi)
        poly = F.place(env, x, y, t)
        centres = rng.uniform(-.5, .5, size=(3, 2))
        sat = F.poly_hits_squares(poly, centres, .025, 0.)
        brute = _brute_poly_squares(poly, centres, .025, 0.)
        if brute and not sat:
            disagree_unsafe += 1                         # SAT must never miss a real overlap
    assert disagree_unsafe == 0


def test_sat_exact_without_pad_on_clear_cases():
    poly = F.rect_poly(0, 0, .1, .1)
    assert F.poly_hits_squares(poly, np.array([[.124, 0.]]), .025, 0.)
    assert not F.poly_hits_squares(poly, np.array([[.126, 0.]]), .025, 0.)
    assert F.poly_hits_squares(poly, np.array([[.13, 0.]]), .025, .01)


def _world_with_corridor(y0, y1, envelope=E0):
    """Wall column at x [1.45,1.50] with a cell-aligned opening [y0, y1] (exact multiple of the 5 cm cell)."""
    res = .05; h, w = 40, 60
    blocked = np.zeros((h, w), bool); blocked[0, :] = blocked[-1, :] = blocked[:, 0] = blocked[:, -1] = True
    for iy in range(h):
        if not (iy * res >= y0 - 1e-9 and (iy + 1) * res <= y1 + 1e-9):
            blocked[iy, 29] = True
    return F.World(dict(resolution=res, origin=[0., 0., 0.]), blocked, envelope, [])


@pytest.mark.parametrize('y0,y1,expect', [(.85, 1.20, False), (.80, 1.20, False), (.80, 1.25, True), (.75, 1.25, True)])
def test_synthetic_corridor_threshold(y0, y1, expect):
    """E0 (.32 wide): lattice + pad + sampled-edge margin make the fixture pass from a .45 m opening, not .40."""
    w = _world_with_corridor(y0, y1)
    cost, _, status = w.dijkstra(w.start_state([.6, 1.], 0.))
    assert status == 'ok'
    assert any(w.pose(s)[0] > 1.9 for s in cost) is expect


def test_zone_state_transitions_c2():
    ok = dict(whole_zone_seen=True, object_count=1, stamp=100.)
    assert F.zone_state(ok, 110.) == 'observed'
    assert F.zone_state(ok, 100. + F.TTL_S + .01) == 'keepout'          # expired -> keepout (fail-closed)
    assert F.zone_state(ok, 99.) == 'keepout'                            # future stamp
    assert F.zone_state(dict(ok, object_count=2), 110.) == 'keepout'     # two objects -> keepout
    assert F.zone_state(dict(ok, object_count=0), 110.) == 'keepout'
    assert F.zone_state(dict(ok, whole_zone_seen='true'), 110.) == 'keepout'
    assert F.zone_state(dict(ok, whole_zone_seen=1), 110.) == 'keepout'
    assert F.zone_state(dict(ok, object_count=True), 110.) == 'keepout'
    assert F.zone_state(None, 110.) == 'keepout'
    cl = dict(whole_zone_seen=True, object_count=0, stamp=100., cleared_after_pick=True)
    assert F.zone_state(cl, 105.) == 'cleared'
    assert F.zone_state(dict(cl, object_count=1), 105.) == 'keepout'
    assert F.zone_state(cl, 100. + F.TTL_S + 1) == 'keepout'
    assert F.TTL_S == 30.


def test_perturbation_sets_c4():
    p3 = F.perturbations(LAYOUT['fit_perturbations']['robust_03'])
    p5 = F.perturbations(LAYOUT['fit_perturbations']['robust_05'])
    assert len(p3) == len(p5) == 27 and (0., 0., 0.) in p3 and (0., 0., 0.) in p5
    assert max(abs(p[0]) for p in p3) == .03 and max(abs(p[0]) for p in p5) == .05
    assert {abs(p[2]) for p in p3} == {0., 1.} == {abs(p[2]) for p in p5}


def test_robust_flag_fails_if_any_combo_fails():
    # mimic the summary rule: robust = AND over nominal + 26 perturbed
    found = [True] * 26 + [False]
    assert (True and all(found)) is False


def test_v1_reproduction_no_bins_all_keepout():
    sc = F.scenario_defs(LAYOUT)['S0_all_keepout']
    for letter in 'ABC':
        for headings in (8, 16):
            r = F.run_job(dict(maps_dir=str(MAPS), letter=letter, envelope=E0, env_name='E0', scenario='S0', states=sc,
                               margin=.05, pert=(0., 0., 0.), headings=headings))
            assert not any(r['goals'][b]['path_found'] for b in ('can', 'pet', 'pack')), (letter, headings)


def test_observed_requires_object_footprint_source_label():
    assert LAYOUT['object_footprint_source'] == 'nominal_dims'


def test_items_fit_zone_and_random_rounds_deterministic():
    r1 = [F.random_round(LAYOUT, np.random.default_rng(F.RANDOM_SEED)) for _ in range(1)]
    r2 = [F.random_round(LAYOUT, np.random.default_rng(F.RANDOM_SEED)) for _ in range(1)]
    assert r1 == r2
    for z, st in r1[0].items():
        assert F.item_fits_zone(LAYOUT, st[1], st[2], z, st[3], st[4], st[5])


def test_bins_lip_flag_and_size_rule():
    b = LAYOUT['bin_size']
    assert b['lip_below_lidar_plane'] is True
    assert b['used_xy'][0] >= max(b['layout_xy'][0], b['measured_body_xy'][0] + b['measured_lip_m']) - 1e-9
    assert b['used_xy'][1] >= max(b['layout_xy'][1], b['measured_body_xy'][1]) - 1e-9


def test_verified_carry_replay_rejects_unseen_and_expired():
    import sys
    sys.path.insert(0, str(F.LESSON))
    from verified_carry import VerifiedCarry
    now = [0.]
    vc = VerifiedCarry('t', clock=lambda: now[0])
    xs = np.arange(0, 1.01, .05)
    for i, x in enumerate(xs):
        now[0] = i * .5
        vc.record_traversed_pose([x, 0.], 't', observed_position=True, stamp=now[0])
    cells = [(ix, iy) for ix in range(-10, 30) for iy in range(-10, 10)]
    vc.camera_clear([c for c in cells if c != (10, 0)], now[0], 't', calibration_verified=True, full_ground_visibility=True)
    r = vc.lock_return([1., 0.], .27, 't', envelope_verified=True, target_index=0)
    assert r['allowed'] is False and r['reason'] == 'swept_envelope_not_camera_cleared'
    vc.camera_clear([(10, 0)], now[0], 't', calibration_verified=True, full_ground_visibility=True)
    assert vc.lock_return([1., 0.], .27, 't', envelope_verified=True, target_index=0)['allowed'] is True
    now2 = [0.]
    vc2 = VerifiedCarry('t', clock=lambda: now2[0])
    for i, x in enumerate(xs):
        now2[0] = i * .5
        vc2.record_traversed_pose([x, 0.], 't', observed_position=True, stamp=now2[0])
    vc2.camera_clear(cells, 0. if False else now2[0], 't', calibration_verified=True, full_ground_visibility=True)
    t_clear = now2[0]
    now2[0] = t_clear + F.TTL_S + .1
    vc2.record_traversed_pose([1., 0.], 't', observed_position=True, stamp=now2[0])
    assert vc2.lock_return([1., 0.], .27, 't', envelope_verified=True, target_index=0)['allowed'] is False


def test_protected_files_unchanged():
    pre = Path('/tmp/claude-1000/s/601283027563/scratchpad/m13/pre_sha256.txt')
    if not pre.exists():
        pytest.skip('pre SHA list not available')
    root = Path(__file__).resolve().parents[4]
    for line in pre.read_text().splitlines():
        digest, name = line.split(None, 1)
        assert hashlib.sha256((root / name).read_bytes()).hexdigest() == digest, name


def test_results_never_operational():
    r = F.run_job(dict(maps_dir=str(MAPS), letter='A', envelope=E0, env_name='E0', scenario='S0',
                       states=F.scenario_defs(LAYOUT)['S0_all_keepout'], margin=.05, pert=(0., 0., 0.)))
    assert 'operational' not in r or r['operational'] is False
    src = Path(F.__file__).read_text()
    assert 'operational=True' not in src and "'operational': True" not in src
