"""Tests for d5_drop_path_v3 (run4 bin-aligned heading lattice). Model only."""
import hashlib, json, math, sys, unittest
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE / 'nav_cfg/real_maps'))
import d5_drop_path_v3 as P3
import se2_fixture_v2 as F
import se2_dpolicy_v1 as D

MAPS = HERE.parents[1] / 'artifacts/p3_maps_v1'
ENV = [[-.2, -.15], [.1, -.15], [.1, .15], [-.2, .15]]


def world(lat, L):
    layout = json.loads(F.LAYOUT_PATH.read_text()); fit = dict(layout['fits'][L])
    meta, blocked, _ = F._map(str(MAPS), L)
    return P3.make_world(lat, meta, blocked, ENV, D.objects(layout, {}, fit), fit), fit, layout


class T(unittest.TestCase):
    def test_v2_rule_file_unchanged(self):
        self.assertEqual(hashlib.sha256((HERE / 'nav_cfg/real_maps/d5_drop_path_v2.py').read_bytes()).hexdigest()[:8], '64072cd7')

    def test_map_lattice_is_run3_world(self):
        w, _, _ = world('map', 'A'); self.assertIs(type(w), D.World25)

    def test_aligned_headings_are_layout_lattice(self):
        for L in 'ABC':
            w, fit, _ = world('bin_aligned', L); base, _, _ = world('map', L)
            for a, b in zip(w.angles, base.angles):
                self.assertAlmostEqual(F.wrap(a + math.radians(fit['deg']) - b), 0., places=12)
            self.assertAlmostEqual(F.wrap(w.angles[0] + math.radians(fit['deg'])), 0., places=12)   # faces bin front

    def test_map_A_original_lattice_cannot_reach_psi0(self):
        base, fit, _ = world('map', 'A')
        m = min(abs(F.wrap(a + math.radians(fit['deg']))) for a in base.angles)
        self.assertGreater(m, .05); self.assertAlmostEqual(m, math.radians(4.), places=9)

    def test_aligned_cells_on_layout_grid(self):
        w, fit, _ = world('bin_aligned', 'A')
        for ix, iy in ((0, 0), (37, 51), (w.sw - 1, w.sh - 1)):
            lp = F.to_layout(w.cell_xy(ix, iy), fit)
            np.testing.assert_allclose(lp, w.lorigin + (np.array([ix, iy]) + .5) * .025, atol=1e-9)
        # lattice step along heading 0 moves +x in the layout by one cell
        p0 = F.to_layout(w.cell_xy(10, 10), fit); p1 = F.to_layout(w.cell_xy(10 + w.dirs[0][0], 10 + w.dirs[0][1]), fit)
        np.testing.assert_allclose(p1 - p0, [.025, 0.], atol=1e-9)

    def test_aligned_grid_covers_map(self):
        w, fit, _ = world('bin_aligned', 'A')
        corners = np.array([[0, 0], [w.w, 0], [0, w.h], [w.w, w.h]], float) * w.res + w.origin
        for c in F.to_layout(corners, fit):
            ix, iy = np.floor((c - w.lorigin) / w.sres).astype(int)
            self.assertTrue(0 <= ix < w.sw and 0 <= iy < w.sh)

    def test_start_state_roundtrip(self):
        w, fit, layout = world('bin_aligned', 'A')
        s = w.start_state(F.to_map(layout['start'][:2], fit), layout['start'][2] - math.radians(fit['deg']))
        lp = F.to_layout(w.cell_xy(s[0], s[1]), fit)
        self.assertLessEqual(np.max(np.abs(lp - layout['start'][:2])), .0125 + 1e-9)
        self.assertAlmostEqual(F.wrap(w.angles[s[2]] + math.radians(fit['deg']) - layout['start'][2]), 0., places=12)

    def test_tolerances_not_changed(self):
        R = P3.RULE['base_rule']
        self.assertEqual(R['grid'], dict(d=.01, psi=.10, e=.03)); self.assertEqual(R['nominal_only'], dict(psi=0., e=0.))
        self.assertEqual(R['stage1_d1'], [.10, .30, .02]); self.assertFalse(P3.RULE['tolerances_changed'])
        g, _, _ = P3.P2.classify(-.2 - .069 * math.cos(.049), 0., .049); self.assertEqual(g['psi'], 0.)
        g, _, _ = P3.P2.classify(-.2, 0., .051); self.assertNotEqual(g['psi'], 0.)


if __name__ == '__main__':
    unittest.main()
