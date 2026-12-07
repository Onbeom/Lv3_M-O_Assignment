"""Tests for standing_h0_v1 selection rule and helpers (no FCL)."""
import sys, unittest
from pathlib import Path
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import standing_h0_v1 as H


def grow(mode, item, f, p, b, rs, floor=.05):
    return [dict(mode=mode, item=item, frac=f, phi=p, bearing=b, r=r, ok=True, worst=dict(floor=dict(min_m=floor))) for r in rs]


class T(unittest.TestCase):
    def test_intervals(self):
        self.assertEqual(H.intervals([.30, .31, .32, .35, .36], .01), [[.30, .32], [.35, .36]])

    def test_pokeball_cap(self):
        self.assertTrue(H.frac_ok('pokeball_soda220', .80)); self.assertFalse(H.frac_ok('pokeball_soda220', .85))
        self.assertTrue(H.frac_ok('coke250', .90))

    def test_select_tol_and_q2(self):
        rows = []
        for p in H.PREREG['phi']:
            if abs(p) <= .05:
                for b in H.PREREG['bearing']: rows += grow('vertical', 'coke250', .9, p, b, [.30, .31, .32, .33, .34, .35, .36])
        carry = dict(rows=[dict(item='coke250', frac=.9, phi=p, ok=True) for p in H.PREREG['phi']])
        d5 = dict(rows=[dict(item='coke250', frac=.9, phi=p, d=.06, ok=True) for p in H.PREREG['phi']])
        res = H.select(dict(rows=rows), carry, d5)['coke250']
        self.assertEqual(res['chosen_mode'], 'vertical'); self.assertEqual(res['phi_tol'], .05)
        self.assertEqual(res['q2'], 'robust'); self.assertAlmostEqual(res['r_width'], .06)
        self.assertFalse(H.select(dict(rows=rows), carry, d5)['pokeball_soda220']['available'])

    def test_select_narrow_is_uncertain(self):
        rows = []
        for p in H.PREREG['phi']:
            for b in H.PREREG['bearing']: rows += grow('base', 'coke250', .8, p, b, [.30, .31])
        carry = dict(rows=[dict(item='coke250', frac=.8, phi=p, ok=True) for p in H.PREREG['phi']])
        d5 = dict(rows=[dict(item='coke250', frac=.8, phi=p, d=.06, ok=True) for p in H.PREREG['phi']])
        res = H.select(dict(rows=rows), carry, d5)['coke250']
        self.assertEqual(res['chosen_mode'], 'base'); self.assertEqual(res['phi_tol'], .10)
        self.assertEqual(res['q2'], 'nominal feasible, execution uncertain')

    def test_d5_missing_blocks_tol(self):
        rows = []
        for p in H.PREREG['phi']:
            for b in H.PREREG['bearing']: rows += grow('radial', 'coke250', .8, p, b, [.30])
        carry = dict(rows=[dict(item='coke250', frac=.8, phi=p, ok=True) for p in H.PREREG['phi']])
        d5 = dict(rows=[dict(item='coke250', frac=.8, phi=0., d=.06, ok=True)])
        res = H.select(dict(rows=rows), carry, d5)['coke250']
        self.assertFalse(res['available'])


if __name__ == '__main__':
    unittest.main()
