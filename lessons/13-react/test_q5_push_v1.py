"""Tests for q5_push_v1 geometry helpers (Lv3 L3-40 M2, L3-41 N4). Model only."""
import math, sys, unittest
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import q5_push_v1 as Q


class T(unittest.TestCase):
    def test_route_prestated(self):
        self.assertEqual(Q.ROUTE, 'chocoemong190_50y/lying/g0.8'); self.assertIn('UNDECIDED', Q.RULE['current_limit'])

    def test_tip_angle(self):
        self.assertAlmostEqual(math.degrees(Q.TIP), 17.4, places=1)

    def test_item_pose_standing_and_rest(self):
        T0 = Q.item_T(.31, 0., 1, 0.); np.testing.assert_allclose(T0[:3, 3], [Q.AX() + .31, 0., .059], atol=1e-9)
        T1 = Q.item_T(.31, 0., 1, math.pi / 2)
        self.assertAlmostEqual(T1[2, 3], .0185, places=9)                  # rests on the 118 x 50 face (height .037)
        self.assertGreater(T1[1, 3], 0.)                                     # s=+1 at beta 0 falls toward +y (ccw tangent)
        pts = Q.item_pts(T1); self.assertAlmostEqual(np.ptp(pts[:, 2]), .037, places=9)

    def test_alpha_monotone_and_clip(self):
        a = [Q.alpha_for(u, .118) for u in (0., .01, .02, .03, .2)]
        self.assertTrue(all(x <= y + 1e-12 for x, y in zip(a, a[1:]))); self.assertAlmostEqual(a[-1], Q.TIP)
        self.assertGreater(Q.alpha_free(.04, .118), Q.TIP)

    def test_fall_region_away_from_body(self):
        f, b, a, u = Q.region_points(.31, 0., 1, -.2, .1, [])
        self.assertFalse(Q.in_body(f)); self.assertEqual(len(a), 0)


if __name__ == '__main__':
    unittest.main()
