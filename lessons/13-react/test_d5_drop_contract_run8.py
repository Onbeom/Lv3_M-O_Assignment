"""Tests for the run8 rule file (Lv3 L3-44 R3, AA1~AA5). Model only, no device. Run in its own process
(importing run8 wraps d5_drop_contract_v1.item_local in memory)."""
import math, sys, unittest
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import d5_drop_contract_run8 as R


class T(unittest.TestCase):
    def test_prestated_constants(self):
        self.assertEqual(R.G8, [.94, .98, 1.00]); self.assertEqual(R.DZ, [.0075, .010, .0125, .015])
        self.assertEqual(R.PATCH_MIN_M, .005); self.assertEqual(R.PERCEPTION_BOUND, .010); self.assertFalse(R.RULE['operational'])
        self.assertEqual(R.T_ITEMS, ['coke250', 'pokeball_soda220']); self.assertEqual(R.T_G, [1.0, 1.2])
        self.assertEqual(len(R.combos()), 12)

    def test_keys_roundtrip(self):
        ks = [R.ckey(g, dz) for g, dz in R.combos()]; self.assertEqual(len(set(ks)), 12)
        for (g, dz), k in zip(R.combos(), ks):
            self.assertEqual(R.parse(k), (g, dz)); self.assertEqual(k.split('/')[0], R.ITEM)   # P3.job reads the item name only

    def test_dz_model_lowers_item_in_world(self):
        it = R.C1.PREREG['items'][R.ITEM]
        for g in R.G8:
            T0 = R._ORIG_ITEM_LOCAL(it, 'lying', g, .8, 0.)
            for dz in R.DZ:
                T = R.C1.item_local(it, 'lying', g, R.DZ_TAG + dz, 0.); Rw = R.C1.rot_y(g)
                np.testing.assert_allclose(T[:3, :3], T0[:3, :3], atol=1e-12)
                np.testing.assert_allclose(Rw @ (T[:3, 3] - T0[:3, 3]), [0, 0, -dz], atol=1e-12)
        T0 = R._ORIG_ITEM_LOCAL(it, 'lying', .9, .8, 0.); np.testing.assert_allclose(R.C1.item_local(it, 'lying', .9, .8, 0.), T0)

    def test_grip_height_raised_by_dz(self):
        base = R.C1.grasp_feasible(dict(item=R.ITEM, posture='lying', phi_g=.98, frac=.8))['grip_z']
        for dz in R.DZ:
            self.assertAlmostEqual(R.C1.grasp_feasible(R.combo(.98, dz))['grip_z'], round(base + dz, 4), places=4)

    def test_contact_ok_rule(self):
        ok = dict(reachable=True, patch_h_m=.005); self.assertTrue(R.contact_ok(dict(l=ok, r=ok)))
        self.assertFalse(R.contact_ok(dict(l=ok, r=dict(ok, patch_h_m=.0049))))
        self.assertFalse(R.contact_ok(dict(l=ok, r=dict(ok, reachable=False))))
        self.assertFalse(R.contact_ok(dict(l=ok, r=None))); self.assertFalse(R.contact_ok({}))

    def test_summarise_window_lateral_in_window_only(self):
        rows = [dict(r=.25, passed=True, lateral_clear_m=.02, contact=None), dict(r=.255, passed=True, lateral_clear_m=.012, contact=None),
                dict(r=.26, passed=True, lateral_clear_m=.011, contact=None), dict(r=.265, passed=False, fails={'x': 1}),
                dict(r=.27, passed=True, lateral_clear_m=.001, contact=None)]
        s = R.summarise_z2(rows)
        self.assertEqual(s['window'], (.25, .26)); self.assertEqual(s['half_radial'], .005); self.assertEqual(s['lateral_clear_m'], .011)
        self.assertEqual(s['z3'], 'no_execution_evidence'); self.assertEqual(s['fail_counts'], {'x': 1})

    def test_contact_patch_box_and_cylinder(self):
        c = R.combo(.98, .010); gz = R.C1.grasp_feasible(c)['grip_z']; q = R.C1.ik_ee((R.R7.AX() + .26, 0., gz), .98)
        self.assertIsNotNone(q); T, zerr = R.floor_T(R.ITEM, c, q); self.assertLess(abs(zerr), 1e-6)
        cp = R.contact_patch(q, R.ITEM, T); self.assertTrue(R.contact_ok(cp), cp)
        ct = dict(item='coke250', posture='lying', phi_g=1.0, frac=R.C2.PREREG['standing_frac']); gf = R.C1.grasp_feasible(ct)
        self.assertIsNotNone(gf['r_ok']); r = round((gf['r_ok'][0] + gf['r_ok'][1]) / 2, 3)
        qt = R.C1.ik_ee((R.R7.AX() + r, 0., gf['grip_z']), 1.0); Tt, _ = R.floor_T('coke250', ct, qt)
        cpt = R.contact_patch(qt, 'coke250', Tt)
        for v in cpt.values():
            if v: self.assertGreater(v['travel_m'], -.02); self.assertLessEqual(v['patch_z'][0], v['patch_z'][1])

    def test_fcl8_matches_fcl7_for_chocoemong(self):
        c = R.combo(.98, .010); gz = R.C1.grasp_feasible(c)['grip_z']; q = R.C1.ik_ee((R.R7.AX() + .26, 0., gz), .98)
        T, _ = R.floor_T(R.ITEM, c, q)
        a, b = R.fcl8(q, R.GRIP_OPEN, R.ITEM, T), R.R7.fcl7(q, R.GRIP_OPEN, T)
        self.assertEqual(a, b); self.assertGreaterEqual(a['finger_floor']['min_m'], R.CONTACT_MIN)   # raised grip clears the floor


if __name__ == '__main__':
    unittest.main()
