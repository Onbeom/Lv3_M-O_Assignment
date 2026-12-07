"""gripper_model_v2 tests (Lv3 L3-49 K2-c). Pure geometry."""
import json
import math
import unittest
from pathlib import Path

import numpy as np

import gripper_model_v2 as GM

A1 = json.loads((Path(__file__).resolve().parents[2] / 'artifacts/user_measurements_20261207/gripper_A1.json').read_text())


class Measured(unittest.TestCase):
    def test_constants_from_measurement(self):
        m = A1['measured']
        self.assertAlmostEqual(GM.TIP_GAP_OPEN * 1e3, m['a1_max_open_pad_tip_mm']); self.assertAlmostEqual(GM.ROOT_GAP_OPEN * 1e3, m['a2_max_open_pad_root_mm'])
        self.assertAlmostEqual(GM.CLOSED_TIP_GAP * 1e3, m['a3_closed_mm'])
        self.assertAlmostEqual(GM.PAD_LEN * 1e3, m['d_pad_mm']['length']); self.assertAlmostEqual(GM.PAD_WIDTH * 1e3, m['d_pad_mm']['width'])
        self.assertAlmostEqual(GM.PAD_PROUD * 1e3, m['d_pad_mm']['protrusion_from_finger'])
        self.assertAlmostEqual(GM.TAPER_DEG, A1['real_pad_taper']['deg'], places=1)
        self.assertEqual((GM.C_MAX, GM.C_Z2), (.002, .002))

    def test_lateral_table_reproduced(self):
        for key, w in (('coke250_standing', .0525), ('pokeball_standing_effective(=80-2*10.81 FCL)', .0584), ('chocoemong_lying_50face', .050), ('chocoemong_37face', .037)):
            t = A1['lateral_clearance_mm'][key]; L = GM.lateral_clearance(w)
            self.assertAlmostEqual(L['tip'] * 1e3, t['real_tip_per_side'], places=2, msg=key); self.assertAlmostEqual(L['root'] * 1e3, t['real_root_per_side'], places=2, msg=key)
            self.assertAlmostEqual(L['tip_after_margin'] * 1e3, t['real_tip_budget_after_pass3'], places=2, msg=key)
            self.assertAlmostEqual(L['root_after_margin'] * 1e3, t['real_root_budget_after_pass3'], places=2, msg=key)

    def test_pokeball_usable_pad(self):
        self.assertAlmostEqual(GM.usable_pad_from_tip(.0584) * 1e3, A1['pokeball_usable_pad_from_tip_mm'], places=1)
        self.assertAlmostEqual(GM.usable_pad_from_tip(.020), GM.PAD_LEN)
        self.assertEqual(GM.usable_pad_from_tip(.080), 0.)


class C(unittest.TestCase):
    def test_c_range(self):
        for c in (0., .001, .0019, .002): GM.check_c(c)
        for c in (-.0001, .0021, float('nan'), float('inf'), True, None, '1'):
            with self.assertRaises((ValueError, TypeError)): GM.check_c(c)

    def test_pad_moves_with_c_tip_fixed(self):
        a, b = GM.pad_x_range(0.), GM.pad_x_range(.002)
        self.assertAlmostEqual(a[1] - b[1], .002); self.assertAlmostEqual(a[1], GM.FINGER_TIP_X)
        T = np.eye(4); T[:3, :3] = [[0, 0, 1], [0, 1, 0], [-1, 0, 0]]; T[2, 3] = .30     # pointing straight down
        for c in (0., .002): self.assertAlmostEqual(GM.tip_lowest_z(T, 0., c), .30 - GM.FINGER_TIP_X)

    def test_sensitivity_table(self):
        t = GM.c_sensitivity()
        r = [x for x in t['c_rows'] if x['c_mm'] == 2. and x['pitch_deg'] == 90.][0]; self.assertAlmostEqual(r['pad_end_above_floor_mm'], 2.)
        self.assertTrue(all(x['pad_end_above_floor_mm'] == 0 for x in t['c_rows'] if x['c_mm'] == 0))


class Close(unittest.TestCase):
    def test_close_stops_at_width(self):
        r = GM.close_on(.050); self.assertTrue(r['contact']); self.assertAlmostEqual(r['travel'], .003)
        self.assertAlmostEqual(r['tip_gap_at_contact'], .0665); self.assertEqual(r['contact_point'], 'root')
        self.assertAlmostEqual(GM.half_gap(r['contact_x'], r['travel'], GM.C_Z2), .025)

    def test_wide_item_must_stay_near_tip(self):
        r = GM.close_on(.0584); self.assertFalse(r['contact']); self.assertEqual(r['reason'], 'item_wider_than_gap_at_insertion')
        ok = GM.close_on(.0584, depth_from_tip=.015); self.assertTrue(ok['contact'])

    def test_closing_range(self):
        self.assertAlmostEqual(GM.TRAVEL_MAX, .02775)
        self.assertAlmostEqual(2 * GM.half_gap(GM.pad_x_range(0.)[0], GM.TRAVEL_MAX, 0.), .0005)   # A3: modelled closed root gap
        self.assertTrue(GM.close_on(.001)['contact']); self.assertFalse(GM.close_on(.0001)['contact'])
        with self.assertRaises(ValueError): GM.half_gap(GM.pad_x_range(0.)[0], .03, 0.)

    def test_fingers_symmetric(self):
        L, R = GM.finger_corners(1, .01, .001), GM.finger_corners(-1, .01, .001)
        np.testing.assert_allclose(L[:, 1], -R[:, 1]); self.assertTrue((L[:, 1] > 0).all())


if __name__ == '__main__':
    unittest.main()
