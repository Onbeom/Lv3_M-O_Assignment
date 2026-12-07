"""K2-a (Lv3 L3-49) shrunk base-box cells + K2-b (ii) trace rule tests. Pure logic, no device / ROS."""
import math
import unittest

import base_motion_gate as BG
import carry_rules_v2 as C
from test_base_motion_gate import Base, YAW

R = C.RES_M


def corners(c):
    i, j = c; return [(i * R, j * R), ((i + 1) * R, j * R), (i * R, (j + 1) * R), ((i + 1) * R, (j + 1) * R)]


class Shrink(unittest.TestCase):
    def test_shrink_value_and_gap_line(self):
        self.assertAlmostEqual(BG.BODY_R, math.hypot(.197, .133))
        self.assertAlmostEqual(BG.body_shrink(.01, YAW), .01 + YAW * BG.BODY_R)
        self.assertIsNone(BG.body_shrink(float('nan'), YAW)); self.assertIsNone(BG.body_shrink(.01, -1.))
        self.assertLess(BG.BODY_UNDER_GAP_M, BG.MIN_ITEM_DIM_M)                    # under-body gap < smallest item (nominal)

    def test_straddling_cells_never_painted(self):
        pose = (.013, -.007, .3); sh = BG.body_shrink(.01, YAW)
        full, shr = BG.body_cells(pose), BG.body_cells(pose, sh)
        self.assertTrue(shr < full)                                                  # strictly fewer cells
        x0, x1, y0, y1 = BG.BODY_BOX; c, s = math.cos(pose[2]), math.sin(pose[2])
        for cell in shr:
            for X, Y in corners(cell):
                bx, by = c * (X - pose[0]) + s * (Y - pose[1]), -s * (X - pose[0]) + c * (Y - pose[1])
                self.assertTrue(x0 + sh - 1e-9 <= bx <= x1 - sh + 1e-9 and y0 + sh - 1e-9 <= by <= y1 - sh + 1e-9)
        for cell in full - shr:                                                      # these straddle the shrunk edge
            self.assertFalse(all(x0 + sh <= c * (X - pose[0]) + s * (Y - pose[1]) <= x1 - sh and
                                 y0 + sh <= -s * (X - pose[0]) + c * (Y - pose[1]) <= y1 - sh for X, Y in corners(cell)))

    def test_unknown_or_huge_shrink_gives_nothing(self):
        self.assertEqual(BG.body_cells((0., 0., 0.), None), set())
        self.assertEqual(BG.body_cells((0., 0., 0.), .2), set())


class Gate(Base):
    def setUp(self):
        super().setUp(); self.ev.seen.clear(); self.ev.seen_yaw.clear(); self.ev.seen_src.clear()   # body cells only from the base box

    def usable(self): return self.g._body_usable(self.pose, BG.body_shrink(.01, YAW))

    def test_body_usable_is_shrunk(self):
        self.assertEqual(self.usable(), BG.body_cells(self.pose, BG.body_shrink(.01, YAW)))
        self.assertEqual(self.g._body_usable(self.pose, None), set())

    def test_later_object_and_lidar_evidence_wins(self):
        u = sorted(self.usable()); a, b, c = u[:3]
        self.ev.blocked[a] = self.now; self.ev.lidar[b] = self.now; self.ev.placed['item:x'] = {c}
        self.assertTrue({a, b, c}.isdisjoint(self.usable()))

    def test_jump_invalidates_history(self):
        self.g.body_hist = {(99, 99)}; self.assertIn((99, 99), self.usable())
        with self.assertRaises(C.StopOperation): self.ev.localisation_update((.5, 0., 0.), (0., 0., 0.), self.ev.revision)
        self.assertEqual(self.usable(), set()); self.assertEqual(self.g.body_hist, set())
        self.assertEqual(self.g.approve(.05, 0., pose=self.pose, now=self.now, tick_no=1, held=False, arm_pose='drive_v2', pose_unc=.01,
                                        yaw_unc=YAW, contract=self.g.ev.contract, frame_dt=.05)['reason'], 'evidence_localisation_jump')

    def test_revision_change_invalidates_history(self):
        self.g.body_hist = {(99, 99)}; self.ev.revision = 'other'
        self.assertNotIn((99, 99), self.usable())

    def test_consume_records_shrunk_cells_only(self):
        self.paint(-1., 1., -1., 1.)
        a = self.ap(.05, 0.); self.assertTrue(a['ok'], a); self.assertTrue(self.g.consume(a['id'], .05, 0., 200))
        self.assertEqual(self.g.body_hist, BG.body_cells(self.pose, BG.body_shrink(.01, YAW)))


if __name__ == '__main__':
    unittest.main()
