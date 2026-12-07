"""start_zone_rule_v1 + base_motion_gate B7 tests (Lv3 L3-50 Q1 D1..D4, tests 3..7). Pure logic, no device / ROS."""
import math
import unittest

import base_motion_gate as BG
import carry_evidence_v3 as E3
import carry_route_gate as G
import carry_rules_v2 as C
import start_zone_rule_v1 as SZ
from test_base_motion_gate import CT, REV, YAW, beams_free

R = C.RES_M
T0 = (0., 0., 0.)                       # layout frame == map frame in these tests


def corners(c):
    i, j = c; return [(i * R, j * R), ((i + 1) * R, j * R), (i * R, (j + 1) * R), ((i + 1) * R, (j + 1) * R)]


class Zone(unittest.TestCase):
    def test_smaller_source_and_constants(self):
        self.assertEqual(SZ.ZONE_LAYOUT_M, (.100, .750, .100, .900))                  # D2: drawing (smaller), not Isaac 1000x1000
        self.assertFalse(SZ.HELD_ALLOWED); self.assertFalse(SZ.OPERATIONAL)
        self.assertIn('lidar', SZ.PREMISE)                                             # D3 limit stated in the contract text

    def test_t4_straddling_cells_excluded(self):
        cells = SZ.zone_cells(T0, R, .01, YAW)
        self.assertTrue(cells)
        for c in cells:                                                               # every corner inside the shrunk zone
            for x, y in corners(c): self.assertTrue(SZ.point_inside(x, y, .01, YAW))
        m = SZ.shrink_m(0., .01, YAW)
        self.assertGreaterEqual(m, SZ.FIT_POS_M + SZ.PIXEL_ERR_M + .01)
        x0 = min(i for i, _ in cells) * R; self.assertGreaterEqual(x0, .100 + m - 1e-9)
        edge = G.cell_of(.1 + m - .001, .5)                                           # straddles the shrunk edge
        self.assertNotIn(edge, cells)

    def test_shrink_grows_with_uncertainty(self):
        self.assertLess(len(SZ.zone_cells(T0, R, .05, YAW)), len(SZ.zone_cells(T0, R, .01, YAW)))
        self.assertLess(len(SZ.zone_cells(T0, R, .01, math.radians(4))), len(SZ.zone_cells(T0, R, .01, YAW)))
        self.assertEqual(SZ.zone_cells(None, R, .01, YAW), set())
        self.assertEqual(SZ.zone_cells(T0, R, float('nan'), YAW), set())

    def test_fit_transform(self):
        T = (2., 1., math.pi / 2)
        a = SZ.zone_cells(T0, R, .01, YAW); b = SZ.zone_cells(T, R, .01, YAW)
        self.assertTrue(abs(len(a) - len(b)) <= len(a) * .1)
        for c in b:
            for x, y in corners(c): self.assertTrue(SZ.point_inside(*SZ.to_layout(T, x, y), .01, YAW))


class Layer(unittest.TestCase):
    POLY = [(-.205, -.17), (.135, -.17), (.135, .17), (-.205, .17)]

    def setUp(self):
        self.ev = E3.EvidenceMapV3(REV, CT); self.L = SZ.RuleClearLayer({REV: T0}, R, .01, YAW)

    def test_d1_activation(self):
        ok, why = self.L.activate(self.POLY, (.55, .55, 0.), REV, 'fit')
        self.assertEqual((ok, why), (True, 'ok')); self.assertEqual(self.L.activation['pose_source'], 'fit')
        self.assertEqual(self.L.activate(self.POLY, (.55, .55, 0.), REV, 'fit'), (True, 'ok'))     # once per session

    def test_t3_d1_refusals(self):
        for pose, rev, src, why in (((.20, .55, 0.), REV, 'fit', 'outline_not_inside_shrunk_zone'),
                                    ((.55, .55, 0.), 'other', 'fit', 'no_layout_fit_for_revision'),
                                    ((.55, .55, 0.), REV, '', 'pose_source_unknown'),
                                    ((.55, .80, 0.), REV, 'fit', 'outline_not_inside_shrunk_zone')):
            L = SZ.RuleClearLayer({REV: T0}, R, .01, YAW)
            self.assertEqual(L.activate(self.POLY, pose, rev, src), (False, why), (pose, rev, src))
            self.assertEqual(L.usable(self.ev, False), set())
            self.assertEqual(L.activate(self.POLY, (.55, .55, 0.), REV, 'fit'), (False, why))       # stays refused

    def test_inactive_and_held_give_nothing(self):
        self.assertEqual(self.L.usable(self.ev, False), set())
        self.L.activate(self.POLY, (.55, .55, 0.), REV, 'fit')
        self.assertTrue(self.L.usable(self.ev, False)); self.assertEqual(self.L.usable(self.ev, True), set())   # Q2

    def test_t5_later_object_and_lidar_evidence_wins(self):
        self.L.activate(self.POLY, (.55, .55, 0.), REV, 'fit'); u = self.L.usable(self.ev, False)
        a, b, c = sorted(u)[:3]
        self.ev.blocked[a] = 1.; self.ev.lidar[b] = 1.; self.ev.placed['item:x'] = {c}
        u2 = self.L.usable(self.ev, False)
        self.assertNotIn(a, u2); self.assertNotIn(b, u2); self.assertNotIn(c, u2); self.assertEqual(len(u2), len(u) - 3)

    def test_t6_revision_recompute_and_stop(self):
        self.L.activate(self.POLY, (.55, .55, 0.), REV, 'fit'); n = len(self.L.usable(self.ev, False)); d0 = self.L.digest()
        self.ev.revision = 'rev-without-fit'
        self.assertEqual(self.L.usable(self.ev, False), set()); self.assertNotEqual(self.L.digest(), d0)
        L2 = SZ.RuleClearLayer({REV: T0, 'rev2': (.03, 0., 0.)}, R, .01, YAW); L2.activate(self.POLY, (.55, .55, 0.), REV, 'fit')
        c0 = set(L2.cells); self.ev.revision = 'rev2'; L2.usable(self.ev, False)
        self.assertNotEqual(set(L2.cells), c0); self.assertEqual(L2.rev, 'rev2')
        self.ev.revision = REV; self.ev.stopped = 'localisation_jump'
        self.assertEqual(self.L.usable(self.ev, False), set()); self.assertGreater(n, 0)


class GateB7(unittest.TestCase):
    """Gate level: robot at the drawing start (.55, .55, 0) with the camera evidence of a stopped look that misses the
    first E1 row and the rear / side bands (the L3-49 E1-0 situation)."""
    def setUp(self):
        self.ev = E3.EvidenceMapV3(REV, CT); self.cg = G.CarryGate(self.ev); self.g = BG.BaseMotionGate(self.ev, self.cg, .05)
        self.now = 10.; self.pose = (.55, .55, 0.)
        cells = [((i, j), .5) for i in range(math.floor(.65 / R), math.ceil(1.3 / R)) for j in range(math.floor(.1 / R), math.ceil(1. / R))]
        self.ev.set_heading_unc(self.now, YAW); self.ev.camera_floor(cells, self.now, REV, True, True, CT, .01)   # front only, from x .65
        self.ev.lidar_beams(self.now, beams_free(), True)

    def ap(self, v, w, held=False, arm='drive_v2'):
        return self.g.approve(v, w, pose=self.pose, now=self.now, tick_no=200, held=held, arm_pose=arm, pose_unc=.01, yaw_unc=YAW, contract=CT, frame_dt=.05)

    def attach(self):
        L = SZ.RuleClearLayer({REV: T0}, R, .01, YAW); self.g.attach_rule(L)
        self.assertEqual(L.activate(self.g.poly, self.pose, REV, 'fit'), (True, 'ok')); return L

    def test_t1_strict_refuses(self):
        a = self.ap(.05, 0.); self.assertFalse(a['ok']); self.assertEqual(a['reason'], 'e1_front_not_seen_clear')
        self.assertEqual(self.ap(0., .2)['reason'], 'rotation_disk_not_seen_clear')

    def test_t2_rule_allows_and_reports(self):
        L = self.attach(); a = self.ap(.05, 0.)
        self.assertTrue(a['ok'], a); self.assertGreater(a['rule_cells_used'], 0)
        self.assertEqual((a['rule_rev'], a['rule_source']), (REV, SZ.SOURCE)); self.assertLessEqual(a['rule_cells_used'], len(L.cells))
        self.assertTrue(self.g.consume(a['id'], .05, 0., 200))

    def test_t7_rule_cells_never_enter_camera_store(self):
        before = dict(self.ev.seen); L = self.attach(); self.ap(.05, 0.); self.ap(0., .2)
        self.assertEqual(self.ev.seen, before); self.assertFalse(set(L.cells) <= set(self.ev.seen))

    def test_held_does_not_use_rule(self):
        self.attach(); a = self.ap(.05, 0., held=True, arm='carry')
        self.assertFalse(a['ok'])                                                     # held path: no token -> refused, no rule

    def test_generation_bound_to_layer(self):
        g0 = self.g.gen(); L = self.attach(); self.assertNotEqual(self.g.gen(), g0)
        a = self.ap(.05, 0.); self.ev.blocked[sorted(L.cells)[0]] = self.now
        self.assertFalse(self.g.consume(a['id'], .05, 0., 200))                     # evidence changed after approval
        g1 = self.g.gen(); L.active = False; self.assertNotEqual(self.g.gen(), g1)

    def test_object_inside_zone_blocks(self):
        self.attach(); c = G.cell_of(.55 + .1, .55)
        self.ev.blocked[c] = self.now
        a = self.ap(.05, 0.); self.assertFalse(a['ok'])

    def test_attach_twice_refused(self):
        self.attach()
        with self.assertRaises(ValueError): self.g.attach_rule(SZ.RuleClearLayer({REV: T0}, R, .01, YAW))


if __name__ == '__main__':
    unittest.main()
