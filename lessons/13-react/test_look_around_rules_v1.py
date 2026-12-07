"""Tests for look_around_rules_v1 (Lv3 L3-34 N4). Model only, no device."""
import math, unittest
import carry_rules_v2 as C
import drive_pose_contract_v2 as D2
import look_around_rules_v1 as L

CT = dict(time_sync='chrony-v1', camera_extrinsic='sha:aa', floor_model='plane-v1', grid_res=.025, grid_origin=(0., 0.),
          outline_contract='E1')
U = .01
CEN = list(D2.CENTER_LOGICAL)


def to_cell(x, y):
    return (math.floor(x / .025 + 1e-9), math.floor(y / .025 + 1e-9))


def region(skip=lambda i, j: False):
    return [((i, j), .5) for i in range(-30, 31) for j in range(-20, 21) if not skip(i, j)]


def setup(skip=lambda i, j: False, holding=False, t=10.):
    e = C.EvidenceMap('rev1', CT)
    e.camera_floor(region(skip), 1., 'rev1', True, True, CT, U)
    s = L.LookSession(e, (0., 0., 0.), t, holding, to_cell, epoch=1)
    return e, s


PLUS_END = [min(CEN[0] + L.J1_MAX, L.J1_MAX)] + CEN[1:]


def look(s, stamp, skip=lambda i, j: False, q=None, final=True):
    if final and not s.holding:
        s.frame([], stamp - .01, PLUS_END, (0., 0., 0.), 1, True, True, CT, U)     # enter the final pass (L7)
    return s.frame(region(skip), stamp, q or CEN, (0., 0., 0.), 1, True, True, CT, U)


def scan(e, t):
    e.lidar_scan(t, [], [], True, True)


FRONT = lambda i, j: i >= 11            # cells x > .275: only the current disk misses them
ALL_TRUE = lambda c: True


def decide(s, e, now, lidar_free=ALL_TRUE, path=True, pose=(0., 0., 0.), epoch=1):
    scan(e, now)
    return s.decide(now, pose, epoch, U, lidar_free, path)



FULL = [dict(az_deg=float(a), valid=True, hit=None) for a in range(-149, 150)]   # Codex S2: complete non-shadow coverage

class Sweep(unittest.TestCase):
    def test_empty_sweep_full_range_wheels_zero_rear_last(self):
        st = L.sweep_steps(False); j1 = [x['arm'][0] for x in st]
        self.assertTrue(all(x['wheels'] == (0., 0.) and x['arm'][1:] == CEN[1:] for x in st))
        self.assertTrue(all(abs(b - a) <= L.J1_STEP_MAX + 1e-9 for a, b in zip([CEN[0]] + j1, j1)))
        self.assertLessEqual(max(map(abs, j1)), L.J1_MAX + 1e-12)
        self.assertGreater(max(j1), 2.6); self.assertAlmostEqual(min(j1), -L.J1_MAX)
        self.assertLess(j1.index(max(j1)), j1.index(min(j1)))
        self.assertAlmostEqual(j1[-1], CEN[0])

    def test_holding_sweep_within_one_rad(self):
        st = L.sweep_steps(True)
        self.assertTrue(all(abs(x['arm'][0] - CEN[0]) <= 1.0 + 1e-9 and x['wheels'] == (0., 0.) for x in st))

    def test_holding_frame_beyond_one_rad_stops(self):
        e, s = setup(holding=True)
        with self.assertRaises(C.StopOperation): look(s, 9., q=[CEN[0] + 1.2] + CEN[1:])

    def test_frame_with_arm_off_drive_pose_stops(self):
        e, s = setup()
        with self.assertRaises(C.StopOperation): look(s, 9., q=[CEN[0], CEN[1] + .05] + CEN[2:])

    def test_frame_after_base_moved_stops(self):
        e, s = setup()
        with self.assertRaises(C.StopOperation):
            s.frame(region(), 9., CEN, (.02, 0., 0.), 1, True, True, CT, U)


class Decide(unittest.TestCase):
    def test_rotate_preferred_when_disk_seen(self):
        e, s = setup(); look(s, 9.5)
        self.assertEqual(decide(s, e, 10.)['action'], 'rotate')

    def test_minimal_reverse_with_fresh_look(self):
        e, s = setup(skip=FRONT); look(s, 9., skip=FRONT)
        d = decide(s, e, 10.)
        self.assertEqual((d['action'], d['distance_m']), ('reverse', .025))

    def test_reverse_distance_is_minimal(self):
        sk = lambda i, j: i >= 7
        e, s = setup(skip=sk); look(s, 9., skip=sk)
        d = decide(s, e, 10.)
        seen = lambda x, y: not sk(*to_cell(x, y))
        k = next(k for k in range(1, 13) if D2._all_seen(L.rot_disk_at(k * .025), seen))
        self.assertEqual(d['action'], 'reverse'); self.assertAlmostEqual(d['distance_m'], k * .025)
        self.assertGreater(k, 1)

    def test_reverse_cap(self):
        sk = lambda i, j: i >= -1
        e, s = setup(skip=sk); look(s, 9., skip=sk)
        self.assertNotEqual(decide(s, e, 10.)['action'], 'reverse')

    def test_rear_look_older_than_two_seconds_refused(self):
        e, s = setup(skip=FRONT); look(s, 7.5, skip=FRONT)
        d = decide(s, e, 10.)
        self.assertEqual((d['action'], d['reason']), ('look', 'rear_evidence_stale'))
        look(s, 9.0, skip=FRONT); self.assertEqual(decide(s, e, 10.)['action'], 'reverse')

    def test_outside_mask_needs_lidar_free_even_if_seen(self):
        e, s = setup(skip=FRONT); look(s, 9.5, skip=FRONT)
        d = decide(s, e, 10., lidar_free=lambda c: False)
        self.assertEqual((d['action'], d['reason']), ('wait', 'lidar_not_free'))

    def test_substitution_only_for_mask_cells(self):
        mask_cells = {to_cell(x, y) for x, y in L.corridor_cells(.025) if L.cell_fully_in_mask(x, y)}
        self.assertTrue(mask_cells)
        self.assertTrue(len(mask_cells) < len(L.corridor_cells(.025)))
        e, s = setup(skip=FRONT); look(s, 9.5, skip=FRONT)
        d = decide(s, e, 10., lidar_free=lambda c: c not in mask_cells)       # lidar never covers the mask
        self.assertEqual(d['action'], 'reverse')

    def test_mask_geometry(self):
        self.assertTrue(L.cell_fully_in_mask(-.2375, .0125))
        self.assertFalse(L.cell_fully_in_mask(-.2375, .1625))
        self.assertFalse(L.cell_fully_in_mask(.2, 0.))

    def test_mask_cell_unseen_needs_traversed(self):
        rear = {to_cell(x, y) for x, y in L.corridor_cells(.025) if L.cell_fully_in_mask(x, y)}
        sk = lambda i, j: FRONT(i, j)
        e, s = setup(skip=sk); look(s, 9.5, skip=lambda i, j: sk(i, j) or (i, j) in rear)
        d = decide(s, e, 10.)
        self.assertEqual((d['action'], d['reason']), ('look', 'rear_unseen'))
        for c in rear: e.traversed(c, 5.)
        self.assertEqual(decide(s, e, 10.)['action'], 'reverse')

    def test_holding_no_rear_substitution(self):
        e, s = setup(skip=FRONT, holding=True); look(s, 9.5, skip=FRONT)
        d = decide(s, e, 10.)
        self.assertEqual((d['action'], d['reason']), ('wait', 'holding_no_rear_substitution'))

    def test_reverse_path_invalid_waits(self):
        e, s = setup(skip=FRONT); look(s, 9.5, skip=FRONT)
        self.assertEqual(decide(s, e, 10., path=False)['action'], 'wait')

    def test_base_moved_voids_look(self):
        e, s = setup(skip=FRONT); look(s, 9.5, skip=FRONT)
        d = decide(s, e, 10., pose=(.02, 0., 0.))
        self.assertEqual((d['action'], d['reason']), ('look', 'look_void')); self.assertEqual(s.look_seen, {})

    def test_invalidation_epoch_voids_look(self):
        e, s = setup(skip=FRONT); look(s, 9.5, skip=FRONT)
        self.assertEqual(decide(s, e, 10., epoch=2)['reason'], 'look_void'); self.assertEqual(s.look_seen, {})

    def test_d1_latched_stop_stops(self):
        e, s = setup(skip=FRONT); look(s, 9.5, skip=FRONT)
        with self.assertRaises(C.StopOperation): e.localisation_update((.1, 0, 0), (0, 0, 0), 'rev1')
        with self.assertRaises(C.StopOperation): s.decide(10., (0., 0., 0.), 1, U, ALL_TRUE, True)


class FinalPassAndInterrupt(unittest.TestCase):
    def test_rear_frames_before_final_pass_do_not_count(self):
        e, s = setup(skip=FRONT); look(s, 9.5, skip=FRONT, final=False)
        d = decide(s, e, 10.)
        self.assertEqual((d['action'], d['reason']), ('look', 'rear_unseen'))
        look(s, 9.6, skip=FRONT); self.assertEqual(decide(s, e, 10.)['action'], 'reverse')

    def test_sweep_reaches_final_pass(self):
        e, s = setup()
        for st in L.sweep_steps(False):
            s.frame([], 9., st['arm'], (0., 0., 0.), 1, True, True, CT, U)
        self.assertTrue(s.final_pass)

    def test_interrupted_reverse_needs_new_look(self):
        e, s = setup(skip=FRONT); look(s, 9.5, skip=FRONT)
        self.assertEqual(decide(s, e, 10.)['action'], 'reverse')
        self.assertEqual(s.reverse_tick(.01, FULL), 'continue')
        with self.assertRaises(C.StopOperation): s.reverse_interrupted(.01)
        with self.assertRaises(C.StopOperation): decide(s, e, 10.5)
        s2 = L.LookSession(e, (-.01, 0., 0.), 10.5, False, lambda x, y: to_cell(x - .01, y), epoch=1)
        self.assertEqual(s2.look_seen, {})

    def test_exposure_limit_stated(self):
        self.assertAlmostEqual(L.EXPOSURE_MAX_S, 5.75)


class Reverse(unittest.TestCase):
    def plan(self):
        e, s = setup(skip=FRONT); look(s, 9.5, skip=FRONT)
        self.assertEqual(decide(s, e, 10.)['action'], 'reverse'); return e, s

    def test_new_obstacle_outside_mask_stops(self):
        e, s = self.plan(); c = to_cell(-.2375, .1625)
        self.assertFalse(L.cell_fully_in_mask(-.2375, .1625))
        with self.assertRaises(C.StopOperation): s.reverse_tick(.01, [dict(az_deg=140., valid=True, hit=c)] + FULL)
        with self.assertRaises(C.StopOperation): s.reverse_tick(.01, FULL)          # latched

    def test_mask_beams_ignored_and_done(self):
        e, s = self.plan()
        self.assertEqual(s.reverse_tick(.01, [dict(az_deg=170., valid=False, hit=to_cell(-.2375, 0.))] + FULL), 'continue')
        self.assertEqual(s.reverse_tick(.025, FULL), 'done')

    def test_invalid_beam_outside_mask_stops(self):
        e, s = self.plan()
        with self.assertRaises(C.StopOperation): s.reverse_tick(.01, [dict(az_deg=90., valid=False, hit=None)] + FULL)

    def test_overrun_stops(self):
        e, s = self.plan()
        with self.assertRaises(C.StopOperation): s.reverse_tick(.05, FULL)


if __name__ == '__main__':
    unittest.main()


class CodexS2(unittest.TestCase):
    def test_reverse_refuses_empty_and_shadow_only(self):
        for beams in ([], [dict(az_deg=170., valid=True, hit=None)], FULL[:100]):
            e, s = Reverse.plan(self)
            with self.assertRaises(C.StopOperation): s.reverse_tick(.01, beams)
            self.assertIn(s.stopped, ('reverse_lidar_scan_incomplete',))
