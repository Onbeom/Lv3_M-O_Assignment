"""Lv3 L3-29 R3/E1..E4: drive_v2 contract. Pure."""
import hashlib, json, math, unittest
from pathlib import Path
import drive_pose_contract_v2 as D2
import drive_pose_contract as D1
import arm_ik

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]


class DriveV2(unittest.TestCase):
    def test_identity_and_source(self):
        self.assertEqual(D2.CONTRACT_ID, 'drive_v2'); self.assertNotEqual(D2.CONTRACT_ID, D1.CONTRACT_ID)
        self.assertIn('drive_read3_v1', D2.WITHDRAWN)
        src = ROOT / D2.SOURCE['search']
        self.assertEqual(hashlib.sha256(src.read_bytes()).hexdigest(), D2.SOURCE['search_sha256'])
        r = json.loads(src.read_text())['chosen'][0]
        self.assertEqual(list(D2.CENTER_LOGICAL), r['q']); self.assertEqual(D2.LOOK_THETA_RAD, r['look']['theta'])
        self.assertAlmostEqual(D2.ROBUST_FRONT_X, r['robust_front_x']); self.assertAlmostEqual(D2.BAND_MIN_M, r['band_min_m'])
        self.assertEqual(len(D2.contract_sha()), 64)

    def test_drive_read3_v1_byte_unchanged(self):
        self.assertEqual(hashlib.sha256((HERE / 'drive_pose_contract.py').read_bytes()).hexdigest()[:12], '86f541121527')

    def test_poses_inside_omx_margin_and_look_moves_j1_only(self):
        for q in (D2.CENTER_LOGICAL,) + D2.look_poses():
            for v, (lo, hi) in zip(q, D2.LIM_OMX):
                self.assertTrue(lo + D2.M <= v <= hi - D2.M)
        for q in D2.look_poses():
            self.assertEqual(q[1:], tuple(D2.CENTER_LOGICAL[1:]))
            self.assertAlmostEqual(abs(q[0] - D2.CENTER_LOGICAL[0]), D2.LOOK_THETA_RAD)
        self.assertGreater(D2.CENTER_LOGICAL[3], arm_ik.LIM_R6[3][1])     # separate contract: j4 outside R6 pick range

    def test_look_steps_zero_wheels_end_at_centre(self):
        st = D2.look_steps()
        self.assertEqual(len(st), 3); self.assertTrue(all(s['wheels'] == (0., 0.) for s in st))
        self.assertEqual(st[-1]['arm'], list(D2.CENTER_LOGICAL))

    def test_hold_tolerance(self):
        c = list(D2.CENTER_LOGICAL)
        self.assertTrue(D2.in_drive_pose(c))
        for j in range(4):
            q = list(c); q[j] += .0301; self.assertFalse(D2.in_drive_pose(q))
            q[j] = c[j] - .0299; self.assertTrue(D2.in_drive_pose(q))
        for bad in (None, [0] * 3, [math.nan] * 4, 'x'):
            self.assertFalse(D2.in_drive_pose(bad))

    def test_e1_start_rule(self):
        cells = D2.front_rect_cells()
        h = D2.GRID_M / 2                                                          # cell squares cover the rectangle (conservative)
        self.assertTrue(all(D2.E1_X_MIN - h <= x <= D2.ROBUST_FRONT_X + .02 + h and abs(y) <= D2.E1_HALF_WIDTH + h for x, y in cells))
        self.assertLessEqual(min(x for x, _ in cells) - h, D2.E1_X_MIN); self.assertGreaterEqual(max(x for x, _ in cells) + h, D2.ROBUST_FRONT_X + .02)
        self.assertGreaterEqual(max(y for _, y in cells) + h, D2.E1_HALF_WIDTH); self.assertLessEqual(min(y for _, y in cells) - h, -D2.E1_HALF_WIDTH)
        self.assertTrue(D2.start_allowed(lambda x, y: True))
        for k in (0, len(cells) // 2, len(cells) - 1):
            miss = cells[k]
            self.assertFalse(D2.start_allowed(lambda x, y, m=miss: (x, y) != m))
        self.assertFalse(D2.start_allowed(lambda x, y: 1))                       # truthy is not True
        self.assertFalse(D2.start_allowed(lambda x, y: (_ for _ in ()).throw(RuntimeError())))

    def test_f2_e1_covers_urdf_front_until_measured(self):
        self.assertEqual(D2.E1_X_MIN, .069)
        import approach_r6
        self.assertEqual(D2.URDF_FRONT_X, approach_r6.BASE_FRONT_X)
        between = [c for c in D2.front_rect_cells() if c[0] < D2.NAV2_FRONT_X]
        self.assertTrue(between)                                              # cells .069..125 are now checked
        self.assertFalse(D2.start_allowed(lambda x, y, m=between[0]: (x, y) != m))

    def test_f3_reverse_needs_valid_path_and_rear_lidar(self):
        unseen = lambda x, y: False
        self.assertEqual(D2.rotation_decision(unseen, True, True), 'reverse')
        for path, rear in ((False, True), (True, False), (None, True), (True, None), (1, True), (True, 1)):
            self.assertEqual(D2.rotation_decision(unseen, path, rear), 'wait', (path, rear))
        self.assertEqual(D2.rotation_decision(lambda x, y: True, False, False), 'rotate')

    def test_e4_rotation_rule(self):
        cells = D2.rot_disk_cells()
        self.assertEqual(D2.rotation_decision(lambda x, y: True), 'rotate')
        far = max(cells, key=lambda c: math.hypot(*c))
        self.assertEqual(D2.rotation_decision(lambda x, y: (x, y) != far, True, True), 'reverse')
        self.assertEqual(D2.rotation_decision(lambda x, y: (x, y) != far), 'wait')
        self.assertEqual(D2.rotation_decision(lambda x, y: None, True, True), 'reverse')
        self.assertTrue(any(math.hypot(x, y) > .27 for x, y in cells))           # covers the E1 outline disk .2701

    def test_e2_memory_cover(self):
        self.assertTrue(D2.memory_cover_ok(1 / 15, .08)); self.assertTrue(D2.memory_cover_ok(.5, .08))
        for dt, v in ((.51, .08), (0, .08), (-1, .08), (math.nan, .08), (.1, .09), (.1, math.inf), (None, .08)):
            self.assertFalse(D2.memory_cover_ok(dt, v))


if __name__ == '__main__':
    unittest.main()
