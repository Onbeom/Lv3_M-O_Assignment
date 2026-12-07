"""Regression (0-BG): the capture pose must finish one orbit lap under the R6 FK rig with a bounded joint1 range.
Model only. Slow-ish (~1 min): runs several simulated laps."""
import math
import unittest
import capture_limits as CL
from capture_lap_sim import run_lap

H15 = math.radians(15)
B_LEFT = [1.333, -0.27303, 1.10982, -0.80752]      # capture_pose_v2 candidate B, target on the left
A_LEFT = [1.2808, -0.59918, -0.89248, 1.8054]      # candidate A (low holding current), target on the left
B_RIGHT = [-1.47, -0.27303, 1.10982, -0.80752]


class LapTests(unittest.TestCase):
    def test_read3_cannot_orbit(self):
        r = run_lap(list(CL.READ3_LOGICAL), [0., .2], .298, 1)
        self.assertNotEqual(r['reason'], 'lap_complete')
        self.assertLess(r['target_radius_m'], .298 + .03)      # read3 looks inside the body clearance

    def test_side_candidates_complete_lap_inside_joint1_window(self):
        for pose, sw, d in ((B_LEFT, .241, 1), (A_LEFT, .166, 1), (B_RIGHT, .249, -1)):
            r = run_lap(pose, [pose[0] - H15, pose[0] + H15], sw, d)
            self.assertEqual(r['reason'], 'lap_complete', (pose, r))
            self.assertGreater(r['progress_deg'], 355)
            self.assertLessEqual(r['max_vertical_gaze_rad'], .2)
            lo, hi = r['j1_logical_span']
            self.assertGreaterEqual(lo, pose[0] - H15 - 1e-3)
            self.assertLessEqual(hi, pose[0] + H15 + 1e-3)

    def test_wrong_orbit_direction_for_side_stops(self):
        r = run_lap(B_LEFT, [B_LEFT[0] - H15, B_LEFT[0] + H15], .241, -1)
        self.assertNotEqual(r['reason'], 'lap_complete')


if __name__ == '__main__':
    unittest.main()
