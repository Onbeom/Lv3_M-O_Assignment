"""orbit_multi_v1 pure checks (no ROS): spiral reference and the start-time view check on a real 12-07 frame."""
import glob
import json
import math
import unittest
from pathlib import Path

from orbit_multi_v1 import spiral_ref, view_extremes
from orbit_simple_ctl import pose_mat

REPO = Path(__file__).resolve().parents[2]


def real_frame():
    p = glob.glob(str(REPO / 'artifacts/orbit_real_v1/run_1207_*/chocoemong190_choco_standing_20261207-155702/frames.jsonl'))[0]
    f = [json.loads(x) for x in open(p)][10]
    K = json.load(open(p.replace('frames.jsonl', 'camera_info.json')))['k']
    return f['cam_to_odom'], pose_mat(*f['odom']), K


class Spiral(unittest.TestCase):
    def test_start_and_end(self):
        r, ph = spiral_ref(0.0, 0.5, 0.15, 2, math.pi / 2, math.radians(8), 3)
        self.assertAlmostEqual(r, 0.5)
        self.assertAlmostEqual(ph, math.pi / 2)
        r, _ = spiral_ref(4 * math.pi, 0.5, 0.15, 2, math.pi / 2, math.radians(8), 3)
        self.assertAlmostEqual(r, 0.65)
        r, _ = spiral_ref(10 * math.pi, 0.5, 0.15, 2, math.pi / 2, math.radians(8), 3)
        self.assertAlmostEqual(r, 0.65)            # never past the end radius

    def test_radius_only_grows(self):
        rs = [spiral_ref(k * 0.1, 0.5, 0.15, 2, 1.0, 0.1, 3)[0] for k in range(200)]
        self.assertTrue(all(b >= a for a, b in zip(rs, rs[1:])))

    def test_sweep_bounded(self):
        for k in range(400):
            _, ph = spiral_ref(k * 0.05, 0.5, 0.15, 2, math.pi / 2, math.radians(8), 3)
            self.assertLessEqual(abs(ph - math.pi / 2), math.radians(8) + 1e-9)


OFF = (0.0, 45.0)     # 12-07 standing laps: seen − calculated ≈ (−10..+6, +33..+53) px


class ViewCheck(unittest.TestCase):
    def setUp(self):
        self.T, self.P, self.K = real_frame()

    def test_choco_standing_default_passes(self):          # 11.8 cm carton from .60 m, +.10 m, ±8°
        self.assertEqual(view_extremes(self.T, self.P, self.K, 0.60, 0.70, math.pi / 2, math.radians(8), 0.118, 640, 480, 40, OFF), [])

    def test_tall_bottle_far_refused(self):                 # 17 cm bottle cannot go to .85 m: top leaves the frame
        self.assertTrue(view_extremes(self.T, self.P, self.K, 0.65, 0.85, math.pi / 2, math.radians(8), 0.17, 640, 480, 40, OFF))

    def test_close_toward_gripper_refused(self):            # close start: bottom falls into the gripper area
        self.assertTrue(view_extremes(self.T, self.P, self.K, 0.42, 0.52, math.pi / 2, math.radians(8), 0.03, 640, 480, 40, OFF))

    def test_lying_wider_range(self):                       # low item spirals further out
        self.assertEqual(view_extremes(self.T, self.P, self.K, 0.60, 0.80, math.pi / 2, math.radians(8), 0.05, 640, 480, 40, OFF), [])


class Safety(unittest.TestCase):
    SRC = (Path(__file__).resolve().parent / 'orbit_multi_v1.py').read_text()

    def test_only_robot_task_publisher(self):               # arm command 0: one publisher, /robot_task twist/stop only
        self.assertEqual(self.SRC.count('create_publisher('), 1)
        self.assertIn("create_publisher(String, '/robot_task', 10)", self.SRC)
        self.assertNotIn("'action': 'arm", self.SRC)
        self.assertNotIn('joint_trajectory', self.SRC)
        self.assertNotIn('/cmd_vel', self.SRC)

    def test_no_ring_bypass(self):
        self.assertNotIn('no-ring-check', self.SRC)
        self.assertNotIn('no_ring_check', self.SRC)

    def test_speed_caps(self):
        self.assertIn('a.v = min(abs(a.v), 0.04)', self.SRC)
        self.assertIn('WZ_MAX = 0.15', self.SRC)
        self.assertIn('wz_max=WZ_MAX', self.SRC)

    def test_ring_band_uses_both_radii(self):
        self.assertIn('ring_band(d0, a.ring_pad)[0], ring_band(r_end, a.ring_pad)[1]', self.SRC)


if __name__ == '__main__':
    unittest.main()
