"""Regression (L3-14 C4 / C2 d): pose B-left laps with the mesh swept radius, start heading and odometry drift.
Model only (~40 s). Pins the evidence for the proposed initial radius range [.48, .53] m and its two edges."""
import unittest
import capture_limits_v2 as CL2
import capture_lap_sim_v2 as L

DR = {d[0]: d for d in L.DRIFTS}


class LapV2Tests(unittest.TestCase):
    def check_ok(self, r):
        self.assertEqual(r['reason'], 'lap_complete', r)
        self.assertTrue(r['j1_inside_window'], r)
        self.assertTrue(r['r_condition_ok'], r)
        self.assertEqual(r['frames_all_view_points_40px_pct'], 100.0, r)
        self.assertLessEqual(r['max_vertical_gaze_rad'], .2)

    def test_proposed_range_edges_survive_heading_and_drift(self):
        lo, hi = CL2.VIEW_RADIUS_RANGE_V2
        self.assertEqual((lo, hi), (.48, .53))
        self.assertTrue(CL2.INITIAL_RADIUS_RANGE_V2[0] <= lo < hi <= CL2.INITIAL_RADIUS_RANGE_V2[1])
        for d in (lo, hi):
            for h in (-5., 5.):
                for name in ('none', 'all+', 'all-'):
                    self.check_ok(L.run_case(d, h, DR[name]))

    def test_r_condition_uses_mesh_swept_radius(self):
        self.assertAlmostEqual(L.SWEPT, .2607)
        self.assertAlmostEqual(L.R_COND, .3777, places=4)

    def test_close_start_with_heading_error_stops_at_gaze_limit(self):
        # Why the range starts at .48: depth-error radial correction while rotating in place runs joint1 out.
        r = L.run_case(.43, -5., DR['none'])
        self.assertEqual(r['reason'], 'gaze_joint_limit')
        self.assertLess(r['seconds'], 10)

    def test_far_start_loses_image_margin(self):
        r = L.run_case(.57, 5., DR['none'])
        self.assertEqual(r['reason'], 'lap_complete')
        self.assertLess(r['frames_all_view_points_40px_pct'], 100.0)
        self.assertGreater(r['image_margin_px_min'], 0)     # still inside the image, only the 40 px margin is lost

    def test_odom_drift_changes_true_coverage(self):
        r = L.run_case(.50, 0., DR['all+'])
        self.assertEqual(r['reason'], 'lap_complete')
        self.assertLess(r['true_sweep_deg'], 350)          # odom says one lap, the real angle is short
        self.assertGreater(L.run_case(.50, 0., DR['all-'])['true_sweep_deg'], 365)


if __name__ == '__main__':
    unittest.main()
