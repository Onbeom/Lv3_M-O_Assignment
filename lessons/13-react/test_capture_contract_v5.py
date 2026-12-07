"""Contract v5 (Lv3 L3-14 C1/C6): side capture pose B-left, side/direction/initial-radius refusal before /robot_task.
Model only: no ROS, no device. v1 LIM_CAPTURE / LIM_R6 must stay byte-identical (C6)."""
import copy, hashlib, json, math, tempfile, unittest
from pathlib import Path
from unittest import mock
import numpy as np
import capture_limits as CL
import capture_limits_v2 as CL2
from arm_frames import motor
from arm_ik import LIM_R6
from orbit_capture_contract import CaptureContract
from orbit_r6_rig import R6Rig
import test_orbit_r6_runtime as RT

OFF = [.7563, .0245, .6243, .0276]
B = list(CL2.B_LEFT_LOGICAL)
LIM_CAPTURE_V1_SHA = '23ee66c7b3e8dfacfffe1c36f3ef553553407024af276b3115202e5d06c08580'  # frozen 2026-12-04 (v13c)
LIM_R6_SHA = '6c9f76ee87f728c41ca2cca7c6f67e2727716d099e2fd8544067bf83047f7681'  # frozen 2026-12-04


def v5_profile(**kw):
    p = RT.profile()
    p.update(schema='r6_orbit_capture_v5', joint_envelope=CL2.ENVELOPE_ID_V2, joint_envelope_sha256=CL.limits_sha(CL2.LIM_CAPTURE_V2),
             capture_pose_logical=B, joint1_logical_range=[CL2.LIM_CAPTURE_V2[0][0], CL2.LIM_CAPTURE_V2[0][1]], offsets=OFF,
             capture_side='left', orbit_direction=1, initial_radius_range_m=[.388, .70], swept_radius_m=.40)
    p.update(kw)
    return p


def b_target():
    rig = R6Rig(RT.URDF, v5_profile())
    eye, r, _, _ = rig.pose((0., 0., 0.), motor(B, OFF))
    f = r[:, 2]
    return eye + (.06 - eye[2]) / f[2] * f


class EnvelopeTests(unittest.TestCase):
    def test_v1_and_r6_unchanged(self):
        # C6: v1 capture envelope (v13c) and pick LIM_R6 are not touched by v2.
        self.assertEqual(CL.ENVELOPE_ID, 'capture_read3_v1')
        self.assertEqual(CL.limits_sha(), LIM_CAPTURE_V1_SHA)
        self.assertEqual(CL.READ3_LOGICAL, (0.07972, -0.8145, -0.32671, 1.65518))
        self.assertEqual(CL.MARGIN_DEG, (10., 10., 10., 10.))
        self.assertNotEqual(CL.limits_sha(CL2.LIM_CAPTURE_V2), CL.limits_sha())
        self.assertEqual(CL.limits_sha(LIM_R6), LIM_R6_SHA)

    def test_v2_envelope_is_B_pm15_pm5_inside_omx(self):
        for c, (a, b), m, (lo, hi) in zip(B, CL2.LIM_CAPTURE_V2, CL2.MARGIN_DEG_V2, CL.LIM_OMX):
            self.assertAlmostEqual(a, c - math.radians(m)); self.assertAlmostEqual(b, c + math.radians(m))
            self.assertGreaterEqual(a, lo + CL.M); self.assertLessEqual(b, hi - CL.M)


class ContractV5Tests(unittest.TestCase):
    def test_operator_keeps_measured_radius_instead_of_fixed_half_metre(self):
        p=v5_profile(initial_radius_range_m=[.48,.53],scene_check_mode='operator_observed',target_measurement_verified=True)
        self.assertAlmostEqual(CaptureContract(p).check_start(1,(0,0,0),(0,.599,0)),.599)
        p.pop('scene_check_mode')
        with self.assertRaises(ValueError):CaptureContract(p).check_start(1,(0,0,0),(0,.599,0))
    def test_valid_v5(self):
        c = CaptureContract(v5_profile())
        self.assertEqual((c.side, c.direction, c.radius_range), ('left', 1, (.388, .70)))
        self.assertIs(c.limits, CL2.LIM_CAPTURE_V2)
        for a, b in zip(c.validate(motor(B, OFF), OFF), B):
            self.assertAlmostEqual(a, b, places=9)
        with self.assertRaises(ValueError):
            c.validate(motor(list(CL.READ3_LOGICAL), OFF), OFF)

    def test_v5_refusals(self):
        bad = [dict(capture_side='right', orbit_direction=-1), dict(capture_side=None), dict(orbit_direction=-1),
               dict(orbit_direction=1.0), dict(orbit_direction=True), dict(initial_radius_range_m=None),
               dict(initial_radius_range_m=[.30, .70]), dict(initial_radius_range_m=[.388, .75]), dict(initial_radius_range_m=[.5, .5]),
               dict(initial_radius_range_m=[.4, float('nan')]), dict(joint_envelope='capture_read3_v1'),
               dict(joint_envelope_sha256=CL.limits_sha()), dict(capture_pose_logical=list(CL.READ3_LOGICAL)),
               dict(joint1_logical_range=[-.2, .2])]
        for kw in bad:
            with self.subTest(kw=kw), self.assertRaises(ValueError):
                CaptureContract(v5_profile(**kw))

    def test_v4_contract_has_no_side_and_start_check_is_noop(self):
        import test_orbit_capture_v4 as V4
        c = CaptureContract(V4.v4_profile())
        self.assertIsNone(c.side); self.assertIsNone(c.check_start(-1, (0, 0, 0), (9, 9, 0)))


class StartCheckTests(unittest.TestCase):
    def setUp(self):
        self.c = CaptureContract(v5_profile()); self.t = b_target()

    def test_B_target_is_left_and_inside_range(self):
        r = self.c.check_start(1, (0., 0., 0.), self.t)
        self.assertTrue(.388 <= r <= .70); self.assertAlmostEqual(r, .468, delta=.01)
        self.assertGreater(self.t[1], .5 * r)

    def test_rotated_and_translated_base(self):
        yaw, off = 1.1, np.array([2., -1.])
        rot = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
        t = rot @ self.t[:2] + off
        self.assertAlmostEqual(self.c.check_start(1, (*off, yaw), t), float(np.linalg.norm(self.t[:2])))

    def test_refusals(self):
        r = float(np.linalg.norm(self.t[:2])); u = self.t[:2] / r
        with self.assertRaisesRegex(ValueError, 'direction'):
            self.c.check_start(-1, (0., 0., 0.), self.t)
        for t, why in (((self.t[0], -self.t[1]), 'side'), ((r, 0.), 'side'), (u * .35, 'radius'), (u * .75, 'radius'),
                       ((float('nan'), 0.), 'nonfinite')):
            with self.subTest(t=t), self.assertRaisesRegex(ValueError, why):
                self.c.check_start(1, (0., 0., 0.), np.array(t))
        for scale in (.388, .70):
            self.assertAlmostEqual(self.c.check_start(1, (0., 0., 0.), u * scale), scale)


class RosCliTests(unittest.TestCase):
    def test_direction_mismatch_refused_before_ros(self):
        import orbit_capture_ros as ocr
        with tempfile.TemporaryDirectory() as d:
            prof = Path(d) / 'p.json'; prof.write_text(json.dumps(v5_profile()))
            with mock.patch.object(ocr, 'Runtime', side_effect=AssertionError('ROS runtime must not start')):
                with self.assertRaises(SystemExit):
                    ocr.main(['--execute', '--profile', str(prof), '--urdf', str(RT.URDF), '--roi', '1,2,3,4', '--product', 'can',
                              '--orientation', 'lying', '--item', 'coke250', '--direction', '-1'])


if __name__ == '__main__':
    unittest.main()
