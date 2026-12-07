"""PC orbit stack with the v4 capture contract (LIM_CAPTURE): rig limits, model joint check, adapter target gate.
Found while preparing Lv3 L3-04 (iii) tests: rig/adapter still used LIM_R6, so read3 stopped at once."""
import copy, unittest
from types import SimpleNamespace as NS
import numpy as np
import capture_limits as CL
from arm_frames import motor, raw_limits
from orbit_r6_rig import R6Rig
from orbit_capture_model import Orbit
from orbit_capture_adapter import Coordinator
import test_orbit_r6_runtime as RT

OFF = [.7563, .0245, .6243, .0276]
READ3_RAW = motor(list(CL.READ3_LOGICAL), OFF)
READ6_RAW = motor([0.0076, -2.1046, 1.6583, 0.6811], OFF)


def v4_profile():
    p = RT.profile()
    p.update(schema='r6_orbit_capture_v4', joint_envelope=CL.ENVELOPE_ID, joint_envelope_sha256=CL.limits_sha(),
             capture_pose_logical=list(CL.READ3_LOGICAL), joint1_logical_range=[0., .2], offsets=OFF)
    return p


def inside(q, lim):
    return all(lo <= v <= hi for v, (lo, hi) in zip(q, lim))


class RigTests(unittest.TestCase):
    def test_v4_rig_limits_are_capture_raw(self):
        rig = R6Rig(RT.URDF, v4_profile())
        self.assertTrue(inside(READ3_RAW, rig.limits)); self.assertFalse(inside(READ6_RAW, rig.limits))
        for j, ((lo, hi), (a, b), o) in enumerate(zip(rig.limits, CL.LIM_CAPTURE, OFF)):
            self.assertGreaterEqual(lo, a + o - 1e-12); self.assertLessEqual(hi, b + o + 1e-12)
        self.assertAlmostEqual(rig.limits[0][0], 0. + OFF[0]); self.assertAlmostEqual(rig.limits[0][1], .2 + OFF[0])
        drift = list(READ3_RAW); drift[3] = CL.LIM_CAPTURE[3][1] + OFF[3] + .01
        self.assertFalse(inside(drift, rig.limits))

    def test_v3_rig_unchanged(self):
        p = RT.profile(); rig = R6Rig(RT.URDF, p)
        want = raw_limits(p['offsets']); want[0] = (max(want[0][0], -2.7), min(want[0][1], 2.7))
        for a, b in zip(rig.limits, want):
            self.assertAlmostEqual(a[0], b[0]); self.assertAlmostEqual(a[1], b[1])

    def test_model_stops_on_drift_outside_capture(self):
        rig = R6Rig(RT.URDF, v4_profile()); o = Orbit(rig, calibration_verified=True)
        s = NS(base=[0., 0., 0.], joints=list(READ3_RAW), camera_origin=np.zeros(3), camera_rotation=np.eye(3),
               target_camera=np.array([0., 0., .3]), time=1., obstacles=np.zeros((0, 2)),
               ages=dict(target=0., depth=0., tf=0., odom=0., scan=0.))
        self.assertNotEqual(o.invalid(s), 'joint_limit')
        s.joints = list(READ3_RAW); s.joints[3] = CL.LIM_CAPTURE[3][1] + OFF[3] + .01
        self.assertEqual(o.invalid(s), 'joint_limit')


class PresentDriftTests(unittest.TestCase):  # Lv3 L3-06 C1/C3
    def snap(self, joints):
        return NS(base=[0., 0., 0.], joints=joints, camera_origin=np.zeros(3), camera_rotation=np.eye(3),
                  target_camera=np.array([0., 0., .3]), time=1., obstacles=np.zeros((0, 2)),
                  ages=dict(target=0., depth=0., tf=0., odom=0., scan=0.))

    def test_present_j2_j4_drift_stops(self):
        rig = R6Rig(RT.URDF, v4_profile()); o = Orbit(rig, calibration_verified=True)
        for j in (1, 2, 3):
            q = list(READ3_RAW); q[j] += .02
            self.assertNotEqual(o.invalid(self.snap(q)), 'arm_present_drift')
            q = list(READ3_RAW); q[j] -= .035
            self.assertEqual(o.invalid(self.snap(q)), 'arm_present_drift')

    def test_joint1_change_is_not_drift(self):
        rig = R6Rig(RT.URDF, v4_profile()); o = Orbit(rig, calibration_verified=True)
        q = list(READ3_RAW); q[0] += .1
        self.assertNotEqual(o.invalid(self.snap(q)), 'arm_present_drift')

    def test_start_deviation_all_four_joints(self):
        rig = R6Rig(RT.URDF, v4_profile())
        self.assertLess(rig.start_deviation(READ3_RAW), 1e-9)
        for j in range(4):
            q = list(READ3_RAW); q[j] += .015
            self.assertGreater(rig.start_deviation(q), rig.START_MATCH_RAD)

    def test_provenance_records_camera_tf_scope(self):
        import json, tempfile, hashlib
        from pathlib import Path
        from orbit_capture_ros import write_capture_provenance
        p = v4_profile(); p.update(camera_tf_scope='height_pitch_roll_only', camera_yaw_xy_verified=False)
        rig = R6Rig(RT.URDF, p)
        with tempfile.TemporaryDirectory() as d:
            w = NS(meta={}, path=Path(d))
            write_capture_provenance(w, rig, json.dumps(p).encode(), RT.URDF)
            meta = json.loads((Path(d) / 'session.json').read_text())
        self.assertEqual(meta['camera_tf_scope'], 'height_pitch_roll_only'); self.assertIs(meta['camera_yaw_xy_verified'], False)
        rig = R6Rig(RT.URDF, v4_profile())  # older profile without the fields -> not verified
        with tempfile.TemporaryDirectory() as d:
            w = NS(meta={}, path=Path(d)); write_capture_provenance(w, rig, b'{}', RT.URDF)
            self.assertIs(w.meta['camera_yaw_xy_verified'], False); self.assertEqual(w.meta['camera_tf_scope'], 'unknown')


class Ctl:
    def __init__(self, joints, contract):
        self.joints = joints; self.rig = NS(swept_clear=lambda *a: True, capture_contract=contract)
    def update(self, s): return dict(state='model_command', joints=self.joints, vx=.02, wz=.1)


class AdapterTests(unittest.TestCase):
    def run_until_arm(self, joints, contract):
        now = [10.]; sent = []
        n = Coordinator(Ctl(joints, contract), OFF, lambda t, d: sent.append((t, d)), lambda s, c: None, lambda: now[0], lambda s: True, execute=True)
        n.start()
        for src in ('base', 'arm'):
            n.on_ack(src, dict(session=n.session, seq=sorted(n.issued[src])[-1], status_seq=1, phase='probe', target_seq=None), now[0])
        n.update(NS(time=1., joints=list(READ3_RAW), base_velocity=(0., 0.)))
        return n, sent

    def test_v4_accepts_capture_target(self):
        c = R6Rig(RT.URDF, v4_profile()).capture_contract
        n, sent = self.run_until_arm(list(READ3_RAW), c)
        self.assertEqual(n.state, 'arm_wait', n.events)
        self.assertTrue(any(d['action'] == 'orbit_joints' for _, d in sent))
        self.assertFalse(any(d['action'] == 'orbit_twist' and (d['vx'] or d['wz']) for _, d in sent))

    def test_v4_rejects_outside_capture_and_r6_rejects_read3(self):
        c = R6Rig(RT.URDF, v4_profile()).capture_contract
        bad = list(READ3_RAW); bad[1] += .3
        n, sent = self.run_until_arm(bad, c); self.assertEqual(n.state, 'stopped')
        self.assertFalse(any(d['action'] == 'orbit_joints' for _, d in sent))
        n, sent = self.run_until_arm(list(READ3_RAW), None); self.assertEqual(n.state, 'stopped')  # SimRig/R6 path


if __name__ == '__main__':
    unittest.main()
