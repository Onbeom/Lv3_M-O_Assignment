"""LIM_CAPTURE (capture-only) vs LIM_R6 (pick) separation + nominal FCL artifact binding. No device access."""
import hashlib, json, math, unittest
from pathlib import Path
import capture_limits as CL
from arm_frames import motor, raw_safe
from arm_ik import LIM_R6
from arm_r6_safety import target as pick_target
from orbit_capture_contract import CaptureContract, VERIFIED
from orbit_task_packets import packets
import test_pi_arm_r6 as arm_fixture

OFF = [.7563, .0245, .6243, .0276]  # saved front + offsets (preserved; not modified)
READ1 = [0.0698, -1.4137, 1.7104, 0.4887]   # ~[4,-81,98,28] deg, boot pose (contacts in model)
READ6 = [0.0076, -2.1046, 1.6583, 0.6811]   # folded support pose 095527Z (raw - offsets)
REPO = Path(__file__).resolve().parents[2]
ART = REPO / 'artifacts/capture_limits_v1/fcl_check.json'


def contract(schema='r6_orbit_capture_v4', **kw):
    d = dict(schema=schema, frame_profile='r6-logical-v2', offsets=OFF, capture_pose_logical=list(CL.READ3_LOGICAL),
             joint1_logical_range=[0.0, 0.2], capture_gripper_m=0., joint_envelope=CL.ENVELOPE_ID,
             joint_envelope_sha256=CL.limits_sha(), **dict.fromkeys(VERIFIED, True))
    d.update(kw)
    return d


class EnvelopeTests(unittest.TestCase):
    def test_numeric_envelope(self):
        for (a, b), c, (lo, hi), m in zip(CL.LIM_CAPTURE, CL.READ3_LOGICAL, CL.LIM_OMX, CL.MARGIN_DEG):
            self.assertTrue(lo + CL.M <= a < c < b <= hi - CL.M)
            self.assertLessEqual(math.degrees(c - a), 10 + 1e-9); self.assertLessEqual(math.degrees(b - c), 10 + 1e-9)
        self.assertTrue(CL.capture_inside(CL.READ3_LOGICAL))
        for q in (READ1, READ6):
            self.assertFalse(CL.capture_inside(q))
        with self.assertRaises(ValueError):
            CL.build(margin_deg=(10, 10, 10, 11))

    def test_edge_sampling_is_dense(self):
        pts = CL.edge_samples()
        self.assertEqual(sum(1 for p in pts if p in CL.corners()), 16)
        for p in pts:
            self.assertTrue(CL.capture_inside(p))
        for j in range(4):  # consecutive samples along each joint axis <= 1 deg
            vals = sorted({round(p[j], 9) for p in pts})
            self.assertLessEqual(max(math.degrees(b - a) for a, b in zip(vals, vals[1:])), 1. + 1e-6)

    def test_pick_path_still_rejects_read3(self):
        raw = motor(CL.READ3_LOGICAL, OFF)
        self.assertFalse(raw_safe(raw, OFF))
        self.assertTrue(CL.capture_raw_safe(raw, OFF))
        self.assertFalse(CL.capture_raw_safe(motor(READ6, OFF), OFF))
        with self.assertRaises(ValueError):
            pick_target(raw, raw, .1, offsets=OFF)
        r = packets(dict(state='model_command', joints=raw, vx=.0, wz=.0), OFF, 1., 1., fixture=True,
                    calibration_verified=True, pi_profile_verified=True)
        self.assertEqual(r['state'], 'stop')
        self.assertGreater(CL.READ3_LOGICAL[3], LIM_R6[3][1])


class ContractSplitTests(unittest.TestCase):
    def test_v3_rejects_read3_v4_accepts(self):
        with self.assertRaises(ValueError):
            CaptureContract(contract('r6_orbit_capture_v3'))
        c = CaptureContract(contract())
        raw = motor(CL.READ3_LOGICAL, OFF)
        c.validate(raw, OFF, 0.)
        yaw = motor([.15, *CL.READ3_LOGICAL[1:]], OFF); c.validate(yaw, OFF, 0.)
        for bad in (motor([.3, *CL.READ3_LOGICAL[1:]], OFF), motor(READ6, OFF)):
            with self.assertRaises(ValueError):
                c.validate(bad, OFF, 0.)

    def test_v4_binds_envelope(self):
        for kw in (dict(joint_envelope='other'), dict(joint_envelope_sha256='0' * 64),
                   dict(joint1_logical_range=[-.3, .2]), dict(schema='r6_orbit_capture_v5')):
            with self.assertRaises(ValueError):
                CaptureContract(contract(**kw))


class PiGateTests(unittest.TestCase):
    def setUp(self):
        self.f = arm_fixture.R6ExecutorTests(); self.f.setUp()

    def tearDown(self):
        self.f.tearDown()

    def node(self, schema):
        n = self.f.node()
        d = contract(schema, offsets=n.off)
        p = Path(self.f.tmp.name) / 'cap.json'; p.write_text(json.dumps(d))
        n.params.update(orbit_profile_file=str(p), orbit_profile_sha256=hashlib.sha256(p.read_bytes()).hexdigest())
        self.f.observe(n, motor(CL.READ3_LOGICAL, n.off), 0.)
        return n

    def test_capture_gate_v4_ok_pick_gate_blocked(self):
        n = self.node('r6_orbit_capture_v4')
        n.capture_gate()
        with self.assertRaises(ValueError):
            n.movement_gate()
        with self.assertRaises(ValueError):
            n.capture_gate(target_raw=motor([.3, *CL.READ3_LOGICAL[1:]], n.off))
        n.pub_status(); s = json.loads(n.status_pub.sent[-1].data)
        self.assertTrue(s['orbit_ready']); self.assertFalse(s['motion_ready'])

    def test_capture_gate_v3_unchanged(self):
        n = self.node('r6_orbit_capture_v3')
        with self.assertRaises(ValueError):
            n.capture_gate()


class FclArtifactTests(unittest.TestCase):
    def test_artifact_matches_current_envelope(self):
        d = json.loads(ART.read_text())
        self.assertTrue(d['passed']); self.assertFalse(d['execution_allowed']); self.assertEqual(d['n_failed'], 0)
        self.assertEqual(d['limits_sha256'], CL.limits_sha())
        self.assertGreaterEqual(d['n_poses'], len(CL.edge_samples()) + 1)
        self.assertGreaterEqual(min(r['min_distance_m'] for r in d['worst']), CL.MIN_CLEAR_M)
        for k, p in (('urdf_sha256', REPO / 'artifacts/r6_nominal_v1/robot.urdf'),
                     ('binary_sha256', REPO / 'artifacts/capture_limits_v1/fcl_distance_probe'),
                     ('source_sha256', Path(__file__).with_name('capture_limits_fcl.py')),
                     ('limits_module_sha256', Path(CL.__file__))):
            self.assertEqual(d[k], hashlib.sha256(p.read_bytes()).hexdigest(), k)

    def test_interior_grid_artifact(self):
        g = json.loads((REPO / 'artifacts/capture_limits_v1/fcl_grid.json').read_text())
        self.assertTrue(g['passed']); self.assertEqual(g['n_poses'], 9 ** 4); self.assertLessEqual(g['max_step_deg'], 2.5 + 1e-9)
        self.assertGreaterEqual(g['min_distance_m'], CL.MIN_CLEAR_M); self.assertEqual(g['limits_sha256'], CL.limits_sha())
        for k, p in (('source_sha256', Path(__file__).with_name('capture_limits_grid.py')), ('pair_rule_sha256', Path(__file__).with_name('capture_limits_fcl.py')),
                     ('limits_module_sha256', Path(CL.__file__)), ('urdf_sha256', REPO / 'artifacts/r6_nominal_v1/robot.urdf')):
            self.assertEqual(g[k], hashlib.sha256(p.read_bytes()).hexdigest(), k)

    def test_detector_negative_control(self):
        import capture_limits_fcl as F
        r = F.check(READ6)
        self.assertTrue(any('link2' in c for c in r['contacts']), r)
        self.assertEqual(F.check(list(CL.READ3_LOGICAL))['contacts'], [])


if __name__ == '__main__':
    unittest.main()
