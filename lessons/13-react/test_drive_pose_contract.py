"""L3-24 C4: drive_read3_v1 contract. Pure."""
import hashlib
import math
from pathlib import Path
import unittest

import drive_pose_contract as D
import capture_limits as CL

HERE = Path(__file__).resolve().parent
PRE = HERE.parents[1] / 'artifacts/drive_pose_v1/pre_sha256.txt'


class DrivePose(unittest.TestCase):
    def test_contract_identity(self):
        self.assertEqual(D.CONTRACT_ID, 'drive_read3_v1')
        self.assertNotEqual(D.CONTRACT_ID, CL.ENVELOPE_ID)            # withdrawn capture contract is not reused
        self.assertEqual(len(D.contract_sha()), 64)
        self.assertEqual(D.contract_sha(), D.contract_sha())

    def test_centre_is_user_read3_and_outside_r6_wrist(self):
        import arm_ik
        for a, b in zip(D.CENTER_LOGICAL, CL.READ3_LOGICAL):
            self.assertAlmostEqual(a, b, places=9)
        self.assertGreater(D.CENTER_LOGICAL[3], arm_ik.LIM_R6[3][1])   # why a separate contract exists

    def test_tolerance_i_only(self):
        c = list(D.CENTER_LOGICAL)
        self.assertTrue(D.in_drive_pose(c))
        for j in range(4):
            for s in (-1, 1):
                q = list(c); q[j] += s * .0299
                self.assertTrue(D.in_drive_pose(q))
                q[j] = c[j] + s * .0301
                self.assertFalse(D.in_drive_pose(q))
                self.assertTrue(D.in_study_range(q))   # (ii) contains it, but (ii) is not a pass criterion

    def test_study_range_10deg_cap_omx(self):
        for (a, b), c in zip(D.STUDY_LIMITS, D.CENTER_LOGICAL):
            self.assertLessEqual(c - a, math.radians(10) + 1e-12)
            self.assertLessEqual(b - c, math.radians(10) + 1e-12)
        for (a, b), (lo, hi) in zip(D.STUDY_LIMITS, D.LIM_OMX):
            self.assertGreaterEqual(a, lo + D.M - 1e-12)
            self.assertLessEqual(b, hi - D.M + 1e-12)

    def test_invalid_inputs_not_in_pose(self):
        for bad in (None, [0, 0, 0], [math.nan, 0, 0, 0], 'abc', [0, 0, 0, math.inf]):
            self.assertFalse(D.in_drive_pose(bad))

    def test_existing_modules_byte_unchanged(self):
        want = dict(line.split()[::-1] for line in PRE.read_text().splitlines())
        for name in ('arm_ik.py', 'capture_limits.py', 'capture_limits_v2.py', 'recycle_mission.py', 'pick_r6_guard.py'):
            self.assertEqual(hashlib.sha256((HERE / name).read_bytes()).hexdigest(), want[name], name)


if __name__ == '__main__':
    unittest.main()
