import unittest
import numpy as np
from vla_training_audit import decode,violations
class CoverageTests(unittest.TestCase):
    def test_speeds_and_R6_limits(self):
        a=np.zeros((2,7));a[0]=[.1,.3,0,0,.4,.4,0];a[1,0]=-.08
        r=violations(a);self.assertEqual(r['any_arm'],1);self.assertEqual(r['per_joint']['joint3'],1);self.assertEqual(r['per_joint']['joint4'],1)
        self.assertEqual(r['forward_over_point08'],1);self.assertEqual(r['reverse_over_point05'],1);self.assertEqual(r['yaw_over_point20'],1)
    def test_bad_normalized_input(self):
        for a in (np.ones((1,8)),np.ones((1,7))*1.1,np.ones((1,7))*float('nan')):
            with self.assertRaises(ValueError):decode(a)
    def test_decode_width(self):self.assertEqual(decode(np.zeros((2,7))).shape,(2,7))
if __name__=='__main__':unittest.main()
