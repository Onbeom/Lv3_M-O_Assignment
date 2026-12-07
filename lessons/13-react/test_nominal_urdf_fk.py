from pathlib import Path
import tempfile
import unittest
import numpy as np
from nominal_urdf_fk import Tree,rotation,floor_intersection
from arm_ik import fk,LIM_R6

ROBOT=Path(__file__).resolve().parents[2]/'artifacts/r6_nominal_v1/robot.urdf'
class FKTests(unittest.TestCase):
    def test_actual_expanded_chain_matches_analytic_pad_fk(self):
        tree=Tree(ROBOT);rng=np.random.default_rng(4)
        for _ in range(100):
            q=[rng.uniform(lo,hi) for lo,hi in LIM_R6];positions=dict(zip(('joint1','joint2','joint3','joint4'),q))
            t=tree.transform('end_effector_link',positions,root='link1')
            pad=(t@np.array([.009,0,0,1]))[:3]
            np.testing.assert_allclose(pad,fk(q)[0],atol=1e-12)
    def test_optical_chain_is_se3_and_explicit_inputs(self):
        tree=Tree(ROBOT);positions=dict.fromkeys(('joint1','joint2','joint3','joint4'),0.)
        t=tree.transform('camera_color_optical_frame',positions)
        np.testing.assert_allclose(t[:3,:3].T@t[:3,:3],np.eye(3),atol=1e-10)
        self.assertGreater(t[2,3],0);self.assertLess(t[2,2],0)
        with self.assertRaises(ValueError):tree.transform('camera_color_optical_frame',{})
    def test_nominal_optical_floor_projection(self):
        tree=Tree(ROBOT);p=dict.fromkeys(('joint1','joint2','joint3','joint4'),0.);t=tree.transform('camera_color_optical_frame',p)
        k=[[457.6,0,320],[0,457.6,240],[0,0,1]];point=floor_intersection(t,[320,240],k)
        self.assertIsNotNone(point);self.assertAlmostEqual(point[2],0.,places=8)
    def test_invalid_axis_and_unknown_link(self):
        with self.assertRaises(ValueError):rotation([0,0,0],0)
        with self.assertRaises(ValueError):Tree(ROBOT).transform('missing',{})
if __name__=='__main__':unittest.main()
