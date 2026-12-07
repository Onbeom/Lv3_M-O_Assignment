import unittest
import numpy as np
from camera_mesh_audit import corners
from camera_collision_screen import separation

class CollisionScreenTest(unittest.TestCase):
    def test_separated_boxes_witness(self):
        a=corners([0,0,0],[1,1,1]);b=a+[2,0,0];r=separation(a,b)
        self.assertTrue(r['separated']);n=np.array(r['normal'])
        self.assertAlmostEqual(r['projected_gap_m'],float(np.min(b@n)-np.max(a@n)),places=10)
        self.assertGreaterEqual(r['projected_gap_m'],.999)
    def test_touching_retained(self):
        a=corners([0,0,0],[1,1,1]);self.assertFalse(separation(a,a+[1,0,0])['separated'])
    def test_containment_retained(self):
        self.assertFalse(separation(corners([-1]*3,[1]*3),corners([-.1]*3,[.1]*3))['separated'])
    def test_rotated_witness_against_original_vertices(self):
        theta=.73;r=np.array([[np.cos(theta),-np.sin(theta),0],[np.sin(theta),np.cos(theta),0],[0,0,1]])
        a=corners([0]*3,[1]*3)@r.T+[.7,-.3,.5];b=a+np.array([2,0,0])@r.T;w=separation(a,b)
        self.assertTrue(w['separated']);n=np.array(w['normal']);self.assertGreater(float(np.min(b@n)-np.max(a@n)),.9)
    def test_nan_rejected(self):
        a=corners([0]*3,[1]*3);a[0,0]=np.nan
        with self.assertRaises(ValueError):separation(a,a)

if __name__=='__main__':unittest.main()
