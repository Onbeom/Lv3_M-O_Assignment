import unittest
from camera_mesh_audit import corners
from folded_arm_study import common_hull_radius

class FoldProxyTest(unittest.TestCase):
    def test_known_overlap(self):
        a=corners([0,0,0],[1,1,1]);b=a+[.5,0,0];r=common_hull_radius(a,b)
        self.assertAlmostEqual(r['common_hull_insphere_radius_m'],.25,places=7)
    def test_separation_and_contact(self):
        a=corners([0,0,0],[1,1,1]);self.assertAlmostEqual(common_hull_radius(a,a+[1,0,0])['common_hull_insphere_radius_m'],0.,places=7)
        self.assertAlmostEqual(common_hull_radius(a,a+[2,0,0])['common_hull_insphere_radius_m'],-.5,places=7)
    def test_contained_convex_volume_is_positive(self):
        r=common_hull_radius(corners([-1]*3,[1]*3),corners([-.1]*3,[.1]*3))
        self.assertAlmostEqual(r['common_hull_insphere_radius_m'],.1,places=7)

if __name__=='__main__':unittest.main()
