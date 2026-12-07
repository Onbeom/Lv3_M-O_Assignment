import unittest,numpy as np
from local_map_test import build
class Mapping(unittest.TestCase):
    def scan(self,ranges):return dict(t_odom_scan=np.eye(4).tolist(),range_min=.1,range_max=3.,angle_min=0.,angle_increment=.1,ranges=ranges)
    def test_only_finite_valid_returns(self):
        g,m=build([self.scan([1.,float('inf'),float('nan'),0.,3.,-.3])])
        self.assertEqual(m['valid_hits'],1);self.assertGreater(m['free_cells'],0);self.assertGreater(m['unknown_cells'],0)
    def test_unknown_no_returns(self):
        g,m=build([self.scan([float('inf')])]);self.assertTrue((g==-1).all())
    def test_endpoint_occupied_and_no_beyond(self):
        g,m=build([self.scan([1.])]);self.assertEqual(int(g[80,100]),100);self.assertEqual(int(g[80,101]),-1)
    def test_later_ray_does_not_clear_existing_hit(self):
        g,m=build([self.scan([1.]),self.scan([2.])]);self.assertEqual(int(g[80,100]),100)
    def test_invalid_rotation(self):
        s=self.scan([1.]);s['t_odom_scan'][0][0]=2
        with self.assertRaises(ValueError):build([s])
    def test_missing_evidence(self):
        with self.assertRaises(ValueError):build([])
if __name__=='__main__':unittest.main()
