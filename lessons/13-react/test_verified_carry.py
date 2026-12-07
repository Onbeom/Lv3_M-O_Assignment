import unittest
from verified_carry import VerifiedCarry

class CarryTests(unittest.TestCase):
    def ledger(self):
        l=VerifiedCarry('map1',clock=lambda:4.)
        for i in range(11):l.record_traversed_pose([i*.1,0],'map1',True,stamp=4.)
        return l
    def test_unknown_width_blocks_then_full_camera_sweep_allows(self):
        l=self.ledger();l.camera_clear({(i,0) for i in range(21)},1,'map1',True,True)
        self.assertFalse(l.lock_return([1,0],.3,'map1',True)['allowed'])
        cells=l.capsule_cells([0,0],[1,0],.3);l.camera_clear(cells,2,'map1',True,True)
        self.assertTrue(l.lock_return([1,0],.3,'map1',True)['allowed'])
        self.assertTrue(l.check_motion_segment([1,0],[.9,0],'map1'))
        self.assertFalse(l.check_motion_segment([1,0],[1,.1],'map1'))
    def test_lidar_or_unverified_evidence_cannot_certify(self):
        l=self.ledger()
        with self.assertRaises(ValueError):l.camera_clear([(0,0)],1,'map1')
        self.assertFalse(l.lock_return([1,0],.3,'map1')['allowed'])
        with self.assertRaises(ValueError):l.record_traversed_pose([2,0],'map1',True,stamp=4.)
    def test_new_obstacle_invalidates_and_old_free_cannot_override(self):
        l=self.ledger();cells=l.capsule_cells([0,0],[1,0],.3);l.camera_clear(cells,1,'map1',True,True)
        l.lock_return([1,0],.3,'map1',True);key=next(iter(l.capsule_cells([.9,0],[1,0],.3)))
        l.invalidate([key],3,'map1');l.camera_clear([key],2,'map1',True,True)
        self.assertFalse(l.check_motion_segment([1,0],[.9,0],'map1'))
        l.camera_clear([key],4,'map1',True,True);self.assertTrue(l.check_motion_segment([1,0],[.9,0],'map1'))
        with self.assertRaises(ValueError):l.check_motion_segment([1,0],[.9,0],'map2')
    def test_shortcut_across_bend_forbidden_even_if_free(self):
        l=VerifiedCarry('m',clock=lambda:4.);points=[[0,0],[.1,0],[.2,0],[.2,.1],[.2,.2]]
        for p in points:l.record_traversed_pose(p,'m',True,stamp=4.)
        l.camera_clear({(x,y) for x in range(-20,20) for y in range(-20,20)},1,'m',True,True)
        self.assertTrue(l.lock_return([.2,.2],.2,'m',True)['allowed'])
        self.assertFalse(l.check_motion_segment([.2,.2],[0,0],'m'))
        with self.assertRaises(ValueError):l.record_traversed_pose([.2,.1],'m',True,stamp=4.)

    def test_timestamp_expiration_future_and_order(self):
        now=[4.];l=VerifiedCarry('m',clock=lambda:now[0],evidence_ttl=2.,pose_ttl=.5)
        for p in ([0,0],[.1,0]):l.record_traversed_pose(p,'m',True,stamp=4.)
        cells=l.capsule_cells([0,0],[.1,0],.2)
        for stamp in (5.,1.):
            with self.assertRaises(ValueError):l.camera_clear(cells,stamp,'m',True,True)
        with self.assertRaises(ValueError):l.record_traversed_pose([.1,0],'m',True,stamp=3.9)
        l.camera_clear(cells,4.,'m',True,True)
        self.assertTrue(l.lock_return([.1,0],.2,'m',True)['allowed'])
        now[0]=4.6;self.assertFalse(l.route_valid());self.assertFalse(l.at_return_goal())
        now[0]=7.;l.pose_stamp=7.;self.assertFalse(l.route_valid())
    def test_stale_pickup_and_arrival_are_rejected(self):
        now=[4.];l=VerifiedCarry('m',clock=lambda:now[0])
        for p in ([0,0],[.1,0]):l.record_traversed_pose(p,'m',True,stamp=4.)
        l.camera_clear(l.capsule_cells([0,0],[.1,0],.2),4.,'m',True,True)
        now[0]=5.;self.assertFalse(l.lock_return([.1,0],.2,'m',True)['allowed'])
        with self.assertRaises(ValueError):l.record_loaded_pose([0,0],'m',True,stamp=6.)

if __name__=='__main__':unittest.main()
