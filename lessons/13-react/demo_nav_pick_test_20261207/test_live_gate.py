import unittest,numpy as np
from live_gate_test import safe_path,FixedArmGate
class Gates(unittest.TestCase):
    def state(self,seq,v=0.):
        return dict(sensors={
          'arm':dict(data=dict(busy=False,fault='',auto_home=False,joint_state_frame='raw_motor',limits_frame='logical_urdf',limits_profile='r6-logical-v2',orbit_ready=True,offsets=[0.,0.,0.,0.])),
          'joints':dict(data=dict(names=['joint1','joint2','joint3','joint4','gripper_left_joint'],position=[1.,.2,.3,.4,0.])),
          'odom':dict(data=dict(x=0.,y=0.,yaw=0.,vx=v,wz=0.,frame='odom'),source_seq=seq,age_s=.02)})
    def gate(self):return FixedArmGate([1.,.2,.3,.4],[0.]*4,0.)
    def test_path_blocks_unknown(self):
        g=np.zeros((60,60),int);g[30,30]=-1
        self.assertFalse(safe_path(g,[-1.5,-1.5],.05,[(0.,0.),(.4,0.)],.3))
    def test_path_clear(self):self.assertTrue(safe_path(np.zeros((60,60)),[-1.5,-1.5],.05,[(0.,0.),(.4,0.)],.3))
    def test_path_sweeps_between_endpoints(self):
        g=np.zeros((100,100));g[50,50]=100
        self.assertFalse(safe_path(g,[-2.5,-2.5],.05,[(-1.,0.),(1.,0.)],.3))
    def test_path_blocks_outside(self):self.assertFalse(safe_path(np.zeros((60,60)),[0.,0.],.05,[(0.,0.)],.3))
    def test_zero_continuous(self):
        g=self.gate()
        for i in range(8):g.inspect(self.state(i+1),10+i*.1,10.02+i*.1)
        self.assertTrue(g.zero_confirmed())
    def test_gap_cannot_recover_from_one_sample(self):
        g=self.gate()
        for i in range(8):g.inspect(self.state(i+1),10+i*.1,10.02+i*.1)
        with self.assertRaises(ValueError):g.inspect(self.state(9),12.,12.02)
        self.assertFalse(g.zero_confirmed());self.assertTrue(g.locked)
    def test_motion_resets_zero(self):
        g=self.gate()
        for i in range(8):g.inspect(self.state(i+1),10+i*.1,10.02+i*.1)
        g.inspect(self.state(9,.01),10.8,10.82);self.assertFalse(g.zero_confirmed())
    def test_arm_movement_locks(self):
        g=self.gate();s=self.state(1);s['sensors']['joints']['data']['position'][3]+=.02
        with self.assertRaises(ValueError):g.inspect(s,10.,10.02)
        self.assertTrue(g.locked)
    def test_frame_change_locks(self):
        g=self.gate();s=self.state(1);s['sensors']['odom']['data']['frame']='map'
        with self.assertRaises(ValueError):g.inspect(s,10.,10.02)
    def test_duplicate_cannot_extend_zero(self):
        g=self.gate()
        for i in range(8):g.inspect(self.state(1),10+i*.1,10.02+i*.1)
        self.assertFalse(g.zero_confirmed())
    def test_zero_requires_source_after_stop(self):
        g=self.gate();g.start_zero(10.5)
        for i in range(8):g.inspect(self.state(i+1),10+i*.1,10.02+i*.1)
        self.assertFalse(g.zero_confirmed())
    def test_zero_expires(self):
        g=self.gate()
        for i in range(8):g.inspect(self.state(i+1),10+i*.1,10.02+i*.1)
        self.assertFalse(g.zero_confirmed(11.5))
if __name__=='__main__':unittest.main()
