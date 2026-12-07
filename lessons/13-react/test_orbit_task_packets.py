import unittest
from orbit_task_packets import packets

class PacketTests(unittest.TestCase):
    def result(self):return dict(state='model_command',vx=.03,wz=.1,joints=[.5,-.2,0,.1])
    def call(self,r=None,**kw):
        args=dict(result=r or self.result(),offsets=[.2,.1,.05,-.02],now=5.,observation_stamp=5.,fixture=True,calibration_verified=True,pi_profile_verified=True);args.update(kw);return packets(**args)
    def test_raw_to_logical_and_no_cmd_vel(self):
        r=self.call();self.assertEqual(r['state'],'fixture_packets');self.assertFalse(r['execution_allowed'])
        self.assertEqual({p['topic'] for p in r['packets']},{'/robot_task','/arm_task'})
        for a,b in zip(r['packets'][0]['data']['value'],[.3,-.3,-.05,.12]):self.assertAlmostEqual(a,b)
    def test_real_or_unverified_or_stale_is_stop(self):
        for kw in ({'fixture':False},{'calibration_verified':False},{'pi_profile_verified':False},{'observation_stamp':4.7},{'observation_stamp':5.1}):self.assertEqual(self.call(**kw)['state'],'stop')
    def test_limits_fail_without_silent_clamping(self):
        for key,value in (('vx',.08),('vx',-.01),('wz',.2),('joints',[0,0,.26,0]),('vx',float('nan'))):
            r=self.result();r[key]=value;self.assertEqual(self.call(r)['state'],'stop')
    def test_stop_does_not_require_calibration(self):
        r=packets(dict(state='stop',reason='target_lost'),None,0,0)
        self.assertEqual(r['reason'],'target_lost');self.assertEqual(r['packets'][0]['data']['action'],'stop')
if __name__=='__main__':unittest.main()
