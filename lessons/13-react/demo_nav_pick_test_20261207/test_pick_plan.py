import unittest
import numpy as np
from pick_plan_test import build_pick_plan,arm_ik
from arm_frames import motor,PROFILE


def status():
    q=[0.,.6,-.5,.2];off=[.7563,.0245,.6243,.0276]
    return dict(limits_profile=PROFILE,limits_frame='logical_urdf',joint_state_frame='raw_motor',
                motion_ready=True,auto_home=False,fault='',offsets=off,joints=motor(q,off),
                joint_age_s=.01,grip_age_s=.01,gripper=.008,status_seq=4,busy=False)


class PickPlanTests(unittest.TestCase):
    def call(self,d=None,empty=True,point=None):
        d=status() if d is None else d
        point=[.28,0.,-.04] if point is None else point
        return build_pick_plan((d,10.),point,np.eye(4),-.20,10.1,empty_confirmed=empty)

    def test_candidate_never_grants_hardware_permission(self):
        result=self.call()
        self.assertEqual(result['status'],'IK_candidate_requires_collision_and_execution_review')
        self.assertFalse(result['actual_arm_command_allowed'])
        self.assertFalse(result['whole_arm_collision_checked'])
        self.assertTrue(result['steps'])
        self.assertIn('plan_sha256',result)
        xyz,_=arm_ik.fk(result['steps'][-1]['value'])
        self.assertTrue(np.allclose(xyz,[.28,0.,.02],atol=1e-6))

    def test_capture_pose_outside_pick_range_rejected(self):
        d=status();d['joints']=[2.088,-.238,1.743,-.773]
        r=self.call(d)
        self.assertEqual(r['status'],'not_ready')
        self.assertEqual(r['steps'],[])

    def test_unknown_load_cannot_open(self):
        r=self.call(empty=False)
        self.assertEqual(r['status'],'not_ready')
        self.assertEqual(r['steps'],[])

    def test_unreachable_target_cannot_grasp(self):
        r=self.call(point=[3.,0.,0.])
        self.assertEqual(r['status'],'not_ready')

    def test_stale_measurement_and_busy_rejected(self):
        for field,value in (('joint_age_s',.8),('busy',True),('motion_ready',False)):
            d=status();d[field]=value
            with self.subTest(field=field):self.assertEqual(self.call(d)['status'],'not_ready')

    def test_no_automatic_home_or_loaded_motion(self):
        r=self.call()
        self.assertTrue(all(s['action'] in ('grip','joints') for s in r['steps']))
        self.assertEqual(r['steps'][-1]['label'],'lift')
        closes=[s for s in r['steps'] if s['label']=='close']
        self.assertEqual(len(closes),1)


if __name__=='__main__':unittest.main()
