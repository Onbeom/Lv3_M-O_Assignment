import copy
import json
from types import SimpleNamespace as NS
import unittest
import test_pc_all_safety as fixtures
from pick_r6_guard import validate_arm,arrived

def status():return dict(limits_profile='r6-logical-v2',limits_frame='logical_urdf',joint_state_frame='raw_motor',motion_ready=True,auto_home=False,fault='',offsets=[0.]*4,joints=[0.]*4,gripper=0.,joint_age_s=0.,grip_age_s=0.,status_seq=2,arm_task_id='A',command_accepted=True,measurement_after_command=True,raw_target=[0.]*4,gripper_target=0.,busy=False)
class GuardTests(unittest.TestCase):
    def test_missing_stale_fault_and_invalid_numeric_status_rejected(self):
        self.assertEqual(validate_arm((status(),1.),1.)['limits_profile'],'r6-logical-v2')
        for key,value in [('fault','rejected'),('offsets',None),('joints',[0,0,1.,0]),('grip_age_s',.6),('motion_ready','true'),('joint_age_s',None)]:
            d=status();d[key]=value
            with self.assertRaises((ValueError,TypeError)):validate_arm((d,1.),1.)
        for snapshot in (None,(status(),0.)):
            with self.assertRaises(ValueError):validate_arm(snapshot,1.)
    def test_command_id_new_measurement_and_target_are_all_required(self):
        d=status();self.assertTrue(arrived(d,'A',1));self.assertTrue(arrived(d,'A',1,grip=True))
        for key,value in [('arm_task_id','B'),('status_seq',1),('measurement_after_command',False),('command_accepted',False),('busy',True),('raw_target',[.1,0,0,0])]:
            v=dict(d,**{key:value});self.assertFalse(arrived(v,'A',1))
        self.assertFalse(arrived(dict(d,gripper_target=.01),'A',1,grip=True))
    def fixture(self):
        x=fixtures.pi_fixture();x.arm_snapshot=(status(),0.)
        x.require_r6=type(x).require_r6.__get__(x);x.clock=0.
        x.require_r6.__func__.__globals__['time']=NS(monotonic=lambda:x.clock)
        x.p=lambda name:.8;x.expected_arm_task=('A',1)
        return x
    def test_rejected_output_stops_base_and_latches_abort_no_automatic_open(self):
        x=self.fixture();x.arm_snapshot=(dict(status(),fault='raw target rejected'),0.)
        with self.assertRaises(RuntimeError):x.arm_pub.publish(NS(data=json.dumps(dict(action='home'))))
        self.assertTrue(x.abort.is_set());self.assertEqual(x.outputs,[{'action':'stop'}])
        x.worker=__import__('threading').current_thread()
        with self.assertRaises(Exception):x.arm_pub.publish(NS(data=json.dumps(dict(action='open'))))
        self.assertEqual(x.outputs,[{'action':'stop'}])
    def test_matching_target_wait_needs_fresh_settled_updates(self):
        x=self.fixture()
        def wait(dt):
            x.clock+=dt;d=status();d['status_seq']=2+int(x.clock/.1);x.arm_snapshot=(d,x.clock)
        x.wait=wait;x.wait_command();self.assertGreaterEqual(x.clock,.3)
    def test_wrong_id_stale_or_unreached_never_finishes(self):
        for field,value in [('arm_task_id','old'),('raw_target',[.2,0,0,0]),('measurement_after_command',False),('gripper_target',.01)]:
            x=self.fixture()
            def wait(dt):
                x.clock+=dt;d=status();d[field]=value;d['status_seq']=2+int(x.clock/.1);x.arm_snapshot=(d,x.clock)
            x.wait=wait
            with self.assertRaises(RuntimeError):x.wait_command(grip=field=='gripper_target')
    def test_worker_assigns_unique_arm_identity(self):
        x=self.fixture();x.arm=status()
        x.arm_pub=x._worker_publisher_class(x,NS(publish=lambda msg:x.outputs.append(json.loads(msg.data))),arm=True)
        x.arm_pub.publish(NS(data=json.dumps(dict(action='joints',value=[0.]*4))))
        self.assertEqual(x.expected_arm_task[0],x.outputs[-1]['arm_task_id'])
if __name__=='__main__':unittest.main()
