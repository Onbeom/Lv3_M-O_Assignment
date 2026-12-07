import copy
import json
import math
import yaml
from pathlib import Path
import tempfile
from types import SimpleNamespace as NS
import unittest
import numpy as np
from arm_frames import logical,motor,raw_safe,raw_limits,PROFILE
from arm_r6_safety import profile,target
from joint_frames_relay import convert,read_profile
from orbit_r6_rig import R6Rig
from orbit_capture_model import Orbit,Snapshot
from test_orbit_r6_runtime import profile as rig_profile,URDF

OFF=[.7563,.0245,.6243,.0276]
class FrameTests(unittest.TestCase):
    def test_one_conversion_round_trip_and_independent_limits(self):
        raw=motor([0,0,.2,.3],OFF)
        self.assertAlmostEqual(raw[2],.8243);self.assertTrue(raw_safe(raw,OFF))
        self.assertTrue(np.allclose(logical(raw,OFF),[0,0,.2,.3]))
        self.assertFalse(raw_safe(motor([0,0,.201,0],OFF),OFF))
        self.assertFalse(raw_safe(motor([2.7,0,0,0],OFF),OFF)) # logical valid, motor >pi.
        self.assertFalse(raw_safe(raw,None))
    def test_target_and_saved_pose_apply_geometric_limit_once(self):
        saved=dict(_j1_front=OFF[0],_offsets=OFF[1:],home=[0,0,.2,.3])
        self.assertIn('home',profile(saved)['poses'])
        raw=motor(saved['home'],OFF)
        self.assertEqual(target(raw,OFF,.1,offsets=OFF),raw)
        with self.assertRaises(ValueError):target(raw,OFF,.1)
        with self.assertRaises(ValueError):target(motor([0,0,.21,0],OFF),OFF,.1,offsets=OFF)
    def test_joint_relay_keeps_original_wheels_gripper_and_velocity(self):
        msg=NS(name=['wheel_left_joint','joint1','joint2','joint3','joint4','gripper_left_joint'],position=[1.,*OFF,.01],velocity=[0.]*6,effort=[])
        old=copy.deepcopy(msg);converted=convert(msg,OFF)
        self.assertEqual(msg.position,old.position);self.assertEqual(converted.position,[1.,0.,0.,0.,0.,.01]);self.assertEqual(converted.velocity,old.velocity)
        # Re-applying to already converted data is NOT allowed by the graph: only raw topic subscription.
        source=Path(__file__).with_name('joint_frames_relay.py').read_text();self.assertIn("JointState,'/joint_states',self.update",source)
        self.assertNotIn("create_subscription(JointState,'/joint_states_urdf'",source)
    def test_joint_relay_missing_and_nonfinite_inputs_rejected(self):
        for names,positions in [(['joint1'],[0.]),(['joint1']*4,[0.]*4),(['joint1','joint2','joint3','joint4'],[0.,0.,float('nan'),0.])]:
            with self.assertRaises(ValueError):convert(NS(name=names,position=positions,velocity=[],effort=[]),OFF)
        with self.assertRaises(ValueError):convert(NS(name=['joint1','joint2','joint3','joint4'],position=[0.]*4,velocity=[],effort=[]),None)
    def test_actual_pi_snapshot_unmeasured_effort_is_preserved(self):
        root=Path(__file__).resolve().parents[2]
        snapshot=json.loads((root/'artifacts/pi_readonly_v1/ros_snapshot.json').read_text())
        value=next(d for d in yaml.safe_load_all(snapshot['topics']['/joint_states']['stdout']) if isinstance(d,dict))
        msg=NS(name=value['name'],position=value['position'],velocity=value['velocity'],effort=value['effort'])
        original=copy.deepcopy(msg);out=convert(msg,OFF)
        self.assertTrue(all(math.isnan(v) for v in out.effort));self.assertEqual(out.velocity,original.velocity)
        self.assertEqual(msg.position,original.position)
        for name,zero in zip(('joint1','joint2','joint3','joint4'),OFF):
            i=out.name.index(name);self.assertAlmostEqual(out.position[i],original.position[i]-zero)
        for name in ('wheel_left_joint','wheel_right_joint','gripper_left_joint','gripper_right_joint'):
            i=out.name.index(name);self.assertEqual(out.position[i],original.position[i])

    def test_real_rig_FK_uses_logical_angles_and_accepts_solver_array(self):
        a=R6Rig(URDF,rig_profile());p=rig_profile();p['offsets']=OFF;p['joint1_logical_range']=[-1.7,1.7];b=R6Rig(URDF,p)
        eye,r,*_=a.pose([0,0,0],[0.]*4);eye2,r2,*_=b.pose([0,0,0],np.array(OFF))
        self.assertTrue(np.allclose(eye,eye2));self.assertTrue(np.allclose(r,r2));self.assertAlmostEqual(b.limits[2][1],.8243)
        state=Snapshot(0.,(0.,0.,0.),tuple(OFF),eye2,r2,np.array([0.,0.,1.]),'fixture',dict.fromkeys(['target','depth','tf','odom','scan'],0.),np.empty((0,2)))
        command=Orbit(b,calibration_verified=True).update(state)
        self.assertNotEqual(command.get('reason'),'malformed_snapshot',command)
if __name__=='__main__':unittest.main()
