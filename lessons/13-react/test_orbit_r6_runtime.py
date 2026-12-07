import copy
import hashlib
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
import numpy as np
from orbit_r6_rig import R6Rig,scan_points,REQUIRED
from orbit_capture_ros import Target

URDF=Path(__file__).resolve().parents[2]/'artifacts/r6_nominal_v1/robot.urdf'
def profile():return dict(schema='r6_orbit_capture_v3',capture_pose_logical=[0.]*4,joint1_logical_range=[-2.7,2.7],capture_gripper_m=0.,frame_profile='r6-logical-v2',**dict.fromkeys(REQUIRED,True),urdf_sha256=hashlib.sha256(URDF.read_bytes()).hexdigest(),offsets=[0.]*4,swept_radius_m=.55,scan_self_intervals=[],camera_K=[600,0,320,0,600,240,0,0,1],camera_frame='camera_color_optical_frame')
class RuntimeTests(unittest.TestCase):
    def test_operator_scene_uses_observation_without_near_return_stop(self):
        rig=R6Rig(URDF,profile());rig.config=dict(rig.config,scene_check_mode='operator_observed')
        s=NS(base=(0,0,0),obstacles=np.array([[.06,0.]]))
        self.assertTrue(rig.swept_clear(s,.04,0,[0.]*4))
        m=NS(ranges=[float('inf')]*360,angle_min=-np.pi,angle_increment=2*np.pi/360,range_min=.05,range_max=8.)
        m.ranges[180]=0.;m.ranges[181]=float('nan');m.ranges[182]=.15
        self.assertEqual(scan_points(m,np.eye(4),rig.config).shape,(1,2))
        m.ranges=m.ranges[:90]
        with self.assertRaises(ValueError):scan_points(m,np.eye(4),rig.config)
    def test_literal_flags_hash_and_explicit_numeric_profile(self):
        for field in REQUIRED:
            for value in (False,'true',1,None):
                p=profile();p[field]=value
                with self.assertRaises(ValueError):R6Rig(URDF,p)
        p=profile();p['urdf_sha256']='bad'
        with self.assertRaises(ValueError):R6Rig(URDF,p)
        p=profile();p['swept_radius_m']=.2
        with self.assertRaises(ValueError):R6Rig(URDF,p)
    def test_nominal_FK_changes_with_raw_joints_and_has_full_envelope(self):
        rig=R6Rig(URDF,profile());a=rig.pose([0,0,0],[0,0,0,0]);b=rig.pose([0,0,0],[.4,0,0,0])
        self.assertFalse(np.allclose(a[0],b[0]));s=NS(base=(0,0,0),obstacles=np.array([[.56,0.]]))
        self.assertFalse(rig.swept_clear(s,.04,0,[0.]*4))
    def test_all_scan_coverage_and_no_implicit_self_filter(self):
        m=NS(ranges=[float('inf')]*360,angle_min=-np.pi,angle_increment=2*np.pi/360,range_min=.05,range_max=8.)
        self.assertEqual(scan_points(m,np.eye(4),profile()).shape,(0,2))
        m.ranges[180]=.15;self.assertAlmostEqual(scan_points(m,np.eye(4),profile())[0,0],.15)
        for bad in (0.,float('nan'),-float('inf')):
            m.ranges[180]=bad
            with self.assertRaises(ValueError):scan_points(m,np.eye(4),profile())
        m.ranges=[float('inf')]*90
        with self.assertRaises(ValueError):scan_points(m,np.eye(4),profile())
    def test_target_spatial_colour_depth_loss_stop(self):
        rgb=np.full((100,100,3),[200,10,10],dtype=np.uint8);d=np.full((100,100),1000,dtype=np.uint16)
        k=[100,0,50,0,100,50,0,0,1];target=Target((40,40,20,20))
        point,_=target.locate(rgb,d,'16UC1',k,np.eye(4));self.assertAlmostEqual(point[2],1.)
        rgb[:]=[10,200,10]
        with self.assertRaises(ValueError):target.locate(rgb,d,'16UC1',k,np.eye(4))
        rgb[:]=[200,10,10];d[:]=1200
        with self.assertRaises(ValueError):target.locate(rgb,d,'16UC1',k,np.eye(4))
        d[:]=0
        with self.assertRaises(ValueError):target.locate(rgb,d,'16UC1',k,np.eye(4))
if __name__=='__main__':unittest.main()
