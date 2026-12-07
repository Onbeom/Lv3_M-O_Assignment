import math
import unittest
import numpy as np
from orbit_capture_model import Orbit,SimRig,Snapshot,wrap


def fixture(radius=.65,direction=1):
    target=np.array([0.,0.,.08]);pitch=math.atan2(.12,radius-.15)
    rig=SimRig(pitch);base=(-radius,0.,-direction*math.pi/2);q=(direction*math.pi/2,0,0,0)
    controller=Orbit(rig,direction=direction,calibration_verified=True)
    return rig,target,base,q,controller


def snap(rig,target,base,q,t=0):
    eye,r,_,_=rig.pose(base,q)
    return Snapshot(t,base,q,eye,r,(target-eye)@r,'product-A',dict.fromkeys(['target','depth','tf','odom','scan'],0),np.empty((0,2)))


class OrbitTests(unittest.TestCase):
    def test_full_lap_preserves_initial_measured_radius(self):
        for direction in (-1,1):
            rig,target,b,q,c=fixture(direction=direction);max_error=0
            for step in range(2000):
                result=c.update(snap(rig,target,b,q,step*.1))
                if result['state']=='stop':break
                v,w=result['vx'],result['wz'];x,y,yaw=b
                if abs(w)>1e-8:b=(x+v/w*(math.sin(yaw+w*.1)-math.sin(yaw)),y-v/w*(math.cos(yaw+w*.1)-math.cos(yaw)),wrap(yaw+w*.1))
                else:b=(x+v*.1*math.cos(yaw),y+v*.1*math.sin(yaw),yaw)
                q=tuple(result['joints']);max_error=max(max_error,abs(np.linalg.norm(b[:2])-c.radius0))
            self.assertEqual(result['reason'],'lap_complete',result)
            self.assertLess(max_error,.025)
            self.assertLess(abs(c.radius0-.65),1e-8)
            self.assertNotAlmostEqual(c.depth0,c.radius0)

    def test_small_radius_reduces_speed_consistently(self):
        rig,target,b,q,c=fixture(.35);r=c.update(snap(rig,target,b,q))
        self.assertLess(r['vx'],.04);self.assertLessEqual(abs(r['wz']),.15)
        self.assertAlmostEqual(r['vx']/abs(r['wz']),.35,places=4)

    def test_angle_wrap_and_wobble_not_counted_as_lap(self):
        rig,target,b,q,c=fixture()
        c.update(snap(rig,target,b,q,0))
        for i,angle in enumerate([math.pi+.03,math.pi-.03]*30,1):
            b=(.65*math.cos(angle),.65*math.sin(angle),wrap(angle+math.pi/2));q=(math.pi/2,0,0,0)
            result=c.update(snap(rig,target,b,q,i*.1))
        self.assertLess(abs(c.progress),.07);self.assertNotEqual(result['reason'],'lap_complete')

    def test_sensor_loss_target_jump_and_identity_stop(self):
        for fault in ('stale_target','stale_depth','stale_tf','stale_odom','stale_scan','jump','identity','nan'):
            rig,target,b,q,c=fixture();c.update(snap(rig,target,b,q,0));state=snap(rig,target,b,q,.1)
            if fault.startswith('stale_'):state.ages[fault[6:]]=.6
            if fault=='jump':state.target_camera=state.target_camera+np.array([.2,0,0])
            if fault=='identity':state.target_id='other'
            if fault=='nan':state.target_camera[2]=float('nan')
            result=c.update(state);self.assertEqual(result['state'],'stop');self.assertEqual(result['vx'],0)
            self.assertEqual(c.update(snap(rig,target,b,q,.2))['state'],'stop','stop is latched')

    def test_arm_protrusion_obstacle_and_unverified_calibration_stop(self):
        rig,target,b,q,c=fixture();rig.arm_length=.30;state=snap(rig,target,b,q)
        eye,_,_,direction=rig.pose(b,q);state.obstacles=np.array([eye[:2]+.09*direction])
        self.assertEqual(c.update(state)['reason'],'swept_body_or_arm_obstacle')
        c=Orbit(rig);self.assertEqual(c.update(snap(rig,target,b,q))['reason'],'unverified_camera_and_arm_calibration')

    def test_speed_saturation_stops_translation_and_camera_offset_changes_gaze(self):
        rig,target,b,q,c=fixture();b=(b[0],b[1],b[2]-.2);q=(q[0]+.2,0,0,0)
        result=c.update(snap(rig,target,b,q));self.assertEqual(result['vx'],0)
        self.assertLessEqual(abs(result['wz']),.15)
        rig,target,b,q,c=fixture();rig.pivot=(.04,.03)
        result=c.update(snap(rig,target,b,q))
        self.assertNotEqual(result['state'],'stop',result)
        self.assertGreater(abs(result['joints'][0]-q[0]),.005)

    def test_joint_limit_malformed_and_initial_alignment(self):
        rig,target,b,q,c=fixture();q=(3,0,0,0)
        self.assertEqual(c.update(snap(rig,target,b,q))['reason'],'joint_limit')
        rig,target,b,q,c=fixture();b=(-.65,0,0);q=(0,0,0,0)
        command=c.update(snap(rig,target,b,q));self.assertEqual(command['vx'],0);self.assertLessEqual(abs(command['wz']),.15)
        rig,target,b,q,c=fixture();state=snap(rig,target,b,q);state.joints=(0,)
        self.assertEqual(c.update(state)['state'],'stop')


    def test_calibration_flag_must_be_literal_boolean(self):
        rig,target,b,q,_=fixture();c=Orbit(rig,calibration_verified='false')
        self.assertEqual(c.update(snap(rig,target,b,q))['reason'],'unverified_camera_and_arm_calibration')

if __name__=='__main__':unittest.main()
