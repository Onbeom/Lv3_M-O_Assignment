"""Replay the measured off-centre ROI; no ROS or motor access."""
import json,math,unittest
from pathlib import Path
import numpy as np
from arm_frames import motor
from orbit_r6_rig import R6Rig
from orbit_capture_model import Orbit,Snapshot,wrap
ROOT=Path(__file__).resolve().parents[2]
class OperatorAlignment(unittest.TestCase):
    def test_measured_off_centre_target_aligns_then_completes_lap(self):
        p=json.loads((ROOT/'artifacts/capture_profile_runtime_v13l_live_1.json').read_text())
        target=np.array(json.loads((ROOT/'artifacts/capture_profile_runtime_v13l_live_1.json.evidence.json').read_text())['target']['base_xyz'])
        rig=R6Rig(ROOT/'artifacts/pi_capture_runtime_v13l/r6.urdf',p)
        q=motor(p['capture_pose_logical'],p['offsets']);fixed=q[1:];base=(0.,0.,0.)
        c=Orbit(rig,calibration_verified=True,max_v=.04,max_w=.15);reasons=set()
        for i in range(2000):
            eye,r,_,_=rig.pose(base,q)
            s=Snapshot(i*.1,base,q,eye,r,(target-eye)@r,'product',dict.fromkeys(('target','depth','tf','odom','scan'),0.),np.empty((0,2)))
            a=c.update(s);reasons.add(a['reason'])
            if a['state']=='stop':break
            self.assertEqual(a['joints'][1:],fixed)
            self.assertTrue(all(lo<=v<=hi for v,(lo,hi) in zip(a['joints'],rig.limits)))
            self.assertLessEqual(abs(a['wz']),.15);self.assertLessEqual(abs(a['vx']),.04)
            x,y,z=base;v,w=a['vx'],a['wz'];dt=.1
            base=(x+v/w*(math.sin(z+w*dt)-math.sin(z)),y-v/w*(math.cos(z+w*dt)-math.cos(z)),wrap(z+w*dt)) if abs(w)>1e-8 else (x+v*dt*math.cos(z),y+v*dt*math.sin(z),z)
            q=a['joints']
        self.assertEqual(a['reason'],'lap_complete')
        self.assertIn('align_camera',reasons);self.assertIn('centre_camera',reasons)
if __name__=='__main__':unittest.main()
