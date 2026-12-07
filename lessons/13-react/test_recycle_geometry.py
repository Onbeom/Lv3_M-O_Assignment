import unittest
import math
import numpy as np
from recycle_geometry import candidates,classification_gate,depth_metres

class GeometryTests(unittest.TestCase):
    def fixture(self):
        h,w=60,80;k=np.array([[100.,0,40],[0,100,30],[0,0,1.]])
        theta=.8;r=np.array([[0,-math.sin(theta),math.cos(theta)],[-1,0,0],[0,-math.cos(theta),-math.sin(theta)]])
        t=np.eye(4);t[:3,:3]=r;t[2,3]=.3
        v,u=np.indices((h,w));rays=np.stack([u,v,np.ones_like(u)],axis=-1)@np.linalg.inv(k).T
        wr=rays@r.T;z=-.3/wr[:,:,2];z[20:35,30:48]*=.65
        return dict(depth=z,unit='m',k=k,t_world_camera=t,plane=[0,0,1,0],usable_mask=np.ones((h,w),bool),
                    stamps=dict(depth=10.,color=10.,info=10.,tf=10.),now=10.1,calibration_verified=True)
    def test_foreground_cluster_and_surface_point(self):
        f=self.fixture();r=candidates(**f);self.assertTrue(r['valid']);self.assertEqual(len(r['objects']),1)
        o=r['objects'][0];self.assertEqual(o['bbox_xyxy'],[30,20,48,35])
        self.assertAlmostEqual(o['visible_surface_median_world'][2],.105,places=6)
        self.assertFalse(o['grasp_pose_certified'])
    def test_mm_and_missing_depth(self):
        f=self.fixture();a=candidates(**f);f['depth']*=1000;f['unit']='mm';b=candidates(**f)
        np.testing.assert_allclose(a['objects'][0]['visible_surface_median_world'],b['objects'][0]['visible_surface_median_world'])
        f['depth'][:]=0;self.assertEqual(candidates(**f)['objects'],[])
        with self.assertRaises(ValueError):depth_metres(np.zeros((2,2)),'unknown')
    def test_stale_bad_tf_and_self_mask(self):
        f=self.fixture();f['calibration_verified']=False;self.assertFalse(candidates(**f)['valid'])
        f=self.fixture();f['stamps']['tf']=9;self.assertEqual(candidates(**f)['reason'],'missing_or_stale_sensor')
        f=self.fixture();f['t_world_camera'][0,0]=2
        with self.assertRaises(ValueError):candidates(**f)
        f=self.fixture();f['usable_mask'][:]=False;self.assertEqual(candidates(**f)['objects'],[])
    def test_operational_model_and_uncertainty_fail_closed(self):
        self.assertEqual(classification_gate('can',.99)['decision'],'hold')
        self.assertEqual(classification_gate('can',.99,True)['decision'],'hold')
        self.assertEqual(classification_gate('other',.99,True)['decision'],'reject')
        self.assertEqual(classification_gate('can',.7,True,True,.8)['decision'],'reobserve')
        self.assertEqual(classification_gate('can',.9,True,True,.8)['decision'],'accept')
        self.assertEqual(classification_gate('can',float('nan'),True,True,.8)['decision'],'hold')

    def test_flags_must_be_literal_booleans(self):
        for flag in ('true','false',1):
            self.assertEqual(classification_gate('can',.99,flag,True,.9)['decision'],'hold')
            self.assertEqual(classification_gate('can',.99,True,flag,.9)['decision'],'hold')
            f=self.fixture();f['calibration_verified']=flag;self.assertFalse(candidates(**f)['valid'])

if __name__=='__main__':unittest.main()
