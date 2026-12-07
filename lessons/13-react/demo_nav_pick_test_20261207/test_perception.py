import unittest
import copy
import numpy as np
from perception_test import (bbox_from_response,locate_from_depth,select_unique_target,
                             measured_regions,encode_measured_crops,reobserve_selection)
from semantic_observation import StillWindow,observation_binding


def fixture():
    depth=np.full((80,100),600,np.uint16)
    depth[30:50,40:60]=482
    k=[[200.,0,50],[0,200.,40],[0,0,1]]
    t=np.diag([1.,-1.,-1.,1.]);t[2,3]=.6
    return dict(box=[40,30,60,50],label='pack',depth=depth,unit='mm',k=k,t_map_camera=t,
                plane_map=[0,0,1,0],usable_mask=np.ones(depth.shape,bool),
                stamps={'depth':10.,'color':10.,'info':10.,'tf':10.},now=10.1,
                calibration_verified=True)


class PerceptionTests(unittest.TestCase):
    def test_depth_yields_metric_candidate_but_never_arm_permission(self):
        r=locate_from_depth(**fixture())
        self.assertEqual(r['decision'],'candidate')
        self.assertFalse(r['actual_arm_command_allowed'])
        self.assertEqual(r['frame'],'map')
        self.assertLess(abs(r['point'][2]-.118),.002)

    def test_unverified_calibration_holds(self):
        f=fixture();f['calibration_verified']=False
        self.assertEqual(locate_from_depth(**f)['reason'],'unverified_calibration')

    def test_stale_depth_holds(self):
        f=fixture();f['stamps']['depth']=9.
        self.assertEqual(locate_from_depth(**f)['decision'],'hold')

    def test_missing_depth_does_not_invent_xyz(self):
        f=fixture();f['depth'][:]=0
        self.assertNotEqual(locate_from_depth(**f)['decision'],'candidate')

    def test_unknown_label_and_out_of_frame_box_rejected(self):
        for change in ({'label':'red_block'},{'box':[90,30,110,50]}):
            with self.subTest(change=change),self.assertRaises(ValueError):
                locate_from_depth(**{**fixture(),**change})

    def test_robot_mask_excludes_target_instead_of_fabricating(self):
        f=fixture();f['usable_mask'][:]=False
        self.assertNotEqual(locate_from_depth(**f)['decision'],'candidate')

    def test_box_schema_no_normalised_or_float_coordinates(self):
        for b in ([0,0,1000,1000],[10.,10,20,20],[20,10,10,20]):
            with self.subTest(box=b),self.assertRaises(ValueError):
                bbox_from_response(dict(found=True,label='pack',bbox=b),100,80,'pack')

    def test_not_found_is_not_a_grasp_target(self):
        self.assertIsNone(bbox_from_response(dict(found=False,label='pack',bbox=[0,0,0,0]),100,80,'pack'))

    def test_crop_classifier_cannot_supply_xyz_or_arm_permission(self):
        r=select_unique_target({'objects':[{'id':0,'label':'other'},{'id':1,'label':'pack'}]},'pack')
        self.assertEqual(r['id'],1)
        self.assertTrue(r['geometry_reobservation_required'])
        self.assertFalse(r['actual_arm_command_allowed'])
        self.assertNotIn('point',r)

    def test_ambiguous_crop_matches_cannot_be_grasped(self):
        r=select_unique_target({'objects':[{'id':0,'label':'pack'},{'id':1,'label':'pack'}]},'pack')
        self.assertEqual(r['decision'],'reobserve')

    def regions(self,stamp):
        f=fixture();f.pop('box');f.pop('label');f['stamps']={k:stamp for k in f['stamps']};f['now']=stamp+.1
        f['observation']=dict(request_id='request1',camera_id='test_d435',frame_id='optical',world_frame='map',
                              clock_id='test_clock',owner_id='test_owner',motion_generation=3,
                              sequence=round(stamp*100),generated_t=stamp)
        return measured_regions(**f)

    def refresh(self,old,fresh,**kw):
        ended=kw.get('ended',old['stamp']+.05)
        selection=select_unique_target({'objects':[{'id':0,'label':'pack'}],'observation_binding':old['binding']},
            'pack',old,dict(ended_t=ended,clock_id='test_clock',request_id='request1'))
        window=StillWindow('test_owner',3,'test_clock')
        start=old['stamp']-.1;end=max(old['stamp'],fresh['stamp'])+.1
        i=0
        while start+i*.1<=end+1e-6:
            window.add(start+i*.1,i,kw.get('base',[0,0,0]) if i==2 else [0,0,0],
                       kw.get('joints',[0]*4) if i==2 else [0]*4,
                       owner_id='test_owner',generation=3,clock_id='test_clock')
            i+=1
        return reobserve_selection(selection,old,fresh,kw.get('now',11.1),kw.get('window',window))

    def test_components_not_llm_coordinates_supply_crops(self):
        r=self.regions(10.)
        self.assertEqual(len(r['objects']),1)
        self.assertEqual(r['objects'][0]['bbox_xyxy'],[40,30,60,50])
        self.assertEqual(len(encode_measured_crops(np.zeros((80,100,3),np.uint8),r)),1)

    def test_inference_latency_requires_new_depth_stamp(self):
        old=self.regions(10.);fresh=self.regions(11.)
        r=self.refresh(old,fresh)
        self.assertEqual(r['decision'],'fresh_component')
        self.assertEqual(r['stamp'],11.)
        self.assertEqual(self.refresh(old,old)['reason'],'fresh_depth_stale')

    def test_moving_camera_or_robot_invalidates_old_classification(self):
        old=self.regions(10.);fresh=self.regions(11.)
        for kw in ({'base':[.1,0,0]},{'joints':[.1,0,0,0]}):
            with self.subTest(kw=kw):self.assertEqual(self.refresh(old,fresh,**kw)['decision'],'reobserve')

    def test_two_fresh_matches_are_ambiguous(self):
        old=self.regions(10.);fresh=self.regions(11.)
        fresh['objects'].append({**fresh['objects'][0],'id':1})
        fresh['binding']=observation_binding(fresh)
        self.assertEqual(self.refresh(old,fresh)['decision'],'reobserve')

    def test_same_frame_even_if_recent_is_not_reobservation(self):
        old=self.regions(10.)
        self.assertEqual(self.refresh(old,old,now=10.1)['reason'],'not_a_new_frame_after_inference')

    def test_older_or_pre_inference_frame_rejected(self):
        old=self.regions(11.);fresh=self.regions(10.95)
        self.assertEqual(self.refresh(old,fresh,now=11.1)['reason'],'not_a_new_frame_after_inference')
        old=self.regions(10.);fresh=self.regions(10.1)
        self.assertEqual(self.refresh(old,fresh,now=10.2,ended=10.15)['reason'],'not_a_new_frame_after_inference')

    def test_sequence_replay_and_other_request_rejected(self):
        old=self.regions(10.);fresh=self.regions(11.)
        fresh['observation']['sequence']=old['observation']['sequence']
        fresh['binding']=observation_binding(fresh)
        self.assertEqual(self.refresh(old,fresh)['reason'],'not_a_new_frame_after_inference')
        fresh=self.regions(11.);fresh['observation']['request_id']='another_request'
        fresh['binding']=observation_binding(fresh)
        self.assertEqual(self.refresh(old,fresh)['reason'],'observation_identity_changed')

    def test_endpoint_only_or_gapped_stationarity_not_proof(self):
        old=self.regions(10.);fresh=self.regions(11.)
        self.assertEqual(self.refresh(old,fresh,window={})['reason'],'continuous_stationarity_not_proven')
        w=StillWindow('test_owner',3,'test_clock')
        w.add(10.,0,[0]*3,[0]*4,owner_id='test_owner',generation=3,clock_id='test_clock')
        w.add(11.,1,[0]*3,[0]*4,owner_id='test_owner',generation=3,clock_id='test_clock')
        self.assertEqual(self.refresh(old,fresh,window=w)['reason'],'continuous_stationarity_not_proven')

    def test_wrong_request_classification_cannot_bind_same_candidate_id(self):
        old=self.regions(10.);other=copy.deepcopy(old)
        other['observation']['request_id']='other';other['binding']=observation_binding(other)
        r=select_unique_target({'objects':[{'id':0,'label':'pack'}],'observation_binding':other['binding']},
            'pack',old,dict(ended_t=10.05,clock_id='test_clock',request_id='request1'))
        self.assertEqual(r['decision'],'reobserve')


if __name__=='__main__': unittest.main()
