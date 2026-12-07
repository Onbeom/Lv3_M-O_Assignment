import unittest
from demo_owner_contract import DemoOwner,HumanHandoff,MeasuredAck,SimAck,PlanDescriptor

PROFILE='1'*64
OFFSET='2'*64
POSES={'capture_B':(2.088,-.238,1.743,-.773),
       'drive_v2':(.6451,-.7162,-.0882,1.9569),
       'R6_pick':(.7,-1.,.2,0.)}
PLANS={
 'transition':PlanDescriptor('transition','capture_B','drive_v2',POSES['capture_B'],POSES['drive_v2'],PROFILE,OFFSET,'3'*64),
 'nav':PlanDescriptor('nav','drive_v2','drive_v2',POSES['drive_v2'],POSES['drive_v2'],PROFILE,OFFSET,'4'*64),
 'pick':PlanDescriptor('pick','R6_pick','hold_after_pick',POSES['R6_pick'],(.8,-.5,.3,-.4),PROFILE,OFFSET,'5'*64)}
IDS={k:v.plan_sha for k,v in PLANS.items()}


class OwnerTests(unittest.TestCase):
    def new(self):return DemoOwner(PROFILE,OFFSET,POSES,tuple(PLANS.values()))

    def ready(self,mode='drive_v2'):
        o=self.new();o.human_handoff(HumanHandoff('boot','demo','session',7))
        d=dict(source='measured_ros',boot_id='boot',owner_id='demo',session_id='session',generation=7,
               profile_sha=PROFILE,offset_sha=OFFSET,status_seq=1,source_age_s=.01,generated_t=100.,fault='',
               kind='idle',active_command=None,wheels_zero=True,arm_hold=True,load='empty',mode=mode,
               joint_state_frame='raw_motor',measured_raw=list(POSES[mode]),measured_velocity=[0.]*4,
               gripper=.008,grip_age_s=.01)
        self.assertEqual(o.owner_ack(MeasuredAck(d,10.),10.1)['decision'],'candidate')
        return o,d

    def begin(self,o,kind,**kw):return o.begin(kind,IDS[kind],now=kw.pop('now',10.1),**kw)

    def ack(self,d,command,**kw):
        return {**d,'command_id':command['command_id'],'plan_sha':command['plan_sha'],
                'status_seq':2,'measurement_after_command':True,'accepted_t':100.1,
                'generated_t':100.2,'kind':'arrived','mode':command['target_mode'],
                'measured_raw':list(command['target_raw']),**kw}

    def test_timeout_never_steals_capture_owner(self):
        o=self.new()
        self.assertEqual(self.begin(o,'nav')['decision'],'reject')
        self.assertEqual(o.state,'waiting_for_human_handoff')

    def test_human_notice_alone_never_opens_motion(self):
        o=self.new();r=o.human_handoff(HumanHandoff('boot','demo','session',7))
        self.assertFalse(r['actual_publish_allowed'])
        self.assertEqual(self.begin(o,'nav')['decision'],'reject')

    def test_simulated_ack_cannot_enter_measured_parser(self):
        _,d=self.ready();o=self.new();o.human_handoff(HumanHandoff('boot','demo','session',7))
        self.assertEqual(o.owner_ack(SimAck(d),10.1)['decision'],'not_ready')

    def test_capture_pose_not_drive_or_pick(self):
        o,_=self.ready('capture_B')
        self.assertEqual(self.begin(o,'nav')['decision'],'reject')
        self.assertEqual(self.begin(o,'pick')['decision'],'reject')

    def test_transition_and_fresh_ack_only_update_logical_contract(self):
        o,d=self.ready('capture_B');r=self.begin(o,'transition')
        self.assertFalse(r['actual_publish_allowed'])
        out=o.command_ack(MeasuredAck(self.ack(d,r['command']),10.),10.1)
        self.assertEqual(o.mode,'drive_v2');self.assertFalse(out['actual_publish_allowed'])

    def test_third_command_waits_for_actual_stop_and_new_pose_review(self):
        o,d=self.ready();a=self.begin(o,'nav')['command'];o.cancel()
        self.assertEqual(self.begin(o,'nav')['decision'],'reject')
        self.assertEqual(o.command_ack(MeasuredAck(self.ack(d,a,kind='stopped'),10.),10.1)['decision'],'candidate')
        self.assertEqual(self.begin(o,'nav')['decision'],'reject')

    def test_wrong_command_and_replay_cannot_finish_current(self):
        o,d=self.ready();a=self.begin(o,'nav')['command']
        for extra in ({'command_id':'old'},{'status_seq':1}):
            self.assertEqual(o.command_ack(MeasuredAck(self.ack(d,a,**extra),10.),10.1)['decision'],'ignore')
            self.assertIsNotNone(o.active)

    def test_boot_offset_or_owner_change_locks_without_retry(self):
        for extra in ({'boot_id':'new_boot'},{'owner_id':'capture'},{'offset_sha':'f'*64}):
            o,d=self.ready();a=self.begin(o,'nav')['command']
            self.assertEqual(o.command_ack(MeasuredAck(self.ack(d,a,**extra),10.),10.1)['decision'],'not_ready')
            self.assertEqual(self.begin(o,'nav')['decision'],'reject')

    def test_precommand_stale_and_missing_hold_not_arrival(self):
        for extra in ({'generated_t':100.0},{'source_age_s':1.},{'arm_hold':False},{'measurement_after_command':False}):
            o,d=self.ready();a=self.begin(o,'nav')['command']
            self.assertEqual(o.command_ack(MeasuredAck(self.ack(d,a,**extra),10.),10.1)['decision'],'not_ready')

    def test_after_pick_held_or_missed_no_auto_navigation_or_open(self):
        for load in ('held','empty','unknown'):
            o,d=self.ready('R6_pick');a=self.begin(o,'pick')['command']
            o.command_ack(MeasuredAck(self.ack(d,a,load=load),10.),10.1)
            self.assertEqual(o.state,'terminal_hold')
            self.assertEqual(self.begin(o,'nav')['decision'],'reject')
            self.assertEqual(o.begin('open','b'*64,now=10.1)['decision'],'reject')

    def test_wrong_raw_position_frame_or_velocity_cannot_finish(self):
        for extra in ({'measured_raw':[1.,-1.,.2,0.]},{'joint_state_frame':'logical_urdf'},
                      {'measured_velocity':[.02,0,0,0]},{'grip_age_s':1.}):
            o,d=self.ready();a=self.begin(o,'nav')['command']
            self.assertEqual(o.command_ack(MeasuredAck(self.ack(d,a,**extra),10.),10.1)['decision'],'not_ready')

    def test_arbitrary_mode_target_or_unregistered_plan_rejected(self):
        o,_=self.ready('capture_B')
        self.assertEqual(self.begin(o,'transition',target_raw=[0]*4)['decision'],'reject')
        self.assertEqual(self.begin(o,'transition',target_mode='R6_pick')['decision'],'reject')
        self.assertEqual(o.begin('transition','a'*64,now=10.1)['decision'],'reject')
        self.assertEqual(o.begin('transition','z'*64,now=10.1)['decision'],'reject')

    def test_returned_nested_mutation_cannot_rewrite_internal_plan(self):
        o,d=self.ready('capture_B');a=self.begin(o,'transition')['command']
        expected=o.active['target_raw'];a['target_raw'][0]=1.7
        self.assertEqual(o.active['target_raw'],expected)
        self.assertEqual(o.command_ack(MeasuredAck(self.ack(d,a),10.),10.1)['decision'],'not_ready')
        self.assertNotEqual(o.mode,'drive_v2')
        with self.assertRaises(TypeError):o.active['plan_sha']='b'*64

    def test_malformed_payload_never_escapes_and_locks_active(self):
        for value in (None,[],1,True,'bad'):
            o,d=self.ready();a=self.begin(o,'nav')['command']
            self.assertEqual(o.command_ack(MeasuredAck(value,10.),10.1)['decision'],'not_ready')
            self.assertEqual(o.state,'locked_unconfirmed')
            self.assertEqual(o.command_ack(MeasuredAck(self.ack(d,a),10.),10.1)['decision'],'not_ready')
            o2=self.new();o2.human_handoff(HumanHandoff('boot','demo','session',7))
            self.assertEqual(o2.owner_ack(MeasuredAck(value,10.),10.1)['decision'],'not_ready')

    def test_missing_bool_numeric_sequence_and_nested_vectors_rejected(self):
        for field,value in (('generation',True),('status_seq',True),('status_seq',-1),('source_age_s',True),
                            ('measured_raw',[True,0,0,0]),('measured_velocity',None),('gripper',True)):
            o,d=self.ready();a=self.begin(o,'nav')['command']
            self.assertEqual(o.command_ack(MeasuredAck(self.ack(d,a,**{field:value}),10.),10.1)['decision'],'not_ready')
        o,d=self.ready();a=self.begin(o,'nav')['command'];bad=self.ack(d,a);bad.pop('mode')
        self.assertEqual(o.command_ack(MeasuredAck(bad,10.),10.1)['decision'],'not_ready')

    def test_idle_boot_loss_revokes_before_next_intent(self):
        o,d=self.ready();d={**d,'boot_id':'other','status_seq':2,'generated_t':100.2}
        self.assertEqual(o.owner_ack(MeasuredAck(d,10.1),10.2)['decision'],'not_ready')
        self.assertEqual(self.begin(o,'nav',now=10.2)['decision'],'reject')

    def test_idle_lease_stale_or_replay_cannot_refresh(self):
        o,d=self.ready();self.assertEqual(o.owner_ack(MeasuredAck(d,10.4),10.4)['decision'],'ignore')
        self.assertEqual(self.begin(o,'nav',now=10.6)['decision'],'not_ready')

    def test_fresh_idle_status_keeps_logical_lease_only(self):
        o,d=self.ready();d={**d,'status_seq':2,'generated_t':100.2}
        r=o.owner_ack(MeasuredAck(d,10.4),10.4)
        self.assertEqual(r['decision'],'candidate');self.assertFalse(r['actual_publish_allowed'])
        self.assertEqual(self.begin(o,'nav',now=10.6)['decision'],'candidate')

    def test_owner_status_during_motion_does_not_fake_completion(self):
        o,d=self.ready('capture_B');a=self.begin(o,'transition')['command']
        d={**d,'kind':'busy','mode':'transition','active_command':a['command_id'],
           'status_seq':2,'generated_t':100.15,'measured_velocity':[.1,0,0,0]}
        self.assertEqual(o.observe_status(MeasuredAck(d,10.15),10.2)['decision'],'candidate')
        self.assertIsNotNone(o.active)
        self.assertEqual(o.state,'waiting_for_command_ack')

    def test_terminal_arrived_and_stopped_require_no_active_command(self):
        for kind in ('arrived','stopped'):
            for active in (None,'self','foreign'):
                o,d=self.ready();a=self.begin(o,'nav')['command']
                if kind=='stopped':o.cancel()
                value=a['command_id'] if active=='self' else 'another_command' if active=='foreign' else None
                r=o.command_ack(MeasuredAck(self.ack(d,a,kind=kind,active_command=value),10.),10.1)
                self.assertEqual(r['decision'],'candidate' if active is None else 'not_ready')
                if active is not None:
                    self.assertIsNotNone(o.active)
                    self.assertEqual(self.begin(o,'nav')['decision'],'reject')

    def refresh_near_limit(self,source=.49,grip=.49):
        o,d=self.ready();d={**d,'status_seq':2,'generated_t':100.1,'source_age_s':source,'grip_age_s':grip}
        self.assertEqual(o.owner_ack(MeasuredAck(d,10.1),10.1)['decision'],'candidate')
        return o,d

    def test_source_and_gripper_age_continue_after_receive(self):
        for source,grip in ((.49,.01),(.01,.49),(.49,.49)):
            o,d=self.refresh_near_limit(source,grip)
            self.assertEqual(self.begin(o,'nav',now=10.3)['decision'],'not_ready')

    def test_expired_before_parser_is_rejected(self):
        o,d=self.ready();d={**d,'status_seq':2,'generated_t':100.1,'source_age_s':.49}
        self.assertEqual(o.owner_ack(MeasuredAck(d,10.1),10.2)['decision'],'not_ready')

    def test_exact_measurement_deadline_and_just_after(self):
        for delta,expected in ((0.,'candidate'),(.00001,'not_ready')):
            o,d=self.refresh_near_limit(.25,.1)
            self.assertEqual(self.begin(o,'nav',now=o.source_deadline+delta)['decision'],expected)

    def test_replay_cannot_extend_measurement_deadline(self):
        o,d=self.refresh_near_limit()
        deadline=o.source_deadline
        self.assertEqual(o.owner_ack(MeasuredAck(d,10.105),10.105)['decision'],'ignore')
        self.assertEqual(o.source_deadline,deadline)
        self.assertEqual(self.begin(o,'nav',now=10.2)['decision'],'not_ready')

    def test_completed_command_preserves_remaining_measurement_life(self):
        o,d=self.ready();a=self.begin(o,'nav')['command']
        r=o.command_ack(MeasuredAck(self.ack(d,a,source_age_s=.49,grip_age_s=.49),10.1),10.1)
        self.assertEqual(r['decision'],'candidate')
        self.assertEqual(self.begin(o,'nav',now=10.3)['decision'],'not_ready')


if __name__=='__main__':unittest.main()
