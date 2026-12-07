import unittest
from verified_carry import VerifiedCarry
from recycle_mission import RecycleMission

class MissionTests(unittest.TestCase):
    def fixture(self,required=('can','pet','pack')):
        l=VerifiedCarry('map',clock=lambda:4.)
        for i in range(13):l.record_traversed_pose([i*.1,0],'map',True,stamp=4.)
        l.camera_clear({(x,y) for x in range(-20,60) for y in range(-20,20)},1,'map',True,True)
        m=RecycleMission(l,{'can':0,'pet':4,'pack':8},required,True,clock=lambda:4.);m.handle({'kind':'start'})
        return m,l
    def event(self,m,kind,**fields):return m.handle(dict(kind=kind,command_id=m.command_id,**fields))
    def candidate(self,m,label='can',**extra):
        d=dict(label=label,quality=.99,threshold=.9,model_approved=True,calibration_approved=True,
               geometry_valid=True,bin_observed=True,candidate_id='c1');d.update(extra)
        return self.event(m,'candidate',**d)
    def advance_to_carry(self,m,l,label):
        self.assertEqual(self.candidate(m,label)['kind'],'approach')
        self.assertEqual(self.event(m,'approached',base_stopped=True,within_grasp_range=True,arm_profile_verified=True)['kind'],'plan_pick')
        self.assertEqual(self.event(m,'pick_plan',joint_limits_checked=True,collision_checked=True,
            loaded_envelope_verified=True,pickup_xy=l.history[-1].tolist(),loaded_radius=.3)['kind'],'pick')
        self.assertEqual(self.event(m,'picked',held_confirmed=True)['kind'],'follow_locked_path')
    def test_three_objects_full_abstract_mission(self):
        m,l=self.fixture()
        for label in ('can','pet','pack'):
            if label!='can':
                # Actual unloaded search/approach trace, not just a requested goal.
                start=l.history[-1][0]
                while start<1.2-.001:start=round(start+.1,8);l.record_traversed_pose([start,0],'map',True,stamp=4.)
            self.advance_to_carry(m,l,label)
            for xy in l.locked['path'][1:]:self.assertEqual(self.event(m,'carry_pose',xy=xy.tolist(),actual_observation=True,stamp=4.)['kind'],'carry_observation_accepted')
            self.assertEqual(self.event(m,'carry_arrived',base_stopped=True)['kind'],'plan_place')
            self.assertEqual(self.event(m,'place_plan',joint_limits_checked=True,collision_checked=True,bin_pose_verified=True)['kind'],'place')
            result=self.event(m,'released',release_confirmed=True)
        self.assertEqual(result['kind'],'mission_complete');self.assertEqual(m.done,{'can','pet','pack'});self.assertFalse(m.held)
    def test_unapproved_model_unknown_bin_and_stale_event_hold(self):
        m,l=self.fixture();self.assertEqual(self.candidate(m,model_approved=False)['kind'],'hold')
        self.assertEqual(self.candidate(m,bin_observed=False)['reason'],'bin_not_verified_before_pick')
        self.assertEqual(m.handle(dict(kind='candidate',command_id='old'))['kind'],'ignored')
        self.assertEqual(m.state,'searching')
        other=RecycleMission(l,{});self.assertEqual(other.handle({'kind':'start'})['kind'],'stop')
    def test_stop_requires_latest_actual_idle_ack_and_does_not_release_load(self):
        m,l=self.fixture();self.advance_to_carry(m,l,'can')
        first=m.handle({'kind':'stop'});latest=m.handle({'kind':'stop'})
        self.assertEqual(m.handle(dict(kind='idle_ack',command_id=first['command_id'],actual_idle=True))['kind'],'hold')
        self.assertEqual(m.handle({'kind':'start'})['kind'],'hold')
        self.assertEqual(m.handle(dict(kind='idle_ack',command_id=latest['command_id'],actual_idle=True))['kind'],'cancel_complete')
        self.assertTrue(m.held);self.assertEqual(m.state,'blocked')
    def test_missing_route_unconfirmed_grasp_and_carry_shortcut_stop(self):
        m,l=self.fixture();l.clear.clear();self.candidate(m)
        self.event(m,'approached',base_stopped=True,within_grasp_range=True,arm_profile_verified=True)
        self.assertEqual(self.event(m,'pick_plan',joint_limits_checked=True,collision_checked=True,loaded_envelope_verified=True,
            pickup_xy=[1.2,0],loaded_radius=.3)['kind'],'stop')
        m,l=self.fixture();self.advance_to_carry(m,l,'can')
        self.assertEqual(self.event(m,'carry_pose',xy=[0,0],actual_observation=True,stamp=4.)['kind'],'stop')
        self.assertTrue(m.held)
    def test_stop_during_grasp_keeps_unknown_load_blocked(self):
        m,l=self.fixture();self.candidate(m)
        self.event(m,'approached',base_stopped=True,within_grasp_range=True,arm_profile_verified=True)
        self.event(m,'pick_plan',joint_limits_checked=True,collision_checked=True,loaded_envelope_verified=True,
                   pickup_xy=[1.2,0],loaded_radius=.3)
        self.assertTrue(m.load_unknown)
        cancel=m.handle({'kind':'stop'})
        m.handle(dict(kind='idle_ack',command_id=cancel['command_id'],actual_idle=True))
        self.assertEqual(m.state,'blocked');self.assertTrue(m.load_unknown)
    def test_unconfirmed_release_does_not_clear_load_or_route(self):
        m,l=self.fixture();self.advance_to_carry(m,l,'can')
        for xy in l.locked['path'][1:]:self.event(m,'carry_pose',xy=xy.tolist(),actual_observation=True,stamp=4.)
        self.event(m,'carry_arrived',base_stopped=True)
        self.event(m,'place_plan',joint_limits_checked=True,collision_checked=True,bin_pose_verified=True)
        self.assertEqual(self.event(m,'released',release_confirmed=False)['kind'],'stop')
        self.assertTrue(m.held);self.assertIsNotNone(l.locked);self.assertEqual(m.done,set())
    def test_arrival_release_and_independent_command_identity(self):
        m,l=self.fixture();self.advance_to_carry(m,l,'can')
        self.assertEqual(self.event(m,'carry_arrived',base_stopped=True)['kind'],'stop')
        m2,l2=self.fixture();self.assertNotEqual(m.mission_id,m2.mission_id)
        self.assertEqual(m2.handle(None)['kind'],'stop')

    def test_obstacle_after_pick_plan_stops_before_follow(self):
        m,l=self.fixture();self.candidate(m)
        self.event(m,'approached',base_stopped=True,within_grasp_range=True,arm_profile_verified=True)
        self.event(m,'pick_plan',joint_limits_checked=True,collision_checked=True,loaded_envelope_verified=True,pickup_xy=[1.2,0],loaded_radius=.3)
        l.invalidate(list(l.clear),4.,'map')
        self.assertEqual(self.event(m,'picked',held_confirmed=True)['kind'],'stop')
        self.assertTrue(m.held)
    def test_each_segment_and_watchdog_recheck_route(self):
        m,l=self.fixture();self.advance_to_carry(m,l,'can')
        self.assertEqual(self.event(m,'segment_request',a=[1.2,0],b=[1.1,0])['kind'],'segment_authorized')
        l.invalidate(list(l.clear),4.,'map')
        self.assertEqual(self.event(m,'segment_request',a=[1.2,0],b=[1.1,0])['kind'],'stop')
        m,l=self.fixture();self.advance_to_carry(m,l,'can');l.invalidate(list(l.clear),4.,'map')
        self.assertEqual(m.handle({'kind':'tick'})['kind'],'stop');self.assertTrue(m.held)
    def test_stage_deadlines_preserve_load_and_cancel_wait(self):
        for target in ('approaching','picking','carrying','placing','cancelling'):
            m,l=self.fixture();m.clock=lambda:4.;m.deadline=100.
            if target=='approaching':self.candidate(m)
            else:
                self.advance_to_carry(m,l,'can')
                if target=='picking':m.state='picking';m.held=False;m.load_unknown=True
                if target=='placing':m.state='placing'
                if target=='cancelling':m.handle({'kind':'stop'})
            m.clock=lambda:1000.
            result=m.handle({'kind':'tick'})
            self.assertEqual(result['kind'],'stop');self.assertEqual(m.state,'blocked')
            if target!='approaching':self.assertTrue(m.held or m.load_unknown)

    def test_long_grasp_and_place_with_fresh_stationary_observations(self):
        now=[4.];m,l=self.fixture(required=('can',));m.clock=l.clock=lambda:now[0]
        self.candidate(m);self.event(m,'approached',base_stopped=True,within_grasp_range=True,arm_profile_verified=True)
        self.event(m,'pick_plan',joint_limits_checked=True,collision_checked=True,loaded_envelope_verified=True,pickup_xy=[1.2,0],loaded_radius=.3)
        now[0]=6.
        self.assertEqual(self.event(m,'pose_observation',xy=[1.2,0],actual_observation=True,stamp=6.)['kind'],'pose_observation_accepted')
        self.assertEqual(self.event(m,'picked',held_confirmed=True)['kind'],'follow_locked_path')
        for xy in l.locked['path'][1:]:self.event(m,'carry_pose',xy=xy.tolist(),actual_observation=True,stamp=6.)
        self.event(m,'carry_arrived',base_stopped=True)
        self.event(m,'place_plan',joint_limits_checked=True,collision_checked=True,bin_pose_verified=True)
        now[0]=8.
        self.assertEqual(self.event(m,'pose_observation',xy=[0,0],actual_observation=True,stamp=8.)['kind'],'pose_observation_accepted')
        self.assertEqual(self.event(m,'released',release_confirmed=True)['kind'],'mission_complete')
    def test_observation_gap_blocks_motion_but_allows_stationary_recovery(self):
        now=[4.];m,l=self.fixture();m.clock=l.clock=lambda:now[0];self.advance_to_carry(m,l,'can')
        now[0]=5.
        self.assertFalse(l.segment_from_current([1.2,0],[1.1,0]))
        l.record_loaded_pose([1.2,0],'map',True,stamp=5.)
        self.assertTrue(l.segment_from_current([1.2,0],[1.1,0]))
        now[0]=6.
        with self.assertRaises(ValueError):l.record_loaded_pose([1.1,0],'map',True,stamp=6.)

    def test_sensor_watchdog_during_approach_pick_and_place(self):
        for state in ('approaching','picking','placing'):
            m,l=self.fixture();now=[4.];m.clock=l.clock=lambda:now[0]
            if state=='approaching':self.candidate(m)
            else:
                self.advance_to_carry(m,l,'can')
                if state=='picking':m.state='picking';m.held=False;m.load_unknown=True
                else:m.state='placing'
            now[0]=4.6
            result=m.handle({'kind':'tick'})
            self.assertEqual(result['kind'],'stop');self.assertTrue(result['reason'].startswith('pose_sensor_timeout'))
            if state!='approaching':self.assertTrue(m.held or m.load_unknown)
    def test_approach_observations_keep_sensor_watchdog_alive(self):
        m,l=self.fixture();now=[4.];m.clock=l.clock=lambda:now[0];self.candidate(m)
        for _ in range(10):
            now[0]+=.2
            self.assertEqual(self.event(m,'pose_observation',xy=[1.2,0],actual_observation=True,stamp=now[0])['kind'],'pose_observation_accepted')
            self.assertEqual(m.handle({'kind':'tick'})['reason'],'watchdog_ok')

    def test_fixture_permission_string_is_not_approval(self):
        m,l=self.fixture();other=RecycleMission(l,{},fixture_execution_approved='false')
        self.assertEqual(other.handle({'kind':'start'})['reason'],'fixture_execution_not_approved')

    def test_malformed_carry_timestamp_stops_and_preserves_load(self):
        m,l=self.fixture();self.advance_to_carry(m,l,'can')
        result=self.event(m,'carry_pose',xy=[1.2,0],actual_observation=True,stamp='bad')
        self.assertEqual(result['kind'],'stop');self.assertTrue(m.held)

if __name__=='__main__':unittest.main()
