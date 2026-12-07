"""Explicit fixture-only executor for mission contracts. No ROS/network/hardware APIs."""
import numpy as np
from recycle_mission import RecycleMission
from verified_carry import VerifiedCarry

class MockIO:
    def __init__(self):
        self.now=0.;self.events=[];self.stopped=False
        self.ledger=VerifiedCarry('fixture',clock=lambda:self.now)
        for i in range(13):self.ledger.record_traversed_pose([i*.1,0],'fixture',True,stamp=self.now)
        self.ledger.camera_clear({(x,y) for x in range(-20,60) for y in range(-20,20)},self.now,'fixture',True,True)
        self.mission=RecycleMission(self.ledger,{'can':0,'pet':4,'pack':8},fixture_execution_approved=True,clock=lambda:self.now)
        self.last=self.mission.handle({'kind':'start'})
    def send(self,kind,**fields):
        if self.stopped:return self.last
        result=self.mission.handle(dict(kind=kind,command_id=self.mission.command_id,**fields))
        self.events.append(dict(t=self.now,event=kind,result=result['kind'],reason=result.get('reason')))
        if result['kind']=='stop':self.stopped=True
        self.last=result;return result
    def stationary_arm_wait(self,duration):
        # Explicit simulated localization sensor; never a real arm/controller ACK.
        for _ in range(round(duration/.1)):
            self.now+=.1
            xy=self.ledger.locked['actual_trace'][-1] if self.ledger.locked else self.ledger.history[-1]
            self.send('pose_observation',xy=xy.tolist(),actual_observation=True,stamp=self.now)
            if self.stopped:return
            self.send('tick')
    def collect_fixture(self,label,invalidate_before_segment=False):
        if self.stopped:raise RuntimeError('fixture is stopped')
        # Simulated unloaded search trajectory to the common pickup location.
        pos=self.ledger.history[-1].copy()
        while pos[0]<1.2-.001:
            self.now+=.1;pos[0]=min(1.2,pos[0]+.1)
            self.ledger.record_traversed_pose(pos,'fixture',True,stamp=self.now)
        self.send('candidate',label=label,quality=.99,threshold=.9,model_approved=True,calibration_approved=True,
                  geometry_valid=True,bin_observed=True,candidate_id='fixture:'+label)
        self.send('approached',base_stopped=True,within_grasp_range=True,arm_profile_verified=True)
        self.send('pick_plan',joint_limits_checked=True,collision_checked=True,loaded_envelope_verified=True,pickup_xy=pos.tolist(),loaded_radius=.3)
        self.stationary_arm_wait(2.)
        if self.stopped:return self.last
        self.send('picked',held_confirmed=True)
        if self.stopped:return self.last
        for index,xy in enumerate(self.ledger.locked['path'][1:]):
            if invalidate_before_segment and index==0:self.ledger.invalidate(list(self.ledger.clear),self.now,'fixture')
            current=self.ledger.locked['actual_trace'][-1].tolist()
            result=self.send('segment_request',a=current,b=xy.tolist())
            if result['kind']!='segment_authorized':return result
            # Only an authorized segment is applied by this fixture executor.
            self.now+=.1;self.send('carry_pose',xy=xy.tolist(),actual_observation=True,stamp=self.now)
            if self.stopped:return self.last
        self.send('carry_arrived',base_stopped=True)
        self.send('place_plan',joint_limits_checked=True,collision_checked=True,bin_pose_verified=True)
        self.stationary_arm_wait(2.)
        if self.stopped:return self.last
        return self.send('released',release_confirmed=True)
