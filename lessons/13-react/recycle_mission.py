"""Pure mission contract prototype. Emits abstract intents, never ROS/motor commands.

All approval flags default to false; test fixtures must opt in explicitly.
Operational perception, arm calibration, route observation and release sensors remain prerequisites.
"""
from recycle_geometry import classification_gate
import uuid
import time

class RecycleMission:
    def __init__(self,ledger,bin_indices,required=('can','pet','pack'),fixture_execution_approved=False,clock=time.monotonic,timeouts=None):
        if not set(required)<= {'can','pet','pack'} or len(set(required))!=len(required):raise ValueError('invalid required classes')
        self.ledger=ledger;self.bins=bin_indices;self.required=set(required);self.done=set()
        self.state='idle';self.approved=fixture_execution_approved is True;self.sequence=0;self.command_id=None;self.mission_id=uuid.uuid4().hex
        self.clock=clock;self.deadline=None
        self.timeouts={'observe':30.,'approach':60.,'plan_pick':10.,'pick':20.,'follow_locked_path':120.,'plan_place':10.,'place':20.,'stop':5.}
        if timeouts:self.timeouts.update(timeouts)
        import math
        if not all(math.isfinite(v) and v>0 for v in self.timeouts.values()):raise ValueError('positive deadlines required')
        self.label=None;self.held=False;self.load_unknown=False;self.cancel_id=None

    def intent(self,kind,**fields):
        self.deadline=self.clock()+self.timeouts.get(kind,5.)
        self.sequence+=1;self.command_id=f'mission:{self.mission_id}:{self.sequence}'
        return dict(kind=kind,command_id=self.command_id,**fields)

    def block(self,reason):
        self.state='blocked'
        return self.intent('stop',reason=reason,held=self.held,load_unknown=self.load_unknown)

    def handle(self,event):
        if not isinstance(event,dict):return self.block('malformed_event')
        kind=event.get('kind')
        if kind!='stop' and self.deadline is not None and self.clock()>=self.deadline:
            return self.block('timeout_'+self.state)
        if kind=='tick':
            if self.deadline is not None and self.clock()>=self.deadline:
                return self.block('timeout_'+self.state)
            if self.state in ('approaching','picking','placing') and not self.ledger.current_pose_fresh():return self.block('pose_sensor_timeout_'+self.state)
            if self.state=='carrying' and not self.ledger.route_valid():return self.block('carry_evidence_invalidated')
            return dict(kind='hold',reason='watchdog_ok')
        if kind=='stop':
            self.state='cancelling';r=self.intent('stop');self.cancel_id=r['command_id'];return r
        if self.state=='cancelling':
            if kind=='idle_ack' and event.get('command_id')==self.cancel_id and event.get('actual_idle') is True:
                self.deadline=None
                self.state='blocked' if self.held or self.load_unknown else 'idle';self.cancel_id=None
                return dict(kind='cancel_complete',held=self.held,load_unknown=self.load_unknown)
            return dict(kind='hold',reason='waiting_actual_idle_ack')
        if kind=='start' and self.state=='idle':
            if not self.approved:return self.block('fixture_execution_not_approved')
            self.state='searching';return self.intent('observe',remaining=sorted(self.required-self.done))
        if event.get('command_id')!=self.command_id:return dict(kind='ignored',reason='stale_step_id')
        if kind=='failure':return self.block('executor_failure')
        if kind=='pose_observation' and self.state in ('approaching','pick_planning','picking','carrying','place_planning','placing'):
            try:
                if self.ledger.locked is not None:
                    self.ledger.record_loaded_pose(event.get('xy'),self.ledger.revision,event.get('actual_observation',False),event.get('stamp'))
                else:
                    self.ledger.record_traversed_pose(event.get('xy'),self.ledger.revision,event.get('actual_observation',False),event.get('stamp'))
            except (TypeError,ValueError):return self.block('invalid_pose_observation')
            return dict(kind='pose_observation_accepted')
        if self.state=='searching' and kind=='candidate':
            gate=classification_gate(event.get('label'),event.get('quality',float('nan')),
                event.get('model_approved',False),event.get('calibration_approved',False),event.get('threshold'))
            if gate['decision']!='accept':return dict(kind='hold',reason=gate['reason'])
            label=event['label']
            if label in self.done or label not in self.required:return dict(kind='hold',reason='class_not_needed')
            if label not in self.bins or event.get('bin_observed') is not True:return dict(kind='hold',reason='bin_not_verified_before_pick')
            if event.get('geometry_valid') is not True:return dict(kind='hold',reason='unverified_depth_geometry')
            self.label=label;self.state='approaching';return self.intent('approach',candidate_id=event.get('candidate_id'))
        if self.state=='approaching' and kind=='approached':
            if not all(event.get(k) is True for k in ('base_stopped','within_grasp_range','arm_profile_verified')):
                return self.block('approach_or_arm_preconditions')
            self.state='pick_planning';return self.intent('plan_pick',label=self.label)
        if self.state=='pick_planning' and kind=='pick_plan':
            if not all(event.get(k) is True for k in ('joint_limits_checked','collision_checked','loaded_envelope_verified')):
                return self.block('unverified_pick_plan')
            try:
                route=self.ledger.lock_return(event.get('pickup_xy'),event.get('loaded_radius'),self.ledger.revision,
                    True,self.bins[self.label])
            except (TypeError,ValueError):return self.block('invalid_return_plan')
            if not route['allowed']:return self.block('no_verified_return_before_pick')
            self.state='picking';self.load_unknown=True;return self.intent('pick',label=self.label)
        if self.state=='picking' and kind=='picked':
            if event.get('held_confirmed') is not True:return self.block('grasp_unconfirmed')
            self.held=True;self.load_unknown=False
            if not self.ledger.route_valid():return self.block('return_route_invalidated_before_motion')
            self.state='carrying'
            return self.intent('follow_locked_path',path=[p.tolist() for p in self.ledger.locked['path']])
        if self.state=='carrying' and kind=='segment_request':
            try:
                valid=self.ledger.route_valid() and self.ledger.segment_from_current(event.get('a'),event.get('b'))
            except (TypeError,ValueError):valid=False
            if not valid:return self.block('carry_segment_not_authorized')
            return dict(kind='segment_authorized',command_id=self.command_id,a=event['a'],b=event['b'])
        if self.state=='carrying' and kind=='carry_pose':
            try:self.ledger.record_loaded_pose(event.get('xy'),self.ledger.revision,event.get('actual_observation',False),event.get('stamp'))
            except (TypeError,ValueError):return self.block('carry_pose_or_corridor_violation')
            return dict(kind='carry_observation_accepted')
        if self.state=='carrying' and kind=='carry_arrived':
            if event.get('base_stopped') is not True or not self.ledger.at_return_goal():return self.block('unverified_bin_arrival')
            self.state='place_planning';return self.intent('plan_place',label=self.label)
        if self.state=='place_planning' and kind=='place_plan':
            if not all(event.get(k) is True for k in ('joint_limits_checked','collision_checked','bin_pose_verified')):
                return self.block('unverified_place_plan')
            self.state='placing';return self.intent('place',label=self.label)
        if self.state=='placing' and kind=='released':
            try:self.ledger.finish_carry(self.ledger.revision,event.get('release_confirmed',False))
            except ValueError:return self.block('release_unconfirmed')
            self.held=False;self.load_unknown=False;self.done.add(self.label);self.label=None
            if self.done==self.required:self.state='done';self.deadline=None;return dict(kind='mission_complete',classes=sorted(self.done))
            self.state='searching';return self.intent('observe',remaining=sorted(self.required-self.done))
        return dict(kind='ignored',reason='unexpected_event_for_state')
