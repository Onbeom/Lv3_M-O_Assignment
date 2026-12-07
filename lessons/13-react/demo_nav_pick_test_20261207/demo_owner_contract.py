"""Pure TEST owner/ACK state machine. No ROS, serial, publishers or physical execution permission.

MeasuredAck is a transport CLAIM: a future adapter must verify its actual publisher/boot/time mapping.
A dataclass alone never authenticates hardware. Simulation ACKs are deliberately a different type.
"""
from dataclasses import dataclass,asdict
import hashlib
import json
import math
from types import MappingProxyType
import uuid


@dataclass(frozen=True)
class SimAck:
    payload: dict


@dataclass(frozen=True)
class MeasuredAck:
    payload: dict
    received_t: float


@dataclass(frozen=True)
class HumanHandoff:
    boot_id: str
    owner_id: str
    session_id: str
    generation: int


def number(x):return type(x) in (float,int) and math.isfinite(x)


def raw_vector(x):
    if (not isinstance(x,(tuple,list)) or len(x)!=4
            or any(not number(v) or abs(v)>math.pi-.05 for v in x)):
        raise ValueError('four_finite_raw_motor_values_required_not_hardlimit_certification')
    return [float(v) for v in x]


def sha256_text(x):return type(x) is str and len(x)==64 and all(c in '0123456789abcdef' for c in x)


@dataclass(frozen=True)
class PlanDescriptor:
    kind: str
    start_mode: str
    end_mode: str
    start_raw: tuple
    end_raw: tuple
    profile_sha: str
    offset_sha: str
    path_sha: str

    def __post_init__(self):
        if type(self.start_raw) is not tuple or type(self.end_raw) is not tuple:
            raise ValueError('immutable_plan_endpoints_required')
        raw_vector(self.start_raw);raw_vector(self.end_raw)
        if not all(sha256_text(x) for x in (self.profile_sha,self.offset_sha,self.path_sha)):
            raise ValueError('canonical_sha256_required')
        if self.kind not in ('transition','nav','pick'):raise ValueError('invalid_plan_kind')

    @property
    def plan_sha(self):
        return hashlib.sha256(json.dumps(asdict(self),sort_keys=True,separators=(',',':')).encode()).hexdigest()


class DemoOwner:
    """Only intent candidates are returned. In particular current capture ownership is never stolen."""
    def __init__(self,profile_sha,offset_sha,poses=None,plans=()):
        if not sha256_text(profile_sha) or not sha256_text(offset_sha):raise ValueError('canonical_rig_hashes_required')
        self.profile_sha,self.offset_sha=profile_sha,offset_sha
        self.state='waiting_for_human_handoff';self.handoff=None;self._active=None
        self.last_seq=-1;self.mode=None;self.load='unknown';self.reason='no_handoff'
        self.hold_raw=None
        self.owner_received_t=None;self.owner_generated_t=None
        self.source_deadline=self.gripper_deadline=None
        self.poses=MappingProxyType({k:tuple(raw_vector(v)) for k,v in (poses or {}).items()})
        registry={}
        for p in plans:
            if (type(p) is not PlanDescriptor or p.profile_sha!=profile_sha or p.offset_sha!=offset_sha
                    or self.poses.get(p.start_mode)!=p.start_raw):raise ValueError('plan_rig_or_start_contract_mismatch')
            if p.kind=='pick':
                if p.start_mode!='R6_pick' or p.end_mode!='hold_after_pick':raise ValueError('invalid_pick_plan_contract')
            elif self.poses.get(p.end_mode)!=p.end_raw:raise ValueError('plan_end_contract_mismatch')
            if p.kind=='nav' and (p.start_mode!='drive_v2' or p.end_mode!='drive_v2' or p.start_raw!=p.end_raw):
                raise ValueError('nav_requires_fixed_drive_pose')
            if p.kind=='transition' and (p.start_mode,p.end_mode) not in (
                    ('capture_B','drive_v2'),('drive_v2','R6_pick'),('R6_pick','drive_v2'),('drive_v2','capture_B')):
                raise ValueError('unregistered_transition_edge')
            registry[p.plan_sha]=p
        self.plans=MappingProxyType(registry)

    @property
    def active(self):return None if self._active is None else MappingProxyType(self._active)

    def pose_matches(self,mode,raw):
        expected=self.poses.get(mode)
        return expected is not None and max(abs(a-b) for a,b in zip(expected,raw))<=.01

    @staticmethod
    def still(d):return max(abs(v) for v in d['measured_velocity'])<=.01

    def result(self,decision,reason,**kw):
        return dict(decision=decision,reason=reason,state=self.state,actual_publish_allowed=False,**kw)

    def human_handoff(self,notice):
        if self.state!='waiting_for_human_handoff' or type(notice) is not HumanHandoff:
            return self.result('reject','fresh_explicit_handoff_required')
        if (not all(isinstance(x,str) and x for x in (notice.boot_id,notice.owner_id,notice.session_id))
                or type(notice.generation) is not int or notice.generation<0):
            return self.result('reject','invalid_handoff_identity')
        self.handoff=notice;self.state='waiting_for_measured_owner_ack'
        return self.result('candidate','await_real_owner_idle_zero_hold_ack')

    def checked(self,ack,now):
        if type(ack) is not MeasuredAck:raise ValueError('simulation_or_untyped_ack_rejected')
        if type(ack.payload) is not dict:raise ValueError('ack_payload_must_be_dict')
        d=dict(ack.payload);h=self.handoff
        if h is None:raise ValueError('no_human_handoff')
        required={'source','boot_id','owner_id','session_id','generation','profile_sha','offset_sha','status_seq',
                  'source_age_s','generated_t','fault','kind','mode','active_command','wheels_zero','arm_hold',
                  'load','joint_state_frame','measured_raw','measured_velocity','gripper','grip_age_s'}
        if not required.issubset(d):raise ValueError('missing_ack_fields')
        if (d['kind'] not in ('idle','owner_status','busy','arrived','stopped')
                or d['mode'] not in ('capture_B','drive_v2','R6_pick','transition','hold_after_pick')
                or type(d['wheels_zero']) is not bool or type(d['arm_hold']) is not bool
                or d['load'] not in ('empty','held','unknown') or type(d['fault']) is not str
                or d['active_command'] is not None and type(d['active_command']) is not str):
            raise ValueError('invalid_ack_state_fields')
        if not number(now) or not number(ack.received_t) or not 0<=now-ack.received_t<=.5:
            raise ValueError('received_ack_stale')
        if any(type(d.get(k)) is not str for k in ('source','boot_id','owner_id','session_id','profile_sha','offset_sha')):
            raise ValueError('ack_identity_fields_must_be_strings')
        if type(d.get('generation')) is not int or d['generation']<0:raise ValueError('invalid_owner_generation')
        if (d.get('source')!='measured_ros' or d.get('boot_id')!=h.boot_id or d.get('owner_id')!=h.owner_id
                or d.get('session_id')!=h.session_id or d.get('generation')!=h.generation):
            raise ValueError('owner_boot_session_generation_mismatch')
        if d.get('profile_sha')!=self.profile_sha or d.get('offset_sha')!=self.offset_sha:
            raise ValueError('profile_or_offsets_changed')
        if (type(d.get('status_seq')) is not int or d['status_seq']<0 or not number(d.get('source_age_s'))
                or not 0<=d['source_age_s']<=.5 or not number(d.get('generated_t'))):
            raise ValueError('missing_measurement_generation_or_source_time')
        if d.get('fault'):raise ValueError('measured_fault')
        if d.get('joint_state_frame')!='raw_motor':raise ValueError('raw_feedback_frame_required')
        d['measured_raw']=raw_vector(d.get('measured_raw'))
        v=d.get('measured_velocity')
        if not isinstance(v,(tuple,list)) or len(v)!=4 or any(not number(x) for x in v):
            raise ValueError('invalid_measured_velocity_vector')
        d['measured_velocity']=tuple(float(x) for x in v)
        if (not number(d.get('gripper')) or not number(d.get('grip_age_s'))
                or not 0<=d['grip_age_s']<=.5):raise ValueError('fresh_gripper_required')
        # Both age fields refer to the PC envelope receive instant, not to parser invocation.
        if now>ack.received_t+.5-d['source_age_s'] or now>ack.received_t+.5-d['grip_age_s']:
            raise ValueError('source_or_gripper_expired_before_validation')
        return d

    def save_freshness(self,ack,d):
        self.owner_received_t=ack.received_t;self.owner_generated_t=d['generated_t']
        self.source_deadline=ack.received_t+.5-d['source_age_s']
        self.gripper_deadline=ack.received_t+.5-d['grip_age_s']

    def owner_ack(self,ack,now):
        if self.state!='waiting_for_measured_owner_ack':return self.observe_status(ack,now)
        try:
            d=self.checked(ack,now)
            if (d.get('kind')!='idle' or d.get('active_command') is not None or d.get('wheels_zero') is not True
                    or d.get('arm_hold') is not True or d.get('load')!='empty'
                    or not self.still(d) or not self.pose_matches(d.get('mode'),d['measured_raw'])):
                raise ValueError('idle_zero_hold_empty_pose_not_confirmed')
            self.last_seq=d['status_seq'];self.mode=d['mode'];self.load=d['load'];self.state='idle'
            self.hold_raw=raw_vector(d['measured_raw'])
            self.save_freshness(ack,d)
            return self.result('candidate','owner_evidence_claims_valid_needs_transport_and_execution_review')
        except ValueError as exc:
            return self.result('not_ready',str(exc))

    def observe_status(self,ack,now):
        if self.state.startswith('locked') or self.handoff is None:return self.result('not_ready','owner_locked_or_missing')
        try:
            d=self.checked(ack,now)
            if d['status_seq']<=self.last_seq:return self.result('ignore','old_status_cannot_refresh_lease')
            if self.owner_generated_t is not None and d['generated_t']<=self.owner_generated_t:
                raise ValueError('source_time_replayed_or_reversed')
            if self.active is not None:
                if d.get('active_command')!=self.active['command_id']:raise ValueError('competing_or_missing_active_owner')
                if self.active['kind']!='pick' and d['load']!='empty':raise ValueError('load_became_unconfirmed_during_motion')
                if self.active['kind'] in ('transition','pick') and d['wheels_zero'] is not True:
                    raise ValueError('base_motion_during_arm_plan')
                if self.active['kind']=='nav' and (not self.pose_matches('drive_v2',d['measured_raw'])
                                                  or not self.still(d) or d['arm_hold'] is not True):
                    raise ValueError('drive_arm_hold_lost')
            elif self.state=='idle':
                if (d.get('active_command') is not None or d.get('mode')!=self.mode
                        or not self.pose_matches(self.mode,d['measured_raw']) or not self.still(d)
                        or d.get('wheels_zero') is not True or d.get('arm_hold') is not True or d.get('load')!='empty'):
                    raise ValueError('idle_pose_load_zero_hold_or_exclusivity_changed')
                self.hold_raw=list(d['measured_raw'])
            self.last_seq=d['status_seq'];self.save_freshness(ack,d)
            return self.result('candidate','fresh_owner_status_claim_only')
        except ValueError as exc:
            self.state='locked_unconfirmed';return self.result('not_ready',str(exc))

    def begin(self,kind,plan_sha,target_mode=None,target_raw=None,now=None):
        if self.state!='idle':return self.result('reject','owner_not_idle_or_previous_command_unconfirmed')
        if not number(now) or self.owner_received_t is None or not 0<=now-self.owner_received_t<=.5:
            self.state='locked_unconfirmed';return self.result('not_ready','fresh_owner_status_required_before_command')
        if self.source_deadline is None or self.gripper_deadline is None or now>min(self.source_deadline,self.gripper_deadline):
            self.state='locked_unconfirmed';return self.result('not_ready','source_or_gripper_measurement_expired')
        if self.load!='empty' or self.mode=='hold_after_pick':return self.result('reject','loaded_or_terminal_hold')
        if kind not in ('transition','nav','pick') or not sha256_text(plan_sha):
            return self.result('reject','invalid_planned_command')
        if kind=='nav' and self.mode!='drive_v2':return self.result('reject','drive_contract_required')
        if kind=='pick' and self.mode!='R6_pick':return self.result('reject','R6_pick_contract_required')
        plan=self.plans.get(plan_sha)
        if plan is None or plan.kind!=kind or plan.start_mode!=self.mode:
            return self.result('reject','registered_plan_for_current_contract_required')
        if not self.pose_matches(plan.start_mode,self.hold_raw):return self.result('not_ready','current_not_at_plan_start')
        if target_mode is not None and target_mode!=plan.end_mode:return self.result('reject','mode_not_bound_to_plan')
        try:raw=raw_vector(plan.end_raw if target_raw is None else target_raw)
        except ValueError as exc:return self.result('reject',str(exc))
        if tuple(raw)!=plan.end_raw:return self.result('reject','target_not_bound_to_registered_plan')
        self._active=dict(command_id=uuid.uuid4().hex,kind=kind,plan_sha=plan_sha,
                          target_mode=plan.end_mode,start_seq=self.last_seq,target_raw=tuple(raw),path_sha=plan.path_sha)
        self.state='waiting_for_command_ack'
        external=dict(self.active);external['target_raw']=list(self.active['target_raw'])
        return self.result('candidate','intent_only_not_a_physical_execution_grant',command=external)

    def cancel(self):
        if self.active is None:return self.result('reject','no_owned_active_command')
        self.state='stop_pending'
        return self.result('candidate','wait_owned_measured_stop',command_id=self.active['command_id'])

    def command_ack(self,ack,now):
        if self.active is None:return self.result('reject','no_active_command')
        try:
            d=self.checked(ack,now);a=self.active
            if type(d.get('command_id')) is not str or not d['command_id'] or not sha256_text(d.get('plan_sha')):
                raise ValueError('missing_or_malformed_command_binding')
            if d.get('command_id')!=a['command_id'] or d.get('plan_sha')!=a['plan_sha']:
                return self.result('ignore','old_or_foreign_command_ack')
            if d['status_seq']<=max(self.last_seq,a['start_seq']):return self.result('ignore','replayed_status')
            # Terminal ACK means worker completely idle. Even our own ID still active is not terminal.
            if d['active_command'] is not None:raise ValueError('terminal_ack_still_has_active_command')
            if self.owner_generated_t is not None and d['generated_t']<=self.owner_generated_t:
                raise ValueError('source_time_replayed_or_reversed')
            if (d.get('measurement_after_command') is not True or not number(d.get('accepted_t'))
                    or d['generated_t']<=d['accepted_t']):raise ValueError('precommand_or_unknown_measurement')
            if d.get('wheels_zero') is not True or d.get('arm_hold') is not True or not self.still(d):
                raise ValueError('zero_and_hold_not_confirmed')
            if self.state=='stop_pending':
                if d.get('kind')!='stopped':raise ValueError('matching_measured_stop_required')
            elif self.state=='waiting_for_command_ack':
                if d.get('kind')!='arrived':raise ValueError('matching_arrival_required')
                if max(abs(q-g) for q,g in zip(d['measured_raw'],a['target_raw']))>.01:
                    raise ValueError('measured_position_not_at_owned_target')
                if d.get('mode')!=a['target_mode']:raise ValueError('arrived_mode_not_bound_to_plan')
            else:raise ValueError('locked_command_cannot_resume')
            if d.get('load') not in ('empty','held','unknown'):raise ValueError('load_missing')
            self.last_seq=d['status_seq'];self.load=d['load']
            self.save_freshness(ack,d)
            self.hold_raw=raw_vector(d['measured_raw'])
            if a['kind']=='pick' or self.load!='empty':
                self.mode='hold_after_pick';self.state='terminal_hold'
            elif self.state=='stop_pending':
                # A stopped transition may be between pose contracts; never assume its destination.
                self.mode=None;self.state='stopped_requires_new_pose_review'
            else:
                self.mode=a['target_mode'] if a['kind']=='transition' else self.mode
                self.state='idle'
            self._active=None
            return self.result('candidate','measurement_claim_checked_no_physical_permission')
        except ValueError as exc:
            self.state='locked_unconfirmed';self.reason=str(exc)
            return self.result('not_ready',str(exc))
