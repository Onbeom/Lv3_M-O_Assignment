"""Pure mock protocol model. No SDK, ROS, serial or hardware execution interface."""
from copy import deepcopy

PROOFS=('support_and_cables_confirmed','firmware_goal_pipeline_reviewed','mode_hold_compatible_reviewed','loss_and_stop_behavior_reviewed')
ACKS={'arm_mailbox','gripper_mailbox','arm_commit','gripper_commit'}

class HoldMock:
    hardware_execution_allowed=False
    def __init__(self,proofs,boot_id):
        self.proofs=deepcopy(proofs);self.boot=boot_id;self.state='NEW';self.acks=set();self.target=None;self.grip=None;self.on_may_have_happened=False;self.trace=[]
    def fail(self,reason):
        self.state='UNKNOWN_REQUIRES_REVIEWED_STOP' if self.on_may_have_happened else 'ABORTED_WITHOUT_ON'
        self.trace.append(('MODEL_FAULT',reason));raise ValueError(reason)
    def fresh(self,age):
        if type(age) not in (int,float) or not 0<=age<=.2:self.fail('measurement stale or invalid')
    def exact_feedback(self,arm,grip):
        if not isinstance(arm,list) or len(arm)!=4 or any(type(t) is not int for t in arm) or type(grip) is not int:self.fail('integer tick feedback required')
    def prepare(self,samples,boot_id,age):
        if self.state!='NEW':self.fail('no prepare retry')
        if any(self.proofs.get(k) is not True for k in PROOFS):self.fail('unverified source/mode/support/stop behavior')
        if not isinstance(self.boot,str) or not self.boot or boot_id!=self.boot:self.fail('boot identity mismatch')
        self.fresh(age)
        if not isinstance(samples,list) or len(samples)!=3:self.fail('exactly three samples required')
        values=[]
        for row in samples:
            if any(type(row.get(k)) is not int or row[k]!=0 for k in ('wheel_torque','arm_torque')):self.fail('both torque flags must be OFF')
            ticks=row.get('joint_ticks');grip=row.get('gripper_tick')
            if not isinstance(ticks,list) or len(ticks)!=4 or any(type(t) is not int or not 33<=t<=4063 for t in ticks):self.fail('invalid raw joint ticks')
            if type(grip) is not int or not 33<=grip<=4063:self.fail('invalid raw gripper tick')
            values.append(ticks+[grip])
        if any(max(v[i] for v in values)-min(v[i] for v in values)>3 for i in range(5)):self.fail('supported pose not stationary')
        self.target=values[-1][:4];self.grip=values[-1][4];self.state='WAIT_ACKS'
        self.trace.append(('WOULD_STAGE_IDENTICAL_MEASURED_TICKS',tuple(self.target),self.grip))
        self.trace.append(('WOULD_COMMIT_ARM_AND_GRIPPER',))
        return deepcopy(self.trace)
    def acknowledge(self,name,okay):
        if self.state!='WAIT_ACKS' or name not in ACKS or okay is not True:self.fail('missing/uncertain staging acknowledgment')
        self.acks.add(name)
    def confirm_goal_pipeline(self,arm,grip,commit_semantics_verified,age):
        if self.state!='WAIT_ACKS' or self.acks!=ACKS:self.fail('not all goal stages acknowledged')
        self.fresh(age)
        self.exact_feedback(arm,grip)
        if commit_semantics_verified is not True or arm!=self.target or grip!=self.grip:self.fail('goal synchronization unproven; mailbox alone is insufficient')
        self.state='READY_FOR_ON_PREVIEW'
    def preview_arm_enable(self,latest_arm,latest_grip,age):
        if self.state!='READY_FOR_ON_PREVIEW':self.fail('enable before confirmed goal pipeline')
        self.fresh(age)
        self.exact_feedback(latest_arm,latest_grip)
        if latest_arm!=self.target or latest_grip!=self.grip:self.fail('pose changed after staging')
        self.on_may_have_happened=True;self.state='WAIT_ON_ACK';self.trace.append(('WOULD_ENABLE_ARM_ONLY',))
        return self.trace[-1]
    def acknowledge_arm_enable(self,okay):
        if self.state!='WAIT_ON_ACK' or okay is not True:self.fail('ON state uncertain')
        self.state='MONITOR_PREVIEW'
    def observe(self,arm,grip,wheel_torque,arm_torque,age):
        if self.state!='MONITOR_PREVIEW':self.fail('out of order observation')
        self.fresh(age)
        if type(wheel_torque) is not int or type(arm_torque) is not int or wheel_torque!=0 or arm_torque!=1:self.fail('unexpected torque state')
        if not isinstance(arm,list) or len(arm)!=4 or any(type(t) is not int for t in arm) or type(grip) is not int:self.fail('invalid feedback')
        if any(abs(a-b)>3 for a,b in zip(arm,self.target)) or abs(grip-self.grip)>3:self.fail('unexpected movement')
    def close(self):
        self.state='UNKNOWN_REQUIRES_REVIEWED_STOP' if self.on_may_have_happened else 'ABORTED_WITHOUT_ON'
        self.trace.append(('MODEL_CLOSED_NO_OFF_CLAIM',))

def existing_observation_plan(snapshot):
    # Real observation cannot turn fictional test evidence into hardware approval.
    return dict(status='offline_design_blocked_for_hardware',hardware_execution_allowed=False,source_boot=snapshot['boot_id'],measured_ticks=snapshot['read']['samples'][-1]['joint_ticks'],measured_gripper_tick=snapshot['read']['samples'][-1]['gripper_tick'],known_support_user_confirmed=True,missing=['Installed firmware identity and correspondence to goal/trigger source','Actual joint/gripper operating modes and goal commit semantics','Communication-loss and emergency torque-off/support behavior','Fresh separately authorized measurement and physical-step review'],note='The model contains symbolic WOULD events only; it cannot send packets or authorize torque.')
