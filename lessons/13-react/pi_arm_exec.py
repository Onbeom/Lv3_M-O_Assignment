#!/usr/bin/env python3
"""R6 arm executor. No startup motion, no fallback poses and no silent clamping.

/arm_task JSON preserves legacy names. Non-stop movement requires motion_enabled
and calibration_confirmed parameters, fresh current raw state, valid saved offsets,
and an in-range raw target. Those flags do not replace physical calibration/path review.
"""
import json
import copy
import math
import os
import tempfile
import time

import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from std_msgs.msg import String
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory,JointTrajectoryPoint
from orbit_capture_contract import load_contract
from orbit_protocol import Lease
from arm_frames import PROFILE,logical,motor,raw_safe,raw_limits,MOTOR_LIMITS
from arm_ik import LIM_R6
from arm_r6_safety import vector,scalar,within,profile,target,RESERVED

ARM_J=['joint1','joint2','joint3','joint4'];GRIP_J='gripper_left_joint'
LIM=LIM_R6
POSES={} # No unverified built-in home/ready/reach values.
POSES_FILE=os.path.expanduser('~/arm_poses.json')
GRIP={'open':.010,'close':-.010}
PARAMS={'smooth':True,'profile_vel':.9,'profile_acc':3.,'max_vel':.6,'min_dur':1.,
        'orbit_profile_file':'','orbit_profile_sha256':'','auto_home':False,'startup_dur':5.,'motion_enabled':False,'calibration_confirmed':False}


def load_poses():
    try:
        with open(POSES_FILE) as f:saved=json.load(f)
        return saved if isinstance(saved,dict) else {'_read_error':'profile is not an object'}
    except (OSError,ValueError) as e:return {'_read_error':str(e)}


def save_file(data):
    directory=os.path.dirname(POSES_FILE) or '.';temporary=None
    try:
        with tempfile.NamedTemporaryFile('w',dir=directory,prefix='.arm_poses.',delete=False) as f:
            temporary=f.name;json.dump(data,f,indent=2);f.flush();os.fsync(f.fileno())
        os.replace(temporary,POSES_FILE);temporary=None
    finally:
        if temporary is not None:os.unlink(temporary)


def dur_msg(sec):
    sec=scalar(sec)
    if sec<=0:raise ValueError('positive duration required')
    s=int(sec);return Duration(sec=s,nanosec=int((sec-s)*1e9))


class PiArmExec(Node):
    def __init__(self):
        super().__init__('pi_arm_exec')
        for key,value in PARAMS.items():self.declare_parameter(key,value)
        self.p=lambda key:self.get_parameter(key).value
        self.arm_pub=self.create_publisher(JointTrajectory,'/arm_controller/joint_trajectory',10)
        self.grip_pub=self.create_publisher(JointTrajectory,'/gripper_controller/joint_trajectory',10)
        self.status_pub=self.create_publisher(String,'/arm_status',10)
        self.orbit_pub=self.create_publisher(String,'/orbit_arm_status',10)
        self.orbit_status_seq=0;self.orbit=Lease();self.orbit_target=None;self.orbit_target_seq=None;self.orbit_settled=None;self.orbit_ack={};self.orbit_fixed_raw=None
        self.joints=None;self.gripper=None;self.joint_received=None;self.grip_received=None
        self.status_seq=0;self.arm_task_id=None;self.command_accepted=False;self.command_time=None;self.raw_target=None;self.gripper_target=None
        self.busy_until=0;self.pose='unknown';self.last='';self.fault='';self.homed=True
        self.saved=load_poses();self.refresh_profile()
        self.profile_changed=False # A persisted change revokes this process's calibration approval.
        self.create_subscription(String,'/arm_task',self.on_task,10)
        self.create_subscription(JointState,'/joint_states',self.on_js,10)
        self.create_timer(.2,self.pub_status)
        self.create_timer(.05,self.orbit_tick)
        self.get_logger().info('R6 executor ready: startup motion disabled; movement requires explicit verified setup')
        if self.p('auto_home') is not False:self.reject('auto_home is forbidden in R6')

    def refresh_profile(self):
        self.profile=profile(self.saved);self.off=self.profile['offsets'];self.poses=self.profile['poses']
        self.j1_front=self.off[0] if self.off else None

    def reject(self,reason):
        self.command_accepted=False;self.fault=str(reason);self.get_logger().warning('R6 rejected: '+self.fault);return False

    def now_ns(self):return self.get_clock().now().nanoseconds

    def startup_home(self):
        # Compatibility method intentionally has no output, even if an old launch requests it.
        return False

    def age(self):return math.inf if self.joint_received is None else time.monotonic()-self.joint_received

    def current(self,limits=True):
        cur=vector(self.joints,4)
        if not 0<=self.age()<=.5:raise ValueError('current joint state stale/missing')
        if limits and not raw_safe(cur,self.off):raise ValueError('current raw joints outside R6; no automatic recovery')
        return cur

    def movement_gate(self,limits=True):
        if self.p('auto_home') is not False:raise ValueError('auto_home forbidden')
        if self.p('motion_enabled') is not True or self.p('calibration_confirmed') is not True:raise ValueError('motion/calibration not enabled and verified')
        if self.off is None:raise ValueError('valid saved offsets required')
        if self.profile_changed:raise ValueError('profile changed; calibration requires new review and process restart')
        return self.current(limits)

    def capture_gate(self,require_idle=False,target_raw=None):
        cur=self.movement_gate(limits=False)  # envelope checked below by contract.validate (v3=R6, v4=LIM_CAPTURE)
        if self.fault:raise ValueError('arm fault: '+self.fault)
        if require_idle and self.now_ns()<self.busy_until:raise ValueError('arm not idle')
        if self.grip_received is None or not 0<=time.monotonic()-self.grip_received<=.5:raise ValueError('capture gripper feedback stale')
        contract=load_contract(self.p('orbit_profile_file'),self.p('orbit_profile_sha256'))
        contract.validate(cur,self.off,self.gripper)
        if target_raw is not None:
            contract.validate(target_raw,self.off,self.gripper)
            fixed=(self.orbit_fixed_raw if contract.data.get('scene_check_mode')=='operator_observed'
                   else motor(contract.pose,contract.offsets))
            if fixed is None:raise ValueError('orbit probe required before motion')
            if any(abs(a-b)>1e-8 for a,b in zip(target_raw[1:],fixed[1:])):raise ValueError('capture commands may change joint1 only')
        return contract

    def on_js(self,msg):
        try:
            if len(msg.name)!=len(msg.position) or len(set(msg.name))!=len(msg.name):raise ValueError('joint message shape/duplicates')
            values=dict(zip(msg.name,msg.position));now=time.monotonic()
            if all(n in values for n in ARM_J):self.joints=vector([values[n] for n in ARM_J],4);self.joint_received=now
            if GRIP_J in values:self.gripper=scalar(values[GRIP_J]);self.grip_received=now
        except ValueError as e:self.reject(e)

    def pose_target(self,name):
        if name not in self.poses or self.off is None:raise ValueError('pose absent/invalid; fallback forbidden: '+name)
        q=[v+o for v,o in zip(self.poses[name],self.off)]
        if name in ('ready','reach'):q[0]=self.current()[0]
        return q

    def move_arm(self,raw,label,dur=None,hold=False):
        try:
            if not hold and label=='orbit':
                self.capture_gate(target_raw=raw);q=vector(raw,4)
            else:
                if not hold:self.movement_gate()
                q=target(raw,self.joints,self.age(),hold=hold,offsets=self.off)
            if dur is not None:dur_msg(dur)
            delta=max(abs(a-b) for a,b in zip(q,self.joints))
            if hold:busy=cmd_t=.2
            elif self.p('smooth') is True:
                v=scalar(self.p('profile_vel'));a=scalar(self.p('profile_acc'))
                if v<=0 or a<=0:raise ValueError('positive profile velocity/acceleration required')
                busy=delta/v+v/a if delta>v*v/a else 2*math.sqrt(delta/a);cmd_t=.1
            else:
                vel=scalar(self.p('max_vel'));minimum=scalar(self.p('min_dur'))
                if vel<=0 or minimum<=0:raise ValueError('positive interpolation parameters required')
                busy=cmd_t=dur if dur is not None else max(minimum,delta/vel)
            trajectory=JointTrajectory(joint_names=ARM_J,points=[JointTrajectoryPoint(positions=q,velocities=[0.]*4,time_from_start=dur_msg(cmd_t))])
            self.arm_pub.publish(trajectory)
            if not hold:self.raw_target=q;self.gripper_target=None;self.command_accepted=True;self.command_time=time.monotonic()
            self.busy_until=self.now_ns()+int((busy+.2)*1e9);self.pose=label;self.fault='';return True
        except (TypeError,ValueError) as e:return self.reject(e)

    def move_grip(self,value,label,hold=False):
        try:
            q=scalar(value)
            if hold:
                if self.grip_received is None or not 0<=time.monotonic()-self.grip_received<=.5 or q!=self.gripper:raise ValueError('fresh exact gripper state required for hold')
            else:
                self.movement_gate()
                if self.grip_received is None or not 0<=time.monotonic()-self.grip_received<=.5:raise ValueError('current gripper state stale/missing')
                scalar(self.gripper)
                if not -.016<=q<=.019:raise ValueError('gripper target outside range; no clamp')
            trajectory=JointTrajectory(joint_names=[GRIP_J],points=[JointTrajectoryPoint(positions=[q],velocities=[0.],time_from_start=dur_msg(.2 if hold else 1.))])
            self.grip_pub.publish(trajectory)
            if not hold:self.gripper_target=q;self.raw_target=None;self.command_accepted=True;self.command_time=time.monotonic()
            self.fault='';return True
        except (TypeError,ValueError) as e:return self.reject(e)

    def stop_arm(self):
        # Fresh out-of-range positions may be held exactly; they are never clamped to a new pose.
        arm=self.move_arm(self.joints,'stopped',hold=True)
        grip=self.move_grip(self.gripper,'stopped',hold=True)
        if not arm or not grip:self.reject('stop hold unavailable: missing/stale measured state; do not claim stopped')
        return arm and grip

    def orbit_status(self,phase,reason=''):
        self.orbit_status_seq+=1
        self.orbit_ack.update(status_seq=self.orbit_status_seq,phase=phase,reason=reason,target_seq=self.orbit_target_seq)
        self.orbit_pub.publish(String(data=json.dumps(self.orbit_ack)))

    def orbit_end(self,reason):
        self.orbit.close(reason);self.orbit_target=None;self.orbit_settled=None
        stopped=self.stop_arm()
        self.orbit_status('held_output' if stopped else 'hold_unavailable',reason)

    def on_orbit(self,d):
        act=d['action'];now=time.monotonic();was_active=self.orbit.session is not None
        try:
            if act=='orbit_probe':
                self.capture_gate(require_idle=True)
                self.orbit_fixed_raw=list(self.current(limits=False))
                self.orbit.packet(d,now,'probe');self.orbit_ack=dict(session=d['session'],seq=d['seq'])
                self.orbit_target=None;self.orbit_target_seq=None
                self.orbit_status('probe');return
            if act=='orbit_stop':
                self.orbit.packet(d,now,'stop');self.orbit_ack=dict(session=d['session'],seq=d['seq'])
                self.orbit_end('client_stop');return
            self.capture_gate()
            if act=='orbit_joints':
                raw=[v+o for v,o in zip(vector(d.get('value'),4),self.off)]
                contract=load_contract(self.p('orbit_profile_file'),self.p('orbit_profile_sha256'))
                if contract.data.get('scene_check_mode')=='operator_observed':
                    if self.orbit_fixed_raw is None:raise ValueError('orbit probe required before motion')
                    raw[1:]=self.orbit_fixed_raw[1:]
                self.capture_gate(target_raw=raw)
                self.orbit.packet(d,now,'motion');self.orbit_ack=dict(session=d['session'],seq=d['seq'])
                self.arm_task_id=None;self.command_accepted=False;self.command_time=None
                if not self.move_arm(raw,'orbit'):raise ValueError(self.fault)
                self.orbit_target=raw;self.orbit_target_seq=d['seq'];self.orbit_settled=None
                self.orbit_status('accepted');return
            if act=='orbit_keepalive':
                self.orbit.packet(d,now,'heartbeat');self.orbit_ack=dict(session=d['session'],seq=d['seq'])
                self.orbit_status('accepted');return
            raise ValueError('unknown orbit arm action')
        except (ValueError,TypeError,OSError,KeyError) as e:
            # A failed probe has no actuator output. An existing session must be cancelled.
            if was_active or self.orbit.session is not None:self.orbit_end(str(e))
            else:self.orbit_status('rejected',str(e))

    def orbit_tick(self):
        if self.orbit.session is None:return
        try:
            now=time.monotonic()
            if self.orbit.expired(now):raise ValueError('lease expired')
            self.capture_gate()
            cur=self.current(limits=False)
            if self.orbit_target is None:return
            error=max(abs(a-b) for a,b in zip(cur,self.orbit_target))
            if error>.01:self.orbit_settled=None;return
            if self.orbit_settled is None:self.orbit_settled=(now,self.joint_received,cur);return
            start,stamp,previous=self.orbit_settled
            if max(abs(a-b) for a,b in zip(cur,previous))>.002:
                self.orbit_settled=(now,self.joint_received,cur);return
            if now-start>=.2 and self.joint_received>stamp:self.orbit_status('reached')
        except (ValueError,TypeError,OSError,KeyError) as e:self.orbit_end(str(e))

    def on_task(self,msg):
        try:
            d=json.loads(msg.data)
            if not isinstance(d,dict) or not isinstance(d.get('action'),str):raise ValueError('task object/action required')
            act=d['action'].strip().lower();self.last=act
            if act.startswith('orbit_'):self.on_orbit(d);return
            self.arm_task_id=d.get('arm_task_id');self.command_accepted=False;self.raw_target=None;self.gripper_target=None;self.command_time=None
            if self.orbit.session is not None:self.orbit_end('external_command')
            if act=='stop':self.stop_arm();return
            if act in ('set_front','set_zero','clear_zero','save'):
                cur=self.current()
                candidate=copy.deepcopy(self.saved)
                if act=='set_front':candidate['_j1_front']=cur[0]
                elif act=='set_zero':candidate['_offsets']=cur[1:]
                elif act=='clear_zero':candidate.pop('_offsets',None) # Missing calibration blocks movement; no zero fallback.
                else:
                    name=d.get('name')
                    if not isinstance(name,str) or name in RESERVED or name.startswith('_') or self.off is None:raise ValueError('valid name/calibration required')
                    values=[v-o for v,o in zip(cur,self.off)];candidate[name]=values
                    if name not in profile(candidate)['poses']:raise ValueError('invalid saved pose')
                checked=profile(candidate)
                if act!='clear_zero' and checked['offsets'] is None:raise ValueError('invalid candidate calibration')
                save_file(candidate)
                self.saved=candidate;self.refresh_profile();self.profile_changed=True
                self.reject('profile saved; previous calibration approval revoked; review before restart')
                return
            self.movement_gate()
            cur=list(self.joints)
            if act=='joints':self.move_arm([v+o for v,o in zip(vector(d.get('value'),4),self.off)],str(d.get('label','ik')))
            elif act=='grip':self.move_grip(scalar(d.get('value')),'grip')
            elif act in self.poses:self.move_arm(self.pose_target(act),act)
            elif act in GRIP:self.move_grip(GRIP[act],act)
            elif act in ('home','ready','reach'):raise ValueError('named pose absent/invalid; no fallback')
            elif act in ('left','right','forward','back','up','down','jog'):
                value=scalar(d.get('value',10.))
                if abs(value)>45:raise ValueError('manual step exceeds45 degrees; no clamp')
                angle=math.radians(abs(value))
                if act in ('left','right'):cur[0]+=angle*(1 if act=='left' else -1)
                elif act in ('forward','back'):
                    sign=1 if act=='forward' else -1;cur[1]+=sign*angle;cur[3]-=sign*angle
                elif act in ('up','down'):
                    sign=1 if act=='down' else -1;cur[2]+=sign*angle;cur[3]-=sign*angle
                else:
                    joint=d.get('joint')
                    if type(joint) is not int or not 1<=joint<=4:raise ValueError('joint must be integer1..4')
                    cur[joint-1]+=angle*(1 if value>=0 else -1)
                self.move_arm(cur,act)
            else:raise ValueError('unknown arm action')
        except (TypeError,ValueError,OSError) as e:self.reject(e)

    def pub_status(self):
        self.status_seq+=1
        measurement=self.grip_received if self.gripper_target is not None else self.joint_received
        orbit_ready=False;orbit_error=''
        try:self.capture_gate(require_idle=self.orbit.session is None);orbit_ready=True
        except (ValueError,TypeError,OSError,KeyError) as exc:orbit_error=str(exc)
        ready=self.off is not None and all(n in self.poses for n in ('home','ready','reach'))
        status=dict(orbit_ready=orbit_ready,orbit_profile_sha256=self.p('orbit_profile_sha256'),orbit_error=orbit_error,status_seq=self.status_seq,arm_task_id=self.arm_task_id,command_accepted=self.command_accepted,raw_target=self.raw_target,gripper_target=self.gripper_target,
            measurement_after_command=self.command_time is not None and measurement is not None and measurement>self.command_time,
            grip_age_s=None if self.grip_received is None else time.monotonic()-self.grip_received,
            busy=self.now_ns()<self.busy_until,pose=self.pose,joints=self.joints,gripper=self.gripper,last=self.last,
            j1_front=self.j1_front,offsets=self.off,limits_profile=PROFILE,limits_frame='logical_urdf',joint_state_frame='raw_motor',logical_joints=logical(self.joints,self.off) if self.joints is not None and self.off is not None else None,logical_limits=LIM,motor_command_envelope=MOTOR_LIMITS,limits=LIM,raw_command_limits=raw_limits(self.off) if self.off is not None else None,
            joint_age_s=self.age() if math.isfinite(self.age()) else None,
            current_within_limits=raw_safe(self.joints,self.off) if self.joints is not None else False,
            named_poses=list(self.poses),rejected_poses=self.profile['rejected'],profile_ready=ready,
            motion_enabled=self.p('motion_enabled') is True,calibration_confirmed=self.p('calibration_confirmed') is True,auto_home=self.p('auto_home'),
            calibration_invalidated=self.profile_changed,
            motion_ready=ready and not self.profile_changed and self.p('auto_home') is False and self.p('motion_enabled') is True and self.p('calibration_confirmed') is True and self.age()<=.5 and (raw_safe(self.joints,self.off) if self.joints is not None else False),fault=self.fault)
        self.status_pub.publish(String(data=json.dumps(status,allow_nan=False)))


def main():
    rclpy.init();node=PiArmExec()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
