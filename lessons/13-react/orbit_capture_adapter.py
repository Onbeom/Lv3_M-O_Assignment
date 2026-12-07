"""ROS-independent coordination of leased Pi base/arm tasks. Never publishes cmd_vel.
All calls, including cancellation and the final prepublication check, are serialized.
"""
import math
import uuid
import numpy as np
from arm_r6_safety import vector
from arm_frames import raw_safe

class Coordinator:
    def __init__(self,controller,offsets,send,record,clock,clear_now,execute=False,session=None):
        self.controller=controller;self.offsets=vector(offsets,4)
        self.send,self.record,self.clock,self.clear_now=send,record,clock,clear_now
        self.execute=execute is True;self.session=session or uuid.uuid4().hex
        self.seq=0;self.state='new';self.reason=None;self.pending=None;self.target_seq=None
        self.ack={};self.last_sample=None;self.arm_deadline=None;self.events=[]
        self.issued={'base':set(),'arm':set()}
        self.stop_errors=[];self.stop_pending=set()
    def packet(self,topic,action,**values):
        if self.state=='stopped':raise ValueError('cancelled before publication')
        self.seq+=1
        d=dict(action=action,session=self.session,seq=self.seq,lease_s=.3,**values)
        source='base' if topic=='/robot_task' else 'arm'
        self.issued[source].add(self.seq)
        self.issued[source]={v for v in self.issued[source] if v>=self.seq-64}
        self.send(topic,d);return self.seq
    def start(self):
        if self.state!='new':raise ValueError('one shot session')
        if not self.execute:self.state='inspect';return
        self.state='probe';self.started=self.clock()
        self.packet('/robot_task','orbit_probe');self.packet('/arm_task','orbit_probe')
    def on_ack(self,source,d,received):
        if self.state in ('new','inspect','stopped'):return
        try:
            if source not in ('base','arm') or d.get('session')!=self.session:return
            if type(d.get('seq')) is not int or d['seq'] not in self.issued[source]:return
            if type(d.get('status_seq')) is not int:return
            old=self.ack.get(source)
            if old and (d['seq']<old[0]['seq'] or d['status_seq']<=old[0]['status_seq'] or received<old[1]):return
            if not 0<=self.clock()-received<=.2:return
            if d.get('phase') in ('rejected','held_output','hold_unavailable','stopped_output'):
                self.stop('pi_'+source+'_'+str(d.get('reason')));return
            self.ack[source]=(dict(d),received)
        except (AttributeError,TypeError,ValueError):self.stop('malformed_ack')
    def fresh_ack(self,source,phases):
        value=self.ack.get(source)
        return value is not None and value[0].get('phase') in phases and 0<=self.clock()-value[1]<=.2
    def stop(self,reason):
        if self.state!='stopped':
            self.reason=str(reason);self.state='stopped'
            if self.execute:self.stop_pending={'/robot_task','/arm_task'}
            self.events.append(dict(event='stopped',reason=self.reason,time=self.clock()))
        for topic in ('/robot_task','/arm_task'):
            if topic not in self.stop_pending:continue
            try:
                # Retry only failed sends. Each transport gets its own attempt.
                self.send(topic,dict(action='stop'));self.stop_pending.remove(topic)
            except Exception as exc:self.stop_errors.append(dict(topic=topic,error=repr(exc),time=self.clock()))
    def update(self,snapshot):
        if self.state in ('new','inspect','stopped'):return
        try:self._update(snapshot)
        except (KeyError,TypeError,ValueError,AttributeError) as e:self.stop('invalid_input:'+str(e))
    def _update(self,s):
        now=self.clock()
        if self.last_sample is not None and s.time<=self.last_sample:raise ValueError('nonmonotonic sensor')
        self.last_sample=s.time
        if not self.clear_now(s):raise ValueError('publication safety check failed')
        command=self.controller.update(s)
        if command.get('state')=='stop':self.stop(command.get('reason'));return
        if self.state=='probe':
            if now-self.started>.2:raise ValueError('probe timeout')
            if not (self.fresh_ack('base',('probe',)) and self.fresh_ack('arm',('probe',))):return
            self.state='ready'
        else:
            if not self.fresh_ack('base',('accepted','applied')) or not self.fresh_ack('arm',('accepted','reached')):raise ValueError('communication timeout')
        if self.pending is not None and self.state=='running' and max(abs(a-b) for a,b in zip(command['joints'],self.pending['joints']))>.008:
            self.pending=None
        if self.pending is None:
            velocity=vector(s.base_velocity,2)
            if abs(velocity[0])>.005 or abs(velocity[1])>.02:
                self.packet('/robot_task','orbit_twist',vx=0.,wz=0.)
                self.packet('/arm_task','orbit_keepalive')
                return
            q=vector(command['joints'],4)
            contract=getattr(self.controller.rig,'capture_contract',None)  # real rig: v3 R6 / v4 LIM_CAPTURE; SimRig: R6
            if not (contract.raw_ok(q,self.offsets) if contract is not None else raw_safe(q,self.offsets)):raise ValueError('raw joint target')
            self.pending=dict(command, joints=q);self.arm_deadline=now+8.
            self.target_seq=self.packet('/arm_task','orbit_joints',value=[a-b for a,b in zip(q,self.offsets)])
            self.packet('/robot_task','orbit_twist',vx=0.,wz=0.)
            self.state='arm_wait';return
        ack=self.ack.get('arm',({},0))[0]
        reached=(self.fresh_ack('arm',('reached',)) and ack.get('target_seq')==self.target_seq and
                 max(abs(a-b) for a,b in zip(s.joints,self.pending['joints']))<=.01)
        if not reached and now>self.arm_deadline:raise ValueError('arm arrival timeout')
        self.packet('/arm_task','orbit_keepalive')
        if not reached:
            self.packet('/robot_task','orbit_twist',vx=0.,wz=0.);return
        command=dict(command,joints=self.pending['joints'])
        v,w=float(command['vx']),float(command['wz'])
        if not math.isfinite(v) or not math.isfinite(w) or not 0<=v<=.04 or abs(w)>.15:raise ValueError('command speed')
        # Recompute collision clearance with the newest snapshot, including during arm wait.
        if not self.clear_now(s) or not self.controller.rig.swept_clear(s,v,w,command['joints']):raise ValueError('obstacle immediately before publication')
        self.packet('/robot_task','orbit_twist',vx=v,wz=w)
        self.record(s,command)
        self.state='running'
