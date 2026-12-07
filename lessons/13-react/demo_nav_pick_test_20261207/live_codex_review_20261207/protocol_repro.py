import sys,json,os
from pathlib import Path
from types import ModuleType,SimpleNamespace as N
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import pi_evidence_test as P
from evidence_protocol_test import Challenges
callbacks={};sent=[]
class Node:
 def get_clock(self):return N(now=lambda:N(nanoseconds=10_000_000_000))
 def create_publisher(self,*a):return N(publish=lambda m:sent.append(json.loads(m.data)))
 def create_subscription(self,typ,topic,cb,*a):callbacks[topic]=cb
 def destroy_node(self):pass
ros=ModuleType('rclpy');ros.init=lambda:None;ros.shutdown=lambda:None;ros.create_node=lambda *a,**k:Node()
nonce='a'*32
header=N(stamp=N(sec=10,nanosec=0),frame_id='odom')
def spin(n):
 callbacks['/odom'](N(header=header,pose=N(pose=N(position=N(x=0.,y=0.),orientation=N(x=0.,y=0.,z=0.,w=1.))),twist=N(twist=N(linear=N(x=0.),angular=N(z=0.)))))
 callbacks['/joint_states'](N(header=header,name=['joint1'],position=[1.],velocity=[0.],effort=[0.]))
 callbacks['/scan'](N(header=header,ranges=[1.]))
 # This message was constructed at t=7. Its payload age was .01 then, and queued for 3s before delivery.
 callbacks['/arm_status'](N(data=json.dumps(dict(status_seq=9,joint_age_s=.01,joints=[2.],fixture_emitted_at=7.))))
 callbacks['challenge'](N(data=json.dumps(dict(nonce=nonce))))
ros.spin=spin
qos=ModuleType('rclpy.qos');qos.qos_profile_sensor_data=object()
sensor=ModuleType('sensor_msgs.msg');sensor.LaserScan=sensor.JointState=type('Msg',(),{})
nav=ModuleType('nav_msgs.msg');nav.Odometry=type('Msg',(),{})
std=ModuleType('std_msgs.msg');std.String=lambda **k:N(**k)
mods={'rclpy':ros,'rclpy.qos':qos,'sensor_msgs.msg':sensor,'nav_msgs.msg':nav,'std_msgs.msg':std}
with patch.dict(sys.modules,mods),patch.dict(os.environ,{'ROS_DOMAIN_ID':'23'}),patch.object(sys,'argv',['pi_evidence_test.py','--scope','demo_live_1234abcd']),patch.object(P,'time',N(monotonic=lambda:10.)):
 P.main()
body=sent[-1];c=Challenges(body['boot_id'],body['instance']);c.sent[nonce]=10.;c.accept(body,10.05)
old_age=body['sensors']['arm']['age_s'];before=c.current(10.06)['sensors']['joints']['data']['position'][:]
body['sensors']['joints']['data']['position'][0]=99.
after=c.current(10.06)['sensors']['joints']['data']['position'][:]
r=dict(queued_arm_emit_t=7.,responder_receive_t=10.,arm_claim_age=old_age,pc_gate_accepted=True,original_joint_data=before,caller_mutated_joint_data=after)
print(json.dumps(r,indent=2));assert old_age==.01 and after==[99.]
