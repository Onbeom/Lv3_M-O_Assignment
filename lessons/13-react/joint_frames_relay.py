#!/usr/bin/env python3
"""RSP-only raw_motor -> calibrated URDF joint states. No motor command publisher.
The original /joint_states feedback and all controller inputs remain unchanged.
"""
import copy
import hashlib
import json
from pathlib import Path
import math
from arm_frames import PROFILE,vec

ARM=('joint1','joint2','joint3','joint4')

def convert(msg,offsets):
    off=vec(offsets)
    if len(msg.name)!=len(msg.position) or len(set(msg.name))!=len(msg.name):raise ValueError('joint state shape/duplicate')
    if not all(n in msg.name for n in ARM):raise ValueError('all four motor joints required')
    if any(type(v) not in (int,float) or not math.isfinite(v) for v in msg.position):raise ValueError('nonfinite joint state')
    for values in (msg.velocity,msg.effort):
        # ROS hardware uses NaN to denote unmeasured optional velocity/effort.
        # Positions must remain finite; optional arrays retain those sentinels unchanged.
        if len(values) not in (0,len(msg.name)) or any(type(v) not in (int,float) or math.isinf(v) for v in values):raise ValueError('invalid velocity/effort')
    output=copy.copy(msg);positions=list(msg.position)
    for name,zero in zip(ARM,off):positions[msg.name.index(name)]-=zero
    output.position=positions
    return output

def read_profile(path):
    raw=Path(path).read_bytes()
    if len(raw)>65536:raise ValueError('oversize profile')
    data=json.loads(raw);off=vec([data['_j1_front'],*data['_offsets']])
    return off,hashlib.sha256(raw).hexdigest()

class RelayGuard:
    def __init__(self,path,expected=''):
        self.path=Path(path);self.off,self.digest=read_profile(self.path)
        if expected and expected!=self.digest:raise ValueError('launch profile SHA changed')
        self.last_stamp=None;self.halted=None
    def update(self,msg,now):
        try:
            if self.halted:raise ValueError(self.halted)
            if read_profile(self.path)!=(self.off,self.digest):raise ValueError('profile changed: reviewed restart required')
            t=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            if not math.isfinite(now) or not math.isfinite(t) or not 0<=now-t<=.5 or (self.last_stamp is not None and t<=self.last_stamp):raise ValueError('stale/future/reversed joint timestamp')
            result=convert(msg,self.off);self.last_stamp=t;return result
        except (AttributeError,ValueError,TypeError,KeyError,OSError) as exc:
            self.halted=str(exc);raise ValueError(self.halted) from exc

def main():
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from rclpy.qos import qos_profile_sensor_data
    class Relay(Node):
        def __init__(self):
            super().__init__('joint_frames_relay');self.declare_parameter('profile_file',str(Path.home()/'arm_poses.json'))
            self.declare_parameter('profile_sha256','')
            self.guard=RelayGuard(self.get_parameter('profile_file').value,self.get_parameter('profile_sha256').value)
            self.pub=self.create_publisher(JointState,'/joint_states_urdf',10)
            self.status=self.create_publisher(String,'/joint_frames_status',10)
            self.create_subscription(JointState,'/joint_states',self.update,qos_profile_sensor_data)
        def update(self,msg):
            try:
                converted=self.guard.update(msg,self.get_clock().now().nanoseconds*1e-9);self.pub.publish(converted)
                self.status.publish(String(data=json.dumps(dict(profile=PROFILE,source='raw_motor',output='logical_urdf',offsets_sha256=self.guard.digest,physical_calibration_certified=False))))
            except (ValueError,TypeError,KeyError,OSError) as exc:
                self.status.publish(String(data=json.dumps(dict(profile=PROFILE,fault=str(exc)))))
    rclpy.init();node=Relay()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
