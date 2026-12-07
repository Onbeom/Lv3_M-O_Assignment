#!/usr/bin/env python3
"""NEW TEST Pi read-only evidence responder; only publishes scoped non-actuator evidence.
No serial/SDK, ROS motion calls, controller changes, file writes or hardware launch.
Execution and copying to a fresh test directory require the separate live review.
"""
import argparse,hashlib,json,math,re,time,uuid
from pathlib import Path
from arm_generation_test import source_stamp


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--scope',required=True);p.add_argument('--arm-producer-sha',required=True);p.add_argument('--seconds',type=float,default=300.);a=p.parse_args()
    if not 1<=a.seconds<=600 or not re.fullmatch('[a-f0-9]{64}',a.arm_producer_sha):raise SystemExit('bounded runtime and producer SHA required')
    if not re.fullmatch(r'demo_live_[a-f0-9]{8}',a.scope):raise SystemExit('scoped test identity required')
    import os
    if os.environ.get('ROS_DOMAIN_ID')!='23':raise SystemExit('explicit actual domain23 required')
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan,JointState
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    rclpy.init();n=rclpy.create_node('evidence',namespace='/'+a.scope,enable_rosout=False,start_parameter_services=False)
    boot=Path('/proc/sys/kernel/random/boot_id').read_text().strip();instance=uuid.uuid4().hex
    code_sha=hashlib.sha256(Path(__file__).read_bytes()).hexdigest();latest={};seq=0
    pub=n.create_publisher(String,'state',10)
    def stamp(m):return m.header.stamp.sec+m.header.stamp.nanosec/1e9
    def save(k,m,data,source_stamp=None,source_seq=None):
        old=latest.get(k);source_stamp=stamp(m) if source_stamp is None else source_stamp
        if old is not None:
            if source_seq is not None:
                if source_seq<=old['source_seq']:return
            elif source_stamp<=old['source_stamp']:return
        latest[k]=dict(source_stamp=source_stamp,received_t=time.monotonic(),source_seq=source_seq if source_seq is not None else (old['source_seq']+1 if old else 1),data=data)
    def odom(m):
        q=m.pose.pose.orientation;v=m.twist.twist
        save('odom',m,dict(x=m.pose.pose.position.x,y=m.pose.pose.position.y,yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)),vx=v.linear.x,wz=v.angular.z,frame=m.header.frame_id))
    def joints(m):save('joints',m,dict(names=list(m.name),position=list(m.position),velocity=list(m.velocity),effort=list(m.effort)))
    def scan(m):save('scan',m,dict(frame=m.header.frame_id,beam_count=len(m.ranges)))
    def arm(m):
        try:
            d=json.loads(m.data);st,seq=source_stamp(d,boot,a.arm_producer_sha)
            save('arm',m,d,source_stamp=st,source_seq=seq)
        except (ValueError,TypeError,AttributeError):return
    n.create_subscription(Odometry,'/odom',odom,qos_profile_sensor_data)
    n.create_subscription(JointState,'/joint_states',joints,qos_profile_sensor_data)
    n.create_subscription(LaserScan,'/scan',scan,qos_profile_sensor_data)
    n.create_subscription(String,'/arm_status',arm,10)
    def challenge(m):
        nonlocal seq
        try:
            d=json.loads(m.data);nonce=d['nonce']
            if type(nonce) is not str or not re.fullmatch('[a-f0-9]{32}',nonce):return
            now=time.monotonic();ros=n.get_clock().now().nanoseconds/1e9;sensors={}
            for k,v in latest.items():
                age=ros-v['source_stamp']
                sensors[k]=dict(source_seq=v['source_seq'],age_s=age,data=v['data'])
            seq+=1
            body=dict(nonce=nonce,boot_id=boot,instance=instance,code_sha256=code_sha,seq=seq,sensors=sensors)
            pub.publish(String(data=json.dumps(body,allow_nan=False)))
        except (KeyError,ValueError,TypeError):return
    n.create_subscription(String,'challenge',challenge,10)
    print(json.dumps(dict(mode='READONLY_EVIDENCE_NO_ACTUATOR',boot_id=boot,instance=instance,scope=a.scope,code_sha256=code_sha)),flush=True)
    end=time.monotonic()+a.seconds
    try:
        while rclpy.ok() and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
    except KeyboardInterrupt:pass
    finally:n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
