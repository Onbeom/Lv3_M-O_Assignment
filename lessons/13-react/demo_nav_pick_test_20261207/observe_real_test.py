#!/usr/bin/env python3
"""TEST: bounded read-only live ROS evidence. No launch, serial, actions, motion or publishers.

This is NOT an execution adapter. It cannot approve a footprint, calibration or physical movement.
Run only after user power/handoff and review. It never starts robot hardware.
"""
import argparse,json,math,os,time,uuid
from pathlib import Path


def clean(v):
    if isinstance(v,float) and not math.isfinite(v):return None
    if isinstance(v,dict):return {k:clean(x) for k,x in v.items()}
    if isinstance(v,(list,tuple)):return [clean(x) for x in v]
    return v


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',required=True);p.add_argument('--seconds',type=float,default=10.)
    a=p.parse_args()
    if not 1<=a.seconds<=15:raise SystemExit('bounded seconds 1..15 only')
    if os.environ.get('ROS_DOMAIN_ID')!='23':raise SystemExit('explicit actual domain23 required; no simulator substitution')
    out=Path(a.out);out.mkdir(parents=True,exist_ok=False)
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import JointState,LaserScan,Image
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    import tf2_ros
    rclpy.init();n=rclpy.create_node('demo_readonly_'+uuid.uuid4().hex[:10],enable_rosout=False,start_parameter_services=False)
    buf=tf2_ros.Buffer();listener=tf2_ros.TransformListener(buf,n)
    latest={};counts={};samples=[];t0=time.monotonic()
    def stamp(m):return m.header.stamp.sec+m.header.stamp.nanosec/1e9
    def save(key,m,fields,stamped=True):
        now=time.monotonic();counts[key]=counts.get(key,0)+1
        latest[key]=dict(received_monotonic=now,sequence=counts[key],**fields)
        if stamped:latest[key].update(source_stamp=stamp(m),frame=m.header.frame_id,
            ros_age_s=n.get_clock().now().nanoseconds/1e9-stamp(m))
    def odom(m):
        q=m.pose.pose.orientation;v=m.twist.twist
        save('odom',m,dict(x=m.pose.pose.position.x,y=m.pose.pose.position.y,
             yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)),
             vx=v.linear.x,wz=v.angular.z,covariance=list(m.pose.covariance)))
        samples.append(latest['odom'].copy())
    def joints(m):save('joint_states',m,dict(names=list(m.name),raw=list(m.position),velocity=list(m.velocity),effort=list(m.effort)))
    def scan(m):save('scan',m,dict(angle_min=m.angle_min,angle_increment=m.angle_increment,range_min=m.range_min,range_max=m.range_max,ranges=list(m.ranges)))
    def status(m):
        try:d=json.loads(m.data)
        except (ValueError,TypeError):d={'unparsed':m.data}
        save('arm_status',m,dict(payload=d),False)
    n.create_subscription(Odometry,'/odom',odom,qos_profile_sensor_data)
    n.create_subscription(JointState,'/joint_states',joints,qos_profile_sensor_data)
    n.create_subscription(LaserScan,'/scan',scan,qos_profile_sensor_data)
    n.create_subscription(String,'/arm_status',status,10)
    for key,topic in [('color','/camera/color/image_raw'),('depth','/camera/aligned_depth_to_color/image_raw')]:
        n.create_subscription(Image,topic,lambda m,k=key:save(k,m,dict(width=m.width,height=m.height,encoding=m.encoding)),qos_profile_sensor_data)
    try:
        while time.monotonic()-t0<a.seconds:rclpy.spin_once(n,timeout_sec=.05)
        now=time.monotonic();transforms={}
        for target,source in [('odom','base_footprint'),('odom','camera_color_optical_frame'),('map','base_footprint')]:
            try:
                m=buf.lookup_transform(target,source,Time());t=m.transform
                transforms[target+'<-'+source]=dict(stamp=stamp(m),translation=[t.translation.x,t.translation.y,t.translation.z],quaternion=[t.rotation.x,t.rotation.y,t.rotation.z,t.rotation.w])
            except Exception as e:transforms[target+'<-'+source]=dict(unknown=type(e).__name__)
        own=[dict(topic=t,types=ty) for t,ty in n.get_publisher_names_and_types_by_node(n.get_name(),n.get_namespace())]
        forbidden=[x for x in own if x['topic'] not in ('/parameter_events','/rosout')]
        report=dict(mode='actual_sensor_readonly_NO_MOTION',physical_navigation=False,physical_pick=False,
          actual_publish_allowed=False,elapsed_s=now-t0,clock_note='ROS source age includes clock skew; receipt age is PC monotonic',
          counts=counts,latest=latest,receipt_age_s={k:now-v['received_monotonic'] for k,v in latest.items()},odom_samples=samples,
          transforms=transforms,nodes=n.get_node_names_and_namespaces(),own_publishers=own,
          readiness='NOT_CERTIFIED_NO_FOOTPRINT_OR_CALIBRATION_OR_OWNER_TRANSPORT',forbidden_own_publishers=forbidden)
        (out/'observations.json').write_text(json.dumps(clean(report),ensure_ascii=False,indent=2,allow_nan=False))
        print(json.dumps(dict(out=str(out),counts=counts,actuator_publications=0,ready_for_motion=False),ensure_ascii=False),flush=True)
        return 1 if forbidden else 0
    finally:
        n.destroy_node();rclpy.shutdown()

if __name__=='__main__':raise SystemExit(main())
