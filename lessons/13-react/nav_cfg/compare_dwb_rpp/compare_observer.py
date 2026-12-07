#!/usr/bin/env python3
"""Mock-only initialpose/action client and passive observation. No cmd_vel publisher."""
import argparse
import json
import math
import os
from pathlib import Path
import time
from compare_prepare import prepare, LifecyclePoll


def main():
    p=argparse.ArgumentParser();p.add_argument('--out',required=True);a=p.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') not in ('77','78') or not os.environ.get('P3_NAV_COMPARE_RUN'):
        raise RuntimeError('comparison isolation required')
    import rclpy
    from rclpy.node import Node
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import PoseWithCovarianceStamped,TwistStamped
    from nav2_msgs.action import NavigateToPose
    from sensor_msgs.msg import LaserScan
    from lifecycle_msgs.srv import GetState
    import tf2_ros
    from rclpy.time import Time
    out=Path(a.out);streams={'scan':[],'cmd':[],'tf':[]}
    result={'outcome':'observer_error','error':None,'start':None,'end':None,'streams':streams}
    node=None;client=None;goal_handle=None
    rclpy.init()
    try:
        node=Node('p3_compare_observer')
        def scan(m):
            now=time.monotonic()
            age=(node.get_clock().now().nanoseconds-(m.header.stamp.sec*10**9+m.header.stamp.nanosec))/1e9
            if 0<=age<=.5:streams['scan'].append(now)
        node.create_subscription(LaserScan,'/scan',scan,qos_profile_sensor_data)
        node.create_subscription(TwistStamped,'/nav_cmd_vel',lambda m:streams['cmd'].append(time.monotonic()),10)
        buf=tf2_ros.Buffer(); listener=tf2_ros.TransformListener(buf,node)
        pub=node.create_publisher(PoseWithCovarianceStamped,'/initialpose',10)
        client=ActionClient(node,NavigateToPose,'/navigate_to_pose')
        def spin():rclpy.spin_once(node,timeout_sec=.05)
        def future_done(f,until):
            while not f.done() and time.monotonic()<until:spin()
            if not f.done():raise TimeoutError('service/action response timeout')
            return f.result()
        services={name:node.create_client(GetState,f'/{name}/get_state')
                  for name in ('amcl','controller_server','planner_server','bt_navigator')}
        diag={'last_lifecycle_state':{}};result['preparation']=diag
        poller=LifecyclePoll(services,GetState.Request,diag)
        active=poller.active
        def initialize():
            if pub.get_subscription_count()==0:return False
            m=PoseWithCovarianceStamped();m.header.frame_id='map'
            m.pose.pose.position.x=1.;m.pose.pose.position.y=1.
            m.pose.pose.orientation.z=math.sin(.3/2);m.pose.pose.orientation.w=math.cos(.3/2)
            m.pose.covariance[0]=m.pose.covariance[7]=.05**2
            m.pose.covariance[35]=math.radians(5)**2
            for _ in range(3):pub.publish(m)
            return True
        def pose():
            try:
                t=buf.lookup_transform('map','base_footprint',Time())
                age=(node.get_clock().now().nanoseconds-(t.header.stamp.sec*10**9+t.header.stamp.nanosec))/1e9
                # AMCL may deliberately future-date its transform by transform_tolerance=1.0.
                if not -1.1<=age<=.5:return None
                z,w=t.transform.rotation.z,t.transform.rotation.w
                q=(t.transform.translation.x,t.transform.translation.y,2*math.atan2(z,w))
                if not all(math.isfinite(v) for v in q):return None
                streams['tf'].append(time.monotonic());return q
            except tf2_ros.TransformException:return None
        stable_since=None
        def stable():
            nonlocal stable_since
            q=pose();now=time.monotonic()
            good=q and math.hypot(q[0]-1,q[1]-1)<.2 and abs(math.remainder(q[2]-.3,2*math.pi))<.2
            good=good and streams['scan'] and now-streams['scan'][-1]<.5
            stable_since=(stable_since or now) if good else None
            return bool(stable_since and now-stable_since>=1)
        prepare(lambda:active('amcl'),initialize,stable,active,client.server_is_ready,spin,diag)
        goal=NavigateToPose.Goal();goal.pose.header.frame_id='map'
        goal.pose.header.stamp=node.get_clock().now().to_msg()
        goal.pose.pose.position.x=4.;goal.pose.pose.position.y=2.05;goal.pose.pose.orientation.w=1.
        result['start']=time.monotonic()
        goal_handle=future_done(client.send_goal_async(goal),time.monotonic()+3)
        if not goal_handle.accepted:raise RuntimeError('goal rejected')
        f=goal_handle.get_result_async();until=result['start']+180
        while not f.done() and time.monotonic()<until:spin();pose()
        result['end']=time.monotonic()
        if not f.done():
            result['outcome']='timeout'
            future_done(goal_handle.cancel_goal_async(),time.monotonic()+2)
        else:
            reply=f.result();result['action_status']=reply.status
            result['outcome']='action_succeeded' if reply.status==4 else 'action_failed'
        result['last_map_pose']=pose()
    except BaseException as e:
        result['error']=f'{type(e).__name__}: {e}';result['end']=time.monotonic()
        if node and goal_handle and goal_handle.accepted:
            try:
                f=goal_handle.cancel_goal_async();end=time.monotonic()+2
                while not f.done() and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
            except Exception:pass
    finally:
        errors=[]
        for action in (lambda:client.destroy() if client else None,lambda:node.destroy_node() if node else None,
                       lambda:rclpy.shutdown() if rclpy.ok() else None):
            try:action()
            except Exception as e:errors.append(str(e))
        if errors:result['error']=str(result.get('error'))+' cleanup:'+str(errors)
        (out/'observer.json').write_text(json.dumps(result,indent=2))
    return 2 if result['error'] else 0

if __name__=='__main__':raise SystemExit(main())
