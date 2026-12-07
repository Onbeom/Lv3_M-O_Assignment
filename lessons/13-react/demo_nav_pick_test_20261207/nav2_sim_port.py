"""Actual Nav2 action client for isolated ROS simulation, never a robot adapter.

Motion = real Nav2 planner/controller + the existing mock base, in domain 77/78 only.
Object location and pick ACK remain explicit synthetic fixtures. No claim of physical grasp.
"""
import math
import os
import time
import json
from pathlib import Path
import uuid

from mission_test import FakePort, Halt, finite_vector
from nav_goal_ledger import GoalLedger
from zero_observation import ZeroWindow


def simulation_environment(env=None):
    env = os.environ if env is None else env
    if (env.get('ROS_DOMAIN_ID') not in ('77', '78') or env.get('P3_DEMO_NAV_SIM') != '1'
            or env.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST' or env.get('ROS_STATIC_PEERS', '')
            or env.get('P3_DEMO_SUPERVISED')!='1' or not env.get('P3_NAV_COMPARE_RUN')):
        raise ValueError('Nav2 test requires isolated domain 77/78 + LOCALHOST + no static peers; domain23 forbidden')


def verify_supervisor(env):
    """Standalone clients are refused: bounded failure cleanup needs the OWNED Nav2 server supervisor."""
    try:
        record=json.loads(Path(env['P3_DEMO_OWNER_MANIFEST']).read_text())
        if record['token']!=env['P3_NAV_COMPARE_RUN'] or str(record['domain'])!=env['ROS_DOMAIN_ID']:
            raise ValueError('owner manifest mismatch')
        nav=[r for r in record['roots'] if r['name']=='nav' and r['returncode'] is None]
        if len(nav)!=1:raise ValueError('no uniquely owned Nav2 server')
        pid=nav[0]['pid'];p=Path('/proc')/str(pid)
        current_start=int((p/'stat').read_text().rsplit(')',1)[1].split()[19])
        known=[r for r in record['processes'] if r['pid']==pid and r['start']==current_start]
        actual=dict(x.split('=',1) for x in (p/'environ').read_bytes().decode().split('\0') if '=' in x)
        if (len(known)!=1 or actual.get('P3_NAV_COMPARE_RUN')!=record['token']
                or actual.get('ROS_DOMAIN_ID')!=env['ROS_DOMAIN_ID']):raise ValueError('Nav2 owner PID changed')
    except (KeyError,OSError,ValueError) as exc:
        raise ValueError('A verified owned Nav2 simulation supervisor is required') from exc


class Nav2SimPort(FakePort):
    environment = 'ros_nav2_simulation_synthetic_perception_and_pick'
    nav_transport = 'NavigateToPose_REAL_NAV2_SIMULATION_ONLY'
    localisation_source = 'AMCL_map_to_base_footprint_SIMULATION'

    def __init__(self):
        simulation_environment()  # Must precede ROS initialization and publisher/client construction.
        verify_supervisor(os.environ)
        import rclpy
        from rclpy.action import ActionClient
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.time import Time
        from nav2_msgs.action import NavigateToPose
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from geometry_msgs.msg import TwistStamped
        from unique_identifier_msgs.msg import UUID
        from std_msgs.msg import String
        from lifecycle_msgs.srv import GetState
        import tf2_ros
        super().__init__()
        self.rclpy, self.Time, self.Goal = rclpy, Time, NavigateToPose.Goal
        self.String, self.InitPose = String, PoseWithCovarianceStamped
        self.UUID=UUID
        self.goal_handle, self.result_future = None, None
        self.ledger=None;self.pending_goal_future=None
        self.odom_sequence=self.command_sequence=0
        self.command_t=None
        self.scan_t = self.odom_t = None
        self.distance = 0.; self.last_odom_xy = None
        self.node = None
        rclpy.init()
        try:
            self.node = rclpy.create_node('demo_nav_pick_sim_test')
            self.reset_zero()
            self.buffer = tf2_ros.Buffer()
            self.listener = tf2_ros.TransformListener(self.buffer, self.node)
            self.client = ActionClient(self.node, NavigateToPose, '/navigate_to_pose')
            self.stop_pub = self.node.create_publisher(String, '/robot_task', 10)
            self.init_pub = self.node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
            self.node.create_subscription(LaserScan, '/scan', self._scan, qos_profile_sensor_data)
            self.node.create_subscription(Odometry, '/odom', self._odom, qos_profile_sensor_data)
            self.node.create_subscription(TwistStamped,'/cmd_vel',self._applied,qos_profile_sensor_data)
            self.GetState = GetState
            self.services = {name: self.node.create_client(GetState, '/'+name+'/get_state')
                             for name in ('amcl', 'controller_server', 'planner_server', 'bt_navigator')}
            self.pending = {}
            self._prepare()
        except BaseException:
            self.close()
            raise

    def _scan(self, message): self.scan_t = time.monotonic()

    def _odom(self, message):
        self.odom_t = time.monotonic()
        tw=message.twist.twist
        zero=math.isfinite(tw.linear.x) and math.isfinite(tw.angular.z) and abs(tw.linear.x)<.005 and abs(tw.angular.z)<.01
        self.odom_sequence+=1
        self.zero_windows['odom'].add(self.odom_t,self.stamp(message),self.odom_sequence,self.source_now(),zero)
        p = message.pose.pose.position
        xy = (p.x, p.y)
        if self.last_odom_xy is not None:
            self.distance += math.dist(self.last_odom_xy, xy)
        self.last_odom_xy = xy

    def _applied(self,message):
        self.command_t=time.monotonic();tw=message.twist
        zero=math.isfinite(tw.linear.x) and math.isfinite(tw.angular.z) and abs(tw.linear.x)<1e-4 and abs(tw.angular.z)<1e-4
        self.command_sequence+=1
        self.zero_windows['command'].add(self.command_t,self.stamp(message),self.command_sequence,self.source_now(),zero)

    def source_now(self):return self.node.get_clock().now().nanoseconds/1e9

    @staticmethod
    def stamp(message):return message.header.stamp.sec+message.header.stamp.nanosec/1e9

    def reset_zero(self):
        receive,source=time.monotonic(),self.source_now()
        self.zero_windows={k:ZeroWindow(receive,source) for k in ('odom','command')}

    def measured_zero(self):
        return all(w.ready(time.monotonic(),self.source_now()) for w in self.zero_windows.values())

    def spin(self): self.rclpy.spin_once(self.node, timeout_sec=.05)

    def wait(self, future, seconds):
        until = time.monotonic()+seconds
        while not future.done() and time.monotonic() < until: self.spin()
        if not future.done(): raise Halt('nav_action_response_timeout')
        return future.result()

    def active(self, name):
        service = self.services[name]
        if not service.service_is_ready(): return False
        if name not in self.pending:
            self.pending[name] = service.call_async(self.GetState.Request())
            return False
        f = self.pending[name]
        if not f.done(): return False
        self.pending.pop(name)
        return f.result().current_state.id == 3

    def _prepare(self):
        until = time.monotonic()+35
        initialized = False; stable_since = None
        while time.monotonic() < until:
            self.spin()
            if not initialized and self.active('amcl') and self.init_pub.get_subscription_count():
                # This is the documented mock truth start, never a guessed physical initial pose.
                m = self.InitPose(); m.header.frame_id = 'map'
                m.pose.pose.position.x = 1.; m.pose.pose.position.y = 1.
                m.pose.pose.orientation.z = math.sin(.3/2); m.pose.pose.orientation.w = math.cos(.3/2)
                m.pose.covariance[0] = m.pose.covariance[7] = .05**2
                m.pose.covariance[35] = math.radians(5)**2
                self.init_pub.publish(m); initialized = True
            if not initialized: continue
            try:
                p = self.localize()
                good = math.hypot(p[0]-1, p[1]-1) < .2 and abs(math.remainder(p[2]-.3, 2*math.pi)) < .2
            except Halt:
                good = False
            stable_since = (stable_since or time.monotonic()) if good else None
            if (stable_since is not None and time.monotonic()-stable_since >= 1
                    and all(self.active(name) for name in ('controller_server','planner_server','bt_navigator'))
                    and self.client.server_is_ready()): return
        raise Halt('nav2_sim_prepare_timeout')

    def localize(self):
        now = time.monotonic()
        if any(t is None or now-t > .5 for t in (self.scan_t, self.odom_t)):
            raise Halt('nav2_sim_scan_or_odom_stale')
        try:
            t = self.buffer.lookup_transform('map', 'base_footprint', self.Time())
        except Exception as exc:
            raise Halt('nav2_sim_localization_missing') from exc
        age = self.node.get_clock().now().nanoseconds/1e9-(t.header.stamp.sec+t.header.stamp.nanosec/1e9)
        if not -1.1 <= age <= .5: raise Halt('nav2_sim_localization_stale')
        p, q = t.transform.translation, t.transform.rotation
        return finite_vector([p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))], 3)

    def require_ready(self):
        simulation_environment()
        verify_supervisor(os.environ)
        if self.ledger is not None and not self.ledger.stopped:raise Halt('previous_owned_goal_unconfirmed')
        self.spin(); self.localize()
        if not self.client.server_is_ready(): raise Halt('nav2_action_server_missing')

    def navigate(self, pose, timeout, stop):
        self.require_ready()
        self.navigations.append(tuple(pose))
        self.start_distance = self.distance
        goal = self.Goal(); goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(pose[0]), float(pose[1])
        goal.pose.pose.orientation.z = math.sin(pose[2]/2); goal.pose.pose.orientation.w = math.cos(pose[2]/2)
        self.ledger=GoalLedger();self.stopped=False
        gid=self.UUID(uuid=list(uuid.UUID(self.ledger.goal_id).bytes))
        self.pending_goal_future=self.client.send_goal_async(goal,goal_uuid=gid)
        self.ledger.bind(self.pending_goal_future)
        try:
            self.wait(self.pending_goal_future,5.)
            self.ledger._response(self.pending_goal_future)  # Idempotent if callback is queued by executor.
        except Exception:
            self.ledger.unconfirmed('acceptance_response_timeout');self.ledger.cancel()
            raise
        self.goal_handle=self.ledger.handle
        if self.ledger.state=='rejected':
            self.cancel_and_stop()
            return dict(status='rejected')
        if self.goal_handle is None:raise Halt('acceptance_unconfirmed')
        if not self.goal_handle.accepted:
            return dict(status='rejected')
        self.result_future=self.ledger.result_future
        if self.result_future is None:raise Halt('result_tracking_unconfirmed')
        until = time.monotonic()+timeout
        while not self.result_future.done():
            self.spin()
            if stop.is_set() or time.monotonic() > until:
                self.cancel_and_stop()
                return dict(status='cancelled' if stop.is_set() else 'timeout')
            self.localize()  # Data loss ends the mission, not a fabricated success.
        response = self.result_future.result()
        self.ledger._result(self.result_future)
        actual = self.localize()
        error = math.hypot(actual[0]-pose[0], actual[1]-pose[1])
        yaw_error = abs(math.remainder(actual[2]-pose[2], 2*math.pi))
        terminal_time=time.monotonic();self.reset_zero()
        while time.monotonic()-terminal_time<3.:
            self.spin()
            if self.measured_zero():break
        self.ledger.zero_confirmed=self.measured_zero()
        if not self.ledger.stopped:raise Halt('terminal_goal_but_base_zero_unconfirmed')
        return dict(status='succeeded' if response.status == 4 and error <= .15 and yaw_error <= .25 else 'failed',
                    action_status=response.status, xy_error_m=error, yaw_error_rad=yaw_error,
                    observed_odom_distance_m=self.distance-self.start_distance)

    def cancel_and_stop(self):
        self.stopped=False;self.reset_zero()
        if self.ledger is not None:self.ledger.cancel()
        for _ in range(5):
            self.stop_pub.publish(self.String(data='{"action":"stop","source":"demo_nav_sim_test"}'))
            self.spin()
        until=time.monotonic()+8.
        while time.monotonic()<until:
            self.spin()  # Includes late goal acceptance callback -> exact owned goal cancel.
            if self.ledger is not None:self.ledger.zero_confirmed=self.measured_zero()
            if self.measured_zero() and (self.ledger is None or self.ledger.stopped):
                self.stopped=True;return
        if self.ledger is not None:self.ledger.unconfirmed('terminal_or_zero_wait_timeout')
        raise Halt('nav_cancel_stop_unconfirmed')

    def close(self):
        # If unresolved, callbacks retain ownership through a bounded final drain. Never claim stopped.
        # Supervisor then cleans up its own server; that is reported separately from action/zero ACK.
        if self.node is not None and self.ledger is not None and not self.ledger.stopped:
            try:self.cancel_and_stop()
            except Halt:pass
        if self.node is not None:
            self.node.destroy_node(); self.node = None
        if self.rclpy.ok(): self.rclpy.shutdown()
