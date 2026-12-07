#!/usr/bin/env python3
"""NEW TEST fixed-arm unloaded Nav2 bridge. No PC cmd_vel publisher, no arm commands.

Requires a separate reviewer-written, source-bound single-run permit. None exists by default.
A permit cannot replace actual bootstrap, envelope, fresh map or low/high obstacle inspection.
Only the Pi's unchanged orbit_probe/orbit_twist/orbit_stop protocol is used for base output.
"""
import argparse,hashlib,json,math,os,re,time,uuid
from pathlib import Path
from evidence_protocol_test import Challenges
from live_gate_test import FixedArmGate,safe_path,command_clearance,vec
from nav_goal_ledger import GoalLedger

HERE=Path(__file__).resolve().parent


def load_permit(path):
    d=json.loads(Path(path).read_text());now=time.time()
    if (d.get('approved') is not True or d.get('scope')!='single_fixed_arm_unloaded_nav_test' or
        not d.get('review_thread') or not d.get('review_turn') or not now<d.get('expires_unix',0)<=now+900):
        raise ValueError('separate_current_source_bound_review_permit_required')
    if not re.fullmatch('demo_live_[a-f0-9]{8}',d.get('namespace','')):raise ValueError('invalid_test_namespace')
    for k in ('boot_id','evidence_instance','evidence_code_sha256','pi_exec_sha256','pi_protocol_sha256','envelope_evidence_sha256','scene_sha256','arm_producer_sha256'):
        if not isinstance(d.get(k),str) or not d[k]:raise ValueError('missing_measured_binding_'+k)
    for k in ('low_obstacles_cleared','upper_obstacles_cleared','empty_load_confirmed','full_envelope_reviewed','startup_hold_reviewed'):
        if d.get(k) is not True:raise ValueError('unverified_physical_condition_'+k)
    vec(d.get('raw_hold'),4);vec(d.get('offsets'),4);vec([d.get('gripper')],1)
    radius=d.get('footprint_radius_m')
    if type(radius) not in (float,int) or not math.isfinite(radius) or not .30<=radius<=1.:raise ValueError('invalid_full_robot_radius')
    sources=d.get('source_sha256')
    if not isinstance(sources,dict) or not {'live_base_bridge_test.py','live_gate_test.py','evidence_protocol_test.py','nav_goal_ledger.py','mission_test.py'}.issubset(sources):raise ValueError('source_manifest_required')
    for name,digest in sources.items():
        p=(HERE/name).resolve()
        if p.parent!=HERE or hashlib.sha256(p.read_bytes()).hexdigest()!=digest:raise ValueError('source_changed_'+name)
    if not re.fullmatch('[a-f0-9]{32}',d.get('permit_id','')):raise ValueError('review_bound_permit_id_required')
    delay=d.get('measured_stop_delay_s')
    if type(delay) not in (int,float) or not math.isfinite(delay) or not .3<=delay<=.8 or not d.get('stop_bound_evidence_sha256'):
        raise ValueError('separately_measured_stop_bound_required')
    return d


def consume_attempt(permit,root=None):
    root=HERE/'live_attempts' if root is None else Path(root)
    root.mkdir(exist_ok=True,parents=True)
    marker=root/(permit['permit_id']+'.once')
    record=dict(permit_id=permit['permit_id'],review_turn=permit['review_turn'],boot_id=permit['boot_id'],started_unix=time.time(),
      scope=permit['scope'],source_manifest_sha256=hashlib.sha256(json.dumps(permit['source_sha256'],sort_keys=True).encode()).hexdigest())
    with marker.open('x') as f:json.dump(record,f,indent=2)
    return marker


class LiveNav:
    def __init__(self,permit,out):
        if os.environ.get('ROS_DOMAIN_ID')!='23':raise ValueError('actual_test_requires_explicit_domain23')
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from std_msgs.msg import String
        from geometry_msgs.msg import TwistStamped
        from nav_msgs.msg import OccupancyGrid,Path as NavPath
        from nav2_msgs.action import NavigateToPose
        from rclpy.action import ActionClient
        import numpy as np
        self.rclpy=rclpy;self.String=String;self.NP=np;self.NavigateToPose=NavigateToPose
        self.p=permit;self.out=Path(out);self.out.mkdir(parents=True,exist_ok=False)
        self.scope='/'+permit['namespace'];self.session=uuid.uuid4().hex;self.seq=0
        self.ledger=None;self.probed=False;self.last_ack=None;self.ack_seq=-1;self.cmd=None;self.failure=None;self.pins={}
        self.evidence=None;self.path=None;self.grid=None;self.last_challenge=0.;self.events=[];self.last_sent=0.;self.goal_stamp=None;self.goal_pose=None;self.path_generation=0;self.grid_generation=0;self.path_cache=None;self.progress=None;self.grid_geometry=None
        self.challenges=Challenges(permit['boot_id'],permit['evidence_instance'])
        self.gate=FixedArmGate(permit['raw_hold'],permit['offsets'],permit['gripper'])
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.node=rclpy.create_node('bridge_mission',namespace=self.scope,enable_rosout=False,start_parameter_services=False)
        self.pub=self.node.create_publisher(String,'/robot_task',10)
        self.qpub=self.node.create_publisher(String,self.scope+'/challenge',10)
        self.node.create_subscription(String,self.scope+'/state',self.on_state,10)
        self.node.create_subscription(String,'/orbit_base_status',self.on_ack,10)
        self.node.create_subscription(TwistStamped,self.scope+'/nav_cmd_vel',self.on_cmd,10)
        self.node.create_subscription(NavPath,self.scope+'/plan',self.on_path,10)
        self.node.create_subscription(OccupancyGrid,self.scope+'/global_costmap/costmap',self.on_grid,qos_profile_sensor_data)
        self.client=ActionClient(self.node,NavigateToPose,self.scope+'/navigate_to_pose')
    def event(self,kind,**data):
        self.events.append(dict(t=time.monotonic(),kind=kind,**data))
    def fail(self,reason):
        if self.failure is None:self.failure=reason;self.event('locked',reason=reason)
        if self.ledger:self.ledger.cancel()
    def on_state(self,msg):
        now=time.monotonic()
        try:
            d=json.loads(msg.data)
            if d.get('code_sha256')!=self.p['evidence_code_sha256']:raise ValueError('Pi_evidence_code_changed')
            sent=self.challenges.sent.get(d.get('nonce'))
            accepted=self.challenges.accept(d,now)
            if accepted['sensors']['arm']['data']['test_status_source']['wrapper_sha256']!=self.p['arm_producer_sha256']:raise ValueError('ARM_producer_changed')
            self.evidence=self.gate.inspect(accepted,sent,now)
        except (ValueError,TypeError,KeyError,AttributeError) as e:self.fail('evidence:'+str(e))
    def on_ack(self,msg):
        try:
            d=json.loads(msg.data)
            if d.get('session')!=self.session:return
            if type(d.get('status_seq')) is not int or d['status_seq']<=self.ack_seq:return
            if type(d.get('seq')) is not int or not max(0,self.seq-2)<=d['seq']<=self.seq:raise ValueError('bad_ACK_sequence')
            if d.get('phase') not in ('probe','accepted','stopped_output'):raise ValueError('Pi_rejected_or_session_lost')
            self.last_ack=(d,time.monotonic());self.ack_seq=d['status_seq']
        except (ValueError,TypeError,AttributeError) as e:self.fail('base_ACK:'+str(e))
    def on_cmd(self,msg):
        try:
            now=self.node.get_clock().now().nanoseconds/1e9;stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
            v,w=vec([msg.twist.linear.x,msg.twist.angular.z],2)
            if not 0<=now-stamp<=.2 or v<0:raise ValueError('stale_or_reverse_Nav2_command')
            k=min(1.,.04/max(abs(v),1e-9),.15/max(abs(w),1e-9))
            self.cmd=(v*k,w*k,time.monotonic())
        except (ValueError,TypeError) as e:self.fail(str(e))
    def on_path(self,msg):
        if self.goal_stamp is None:return
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        if msg.header.frame_id!='odom' or stamp<self.goal_stamp:self.fail('path_frame_or_generation_changed');return
        p=[(x.pose.position.x,x.pose.position.y) for x in msg.poses]
        if not p or math.dist(p[-1],self.goal_pose[:2])>.15:self.fail('path_goal_binding_mismatch');return
        self.path=(p,time.monotonic());self.path_generation+=1;self.path_cache=None
    def on_grid(self,msg):
        try:
            now=self.node.get_clock().now().nanoseconds/1e9;stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
            q=msg.info.origin.orientation
            if msg.header.frame_id!='odom' or (q.x,q.y,q.z,q.w)!=(0.,0.,0.,1.) or not 0<=now-stamp<=.3:raise ValueError('costmap_source_frame_or_age')
            if not 1<=msg.info.width<=600 or not 1<=msg.info.height<=600 or not .02<=msg.info.resolution<=.1:raise ValueError('costmap_geometry_bounds')
            origin=vec([msg.info.origin.position.x,msg.info.origin.position.y],2)
            geometry=(msg.info.width,msg.info.height,msg.info.resolution,*origin)
            if self.grid_geometry is not None and geometry!=self.grid_geometry:raise ValueError('map_geometry_generation_reset')
            if self.grid is not None and stamp<=self.grid[4]:raise ValueError('costmap_stamp_replay_or_reset')
            g=self.NP.asarray(msg.data,dtype=self.NP.int16).reshape(msg.info.height,msg.info.width).copy()
            self.grid_geometry=geometry;self.grid=(g,origin,float(msg.info.resolution),time.monotonic(),stamp)
            self.grid_generation+=1;self.path_cache=None
        except (ValueError,TypeError) as e:self.fail(str(e))
    def graph(self):
        expected={self.scope+'/state':('evidence',self.scope),'/orbit_base_status':('pi_exec','/'),
                  self.scope+'/nav_cmd_vel':('velocity_smoother',self.scope),'/cmd_vel':('pi_exec','/'),
                  '/robot_task':('bridge_mission',self.scope)}
        for topic,(name,ns) in expected.items():
            infos=self.node.get_publishers_info_by_topic(topic)
            if len(infos)!=1 or (infos[0].node_name,infos[0].node_namespace)!=(name,ns):raise ValueError('exclusive_endpoint_missing_or_competing:'+topic)
            gid=bytes(infos[0].endpoint_gid).hex()
            if topic in self.pins and self.pins[topic]!=gid:raise ValueError('endpoint_changed:'+topic)
            self.pins[topic]=gid
        if self.node.get_publishers_info_by_topic('/arm_task'):raise ValueError('foreign_arm_task_publisher')
    def send(self,action,**fields):
        self.seq+=1
        self.pub.publish(self.String(data=json.dumps(dict(action=action,session=self.session,seq=self.seq,lease_s=.3,**fields),allow_nan=False)))
    def publication_guard(self,generation=None):
        now=time.monotonic();ros=self.node.get_clock().now().nanoseconds/1e9
        if self.failure or time.time()>self.p['expires_unix']:raise ValueError('locked_or_permit_expired')
        self.challenges.current(now);self.graph()
        if self.evidence is None or self.gate.locked:raise ValueError('current_measured_pose_required')
        if self.last_ack is None or now-self.last_ack[1]>.2:raise ValueError('Pi_base_ACK_stale')
        if generation is not None:
            if generation!=(self.challenges.seq,self.path_generation,self.grid_generation,self.cmd):raise ValueError('input_generation_changed_before_publication')
            if self.cmd is None or now-self.cmd[2]>.2:raise ValueError('Nav2_command_expired_before_publication')
            if self.grid is None or now-self.grid[3]>.3 or not 0<=ros-self.grid[4]<=.3:raise ValueError('costmap_expired_before_publication')
            if self.ledger is None or self.ledger.state!='accepted' or self.ledger.cancel_requested or self.ledger.terminal_known:raise ValueError('no_active_owned_goal')
    def tick(self,motion=False):
        now=time.monotonic()
        if now-self.last_challenge>=.09:
            self.qpub.publish(self.String(data=json.dumps(self.challenges.request(now))));self.last_challenge=now
        self.rclpy.spin_once(self.node,timeout_sec=.015)
        if self.failure:raise ValueError(self.failure)
        if not self.probed:return
        self.publication_guard()
        v=w=0.;generation=None
        active=(self.ledger is not None and self.ledger.state=='accepted' and not self.ledger.cancel_requested and not self.ledger.terminal_known)
        if motion and active and self.cmd is not None:
            v,w,ct=self.cmd
            if time.monotonic()-ct>.2:raise ValueError('Nav2_command_stale')
            if abs(v)+abs(w)>1e-6:
                if self.path is None or self.grid is None:raise ValueError('fresh_path_and_costmap_required')
                generation=(self.challenges.seq,self.path_generation,self.grid_generation,self.cmd)
                began=time.monotonic();cache_key=(self.path_generation,self.grid_generation)
                if self.path_cache!=cache_key:
                    if not safe_path(self.grid[0],self.grid[1],self.grid[2],self.path[0],self.p['footprint_radius_m']):raise ValueError('full_swept_path_not_free')
                    self.path_cache=cache_key
                clearance=command_clearance(self.grid[0],self.grid[1],self.grid[2],self.path[0],self.evidence['pose'],v,w,
                    self.evidence['vx'],self.evidence['wz'],self.p['footprint_radius_m'],self.p['measured_stop_delay_s'],self.progress)
                if time.monotonic()-began>.05:raise ValueError('geometry_computation_exceeded_bounded_budget')
                self.progress=clearance['progress']
        if time.monotonic()-self.last_sent>=.09:
            # Re-check SAME observation/map/goal/command generation after potentially heavy geometry calculation.
            self.publication_guard(generation)
            self.send('orbit_twist',vx=v,wz=w);self.last_sent=time.monotonic()
    def measured_zero_current(self):
        try:self.challenges.current(time.monotonic())
        except ValueError:return False
        return self.gate.zero_confirmed(time.monotonic())
    def acquire(self):
        until=time.monotonic()+3.
        while self.evidence is None and time.monotonic()<until:self.tick()
        if self.evidence is None:raise ValueError('no_current_evidence')
        self.graph();self.send('orbit_probe');sent=time.monotonic()
        while self.last_ack is None and time.monotonic()-sent<.15:self.tick()
        if self.last_ack is None or self.last_ack[0].get('phase')!='probe':raise ValueError('base_probe_unconfirmed')
        self.probed=True;self.gate.start_zero(time.monotonic())
        until=time.monotonic()+2.
        while not self.measured_zero_current() and time.monotonic()<until:self.tick()
        if not self.measured_zero_current():raise ValueError('initial_measured_zero_not_confirmed')
        self.event('acquired',boot=self.p['boot_id'],pins=self.pins,raw=self.evidence['raw'])
    def navigate(self,goal,timeout=180.):
        if self.ledger is not None:raise ValueError('single_goal_only_no_retry')
        if not self.measured_zero_current():raise ValueError('measured_start_zero_required')
        from unique_identifier_msgs.msg import UUID
        g=self.NavigateToPose.Goal();g.pose.header.frame_id='odom';g.pose.header.stamp=self.node.get_clock().now().to_msg()
        x,y,yaw=vec(goal,3);g.pose.pose.position.x=x;g.pose.pose.position.y=y
        g.pose.pose.orientation.z=math.sin(yaw/2);g.pose.pose.orientation.w=math.cos(yaw/2)
        if not self.client.server_is_ready():raise ValueError('scoped_Nav2_server_missing')
        self.path=None;self.goal_pose=(x,y,yaw);self.goal_stamp=g.pose.header.stamp.sec+g.pose.header.stamp.nanosec/1e9
        self.ledger=GoalLedger();future=self.client.send_goal_async(g,goal_uuid=UUID(uuid=list(bytes.fromhex(self.ledger.goal_id))));self.ledger.bind(future)
        self.event('actual_nav_goal',goal=list(goal),goal_id=self.ledger.goal_id)
        until=time.monotonic()+timeout
        while not self.ledger.terminal_known and time.monotonic()<until:self.tick(motion=True)
        if not self.ledger.terminal_known:raise ValueError('Nav2_goal_timeout')
        pose=self.evidence['pose'];xy_error=math.dist(pose[:2],(x,y));yaw_error=abs(math.remainder(pose[2]-yaw,2*math.pi))
        self.event('Nav2_terminal',status=self.ledger.terminal_status,xy_error_m=xy_error,yaw_error_rad=yaw_error)
        if self.ledger.terminal_status!=4 or xy_error>.15 or yaw_error>.25:raise ValueError('actual_arrival_not_confirmed')
        return True
    def close(self):
        cleanup_errors=[];stop_sent=False;confirmed=False
        try:
            try:
                if self.ledger:self.ledger.cancel()
            except Exception as e:cleanup_errors.append('cancel:'+repr(e))
            self.gate.start_zero(time.monotonic())
            if self.probed:
                try:self.send('orbit_stop');stop_sent=True
                except Exception as e:cleanup_errors.append('stop_publication:'+repr(e))
            until=time.monotonic()+2.
            while time.monotonic()<until:
                now=time.monotonic()
                if now-self.last_challenge>=.09 and not self.challenges.locked:
                    try:
                        self.qpub.publish(self.String(data=json.dumps(self.challenges.request(now))));self.last_challenge=now
                    except Exception as e:cleanup_errors.append('challenge:'+repr(e))
                # Action callbacks MUST drain even when evidence/request is locked or publication fails.
                try:self.rclpy.spin_once(self.node,timeout_sec=.03)
                except Exception as e:cleanup_errors.append('action_drain:'+repr(e));break
                if self.measured_zero_current() and (self.ledger is None or self.ledger.terminal_known):break
            confirmed=stop_sent and self.measured_zero_current() and (self.ledger is None or self.ledger.terminal_known)
        finally:
            self.event('stop_result',confirmed=confirmed,note='Pi_output_ACK_alone_is_not_measured_zero')
            try:self.node.destroy_node()
            except Exception as e:cleanup_errors.append('destroy_node:'+repr(e))
            try:self.rclpy.shutdown()
            except Exception as e:cleanup_errors.append('shutdown:'+repr(e))
            report=dict(events=self.events,physical_navigation_requested=bool(self.ledger),physical_pick=False,
               stop_confirmed=confirmed,failure=self.failure,cleanup_errors=cleanup_errors)
            (self.out/'live_result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
        return confirmed and not cleanup_errors


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--permit',required=True);p.add_argument('--scene',required=True);p.add_argument('--text',required=True);p.add_argument('--out',required=True)
    a=p.parse_args();permit=load_permit(a.permit);scene_path=Path(a.scene)
    if hashlib.sha256(scene_path.read_bytes()).hexdigest()!=permit['scene_sha256']:raise SystemExit('measured_scene_changed')
    scene=json.loads(scene_path.read_text())
    if scene.get('source')!='fresh_measured_local_odom_map' or scene.get('frame')!='odom':raise SystemExit('measured_odom_scene_required')
    from mission_test import plan_with_ollama
    plan,planner=plan_with_ollama(a.text,scene['zones'])
    if len(plan['zones'])!=1:raise SystemExit('reviewed_test_is_single_goal_only')
    consume_attempt(permit)
    nav=LiveNav(permit,a.out)
    try:
        nav.event('actual_LLM_plan',plan=plan,planner=planner)
        nav.acquire();nav.navigate(scene['zones'][plan['zones'][0]])
        nav.event('pick_not_executed',reason='separate_arm_transition_and_grasp_review_required',requested=plan['pick'])
    except BaseException as e:nav.fail(type(e).__name__+':'+str(e))
    finally:
        confirmed=nav.close()
    return 0 if confirmed and nav.failure is None else 1
if __name__=='__main__':raise SystemExit(main())
