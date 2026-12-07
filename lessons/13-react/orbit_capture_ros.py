#!/usr/bin/env python3
"""Real ROS orbital recording adapter. Default inspect; no cmd_vel publisher.
Execution requires an independently reviewed physical R6 profile; no guessed calibration.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import time
import numpy as np
from capture_products import RosRuntime,Writer,KeyViews,ITEM_RE,pair,stamp,decode
from nominal_urdf_fk import rotation
from orbit_r6_rig import R6Rig,scan_points
from arm_frames import PROFILE,logical
from orbit_capture_model import Orbit,Snapshot
from orbit_capture_adapter import Coordinator
from stage2_guard import Stage2Guard


def matrix(tf):
    q=tf.transform.rotation;t=tf.transform.translation
    a=np.array([q.x,q.y,q.z,q.w],float)
    if not np.isfinite(a).all() or abs(np.linalg.norm(a)-1)>.001:raise ValueError('invalid TF quaternion')
    x,y,z,w=a
    r=np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
    m=np.eye(4);m[:3,:3]=r;m[:3,3]=[t.x,t.y,t.z]
    if not np.isfinite(m).all():raise ValueError('invalid TF translation')
    return m

class Target:
    """Depth/spatial/RGB continuity for ONE isolated, stationary product. No semantic labels."""
    def __init__(self,roi):self.roi=roi;self.world=None;self.hist=None;self.identity='isolated-product'
    def locate(self,rgb,depth,encoding,k,camera):
        h,w=depth.shape;k=np.asarray(k,float).reshape(3,3)
        if rgb.shape[:2]!=(h,w):raise ValueError('aligned RGB/depth shape mismatch')
        if self.world is None:
            x,y,rw,rh=self.roi
        else:
            projected=camera[:3,:3].T@(self.world-camera[:3,3])
            if projected[2]<=0:raise ValueError('target behind camera')
            uv=k@projected;u,v=uv[:2]/uv[2]
            radius=max(12,int(k[0,0]*.04/projected[2]));x,y=int(u)-radius,int(v)-radius;rw=rh=radius*2
        if min(x,y)<0 or min(rw,rh)<5 or x+rw>w or y+rh>h:raise ValueError('target ROI outside image')
        patch=depth[y:y+rh,x:x+rw].astype(float)*(1e-3 if encoding.lower()=='16uc1' else 1.)
        good=np.isfinite(patch)&(patch>.12)&(patch<3.)
        if good.sum()<25:raise ValueError('insufficient target depth')
        z=float(np.median(patch[good]));selected=good&(np.abs(patch-z)<.025)
        if selected.sum()<25 or selected.mean()<.25:raise ValueError('target depth inconsistent')
        yy,xx=np.where(selected);u=x+float(np.median(xx));v=y+float(np.median(yy))
        point=np.linalg.solve(k,[u,v,1.])*z;world=camera[:3,3]+camera[:3,:3]@point
        pixels=rgb[y:y+rh,x:x+rw][selected]
        hist=np.concatenate([np.histogram(pixels[:,i],bins=8,range=(0,256))[0] for i in range(3)]).astype(float)
        hist/=np.linalg.norm(hist)
        if self.world is None:self.world=world;self.hist=hist
        elif np.linalg.norm(world-self.world)>.08 or float(hist@self.hist)<.70:raise ValueError('target lost/changed/ambiguous')
        return point,[x,y,rw,rh]

class Runtime(RosRuntime):
    def __init__(self):super().__init__();self.extra={};self.ack_queue=[];self.publishers={}
    def start(self):
        super().start()
        from std_msgs.msg import String
        from sensor_msgs.msg import LaserScan
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        def put(key):
            def callback(msg):
                with self.lock:self.extra[key]=(msg,time.monotonic())
            return callback
        def ack(source):
            def callback(msg):
                with self.lock:
                    self.ack_queue.append((source,msg.data,time.monotonic()))
                    self.ack_queue=self.ack_queue[-64:]
            return callback
        for key,typ,topic in [('scan',LaserScan,'/scan'),('odom',Odometry,'/odom'),('arm',String,'/arm_status')]:
            self.node.create_subscription(typ,topic,put(key),qos_profile_sensor_data if key!='arm' else 10)
        for source,topic in [('base','/orbit_base_status'),('arm','/orbit_arm_status')]:self.node.create_subscription(String,topic,ack(source),10)
    def get_extra(self):
        with self.lock:return dict(self.extra)
    def acks(self):
        with self.lock:items=self.ack_queue[:];self.ack_queue.clear();return items
    def send(self,topic,data):
        from std_msgs.msg import String
        if topic not in ('/robot_task','/arm_task'):raise ValueError('forbidden actuator topic')
        if topic not in self.publishers:self.publishers[topic]=self.node.create_publisher(String,topic,10)
        self.publishers[topic].publish(String(data=json.dumps(data,allow_nan=False)))
    def tf(self,target,source,t):
        from rclpy.time import Time
        from rclpy.duration import Duration
        from tf2_ros import TransformException
        try:
            return matrix(self.buffer.lookup_transform(target,source,Time.from_msg(t),timeout=Duration(seconds=.1)))
        except TransformException as exc:
            raise ValueError('TF not yet available: '+str(exc)) from exc


CAMERA_MAX_AGE_S = .5  # same bound as Orbit.invalid; includes image processing time
TRANSIENT_SYNC = ('depth_sync_missing', 'camera_info_sync_missing')
SYNC_GAP_STOP_S = .2
SAVE_QUEUE_MAX = 3


class AsyncSaver:
    """12-04: one RGB PNG took 0.41 s on the Pi; saving inside the control loop made the next model step > 0.5 s
    ('nonmonotonic_or_stale_time') and starved the 0.3 s Pi lease. Frames are written by ONE background thread in
    order (Writer.count stays sequential); the loop only queues. A full queue skips that frame; a write error stops."""
    def __init__(self):
        from concurrent.futures import ThreadPoolExecutor
        self.pool=ThreadPoolExecutor(max_workers=1,thread_name_prefix='frame_save');self.futures=[];self.error=None
    def _reap(self):
        for f in [f for f in self.futures if f.done()]:
            self.futures.remove(f)
            if f.exception() is not None and self.error is None:self.error=repr(f.exception())
    def submit(self,fn,*args):
        self._reap()
        if self.error:raise ValueError('frame save failed: '+self.error)
        if len(self.futures)>=SAVE_QUEUE_MAX:return False
        self.futures.append(self.pool.submit(fn,*args));return True
    def close(self):
        self.pool.shutdown(wait=True);self._reap()
        return ['frame_save: '+self.error] if self.error else []


def publication_issue(rt,rig,snapshot):
    if not rt.alive():return 'ROS executor stopped'
    age=rt.node.get_clock().now().nanoseconds*1e-9-snapshot.time
    if not 0<=age<=CAMERA_MAX_AGE_S:return 'camera snapshot age %.3f s exceeds %.3f s'%(age,CAMERA_MAX_AGE_S)
    ex=rt.get_extra();now=time.monotonic()
    for key in ('scan','odom','arm'):
        if key not in ex:return key+' missing before publication'
        age=now-ex[key][1];limit=.5 if key=='arm' else .2
        if not 0<=age<=limit:return '%s receipt age %.3f s exceeds %.3f s'%(key,age,limit)
    scan=ex['scan'][0];age=rt.node.get_clock().now().nanoseconds*1e-9-stamp(scan)
    if not 0<=age<=.2:return 'scan stamp age %.3f s exceeds 0.200 s'%age
    if rig.config.get('scene_check_mode')=='operator_observed':return None
    snapshot.obstacles=scan_points(scan,rt.tf('odom',scan.header.frame_id,scan.header.stamp),rig.config)
    return None if rig.swept_clear(snapshot,0.,0.,snapshot.joints) else 'obstacle inside swept clearance'


def make_snapshot(rt,rig,target):
    cache=rt.snapshot();ex=rt.get_extra();now=time.monotonic()
    if not cache['color']:raise ValueError('RGB missing')
    color=cache['color'][-1];paired,error=pair(color,cache['depth'],cache['info'],cache['joints'],.08)
    if error:raise ValueError(error)
    color,depth,meta=paired
    if meta['joints_status']!='matched':raise ValueError('joint timestamp missing')
    if color.header.frame_id!=rig.config['camera_frame'] or depth.header.frame_id!=color.header.frame_id:raise ValueError('aligned optical frame mismatch')
    if not np.allclose(meta['K'],rig.config['camera_K'],atol=.01,rtol=0):raise ValueError('physical camera K changed')
    ros_now=rt.node.get_clock().now().nanoseconds*1e-9
    for key,msg in [('rgb',color),('depth',depth)]:
        if not 0<=ros_now-stamp(msg)<=CAMERA_MAX_AGE_S:raise ValueError(key+' stale/future stamp')
    for key in ('scan','odom','arm'):
        if key not in ex or not 0<=now-ex[key][1]<=(.5 if key=='arm' else .2):raise ValueError(key+' stale/missing receipt')
    scan,odom=ex['scan'][0],ex['odom'][0]
    for msg in (scan,odom):
        if not 0<=ros_now-stamp(msg)<=.2:raise ValueError('scan/odom stale/future stamp')
    arm=json.loads(ex['arm'][0].data)
    if arm.get('limits_profile')!=PROFILE or arm.get('limits_frame')!='logical_urdf' or arm.get('joint_state_frame')!='raw_motor' or arm.get('orbit_ready') is not True or arm.get('auto_home') is not False:
        raise ValueError('Pi R6 motion profile not ready: '+(arm.get('orbit_error') or
                         'frame/auto_home mismatch (profile=%r, frame=%r, joints=%r, auto_home=%r)' %
                         (arm.get('limits_profile'),arm.get('limits_frame'),arm.get('joint_state_frame'),arm.get('auto_home'))))
    if arm.get('orbit_profile_sha256')!=rig.config.get('_loaded_profile_sha256'):raise ValueError('Pi and recorder capture profile SHA mismatch')
    if not np.allclose(arm.get('offsets',[]),rig.config['offsets'],atol=1e-8,rtol=0):raise ValueError('Pi offsets changed')
    q=tuple(meta['joints'].get(n,float('nan')) for n in ('joint1','joint2','joint3','joint4'))
    grip=meta['joints'].get('gripper_left_joint')
    if type(grip) not in (int,float) or not math.isfinite(grip):raise ValueError('capture gripper measurement missing')
    rig.capture_contract.validate(q,rig.config['offsets'],grip)
    world='odom'
    if odom.header.frame_id!=world:raise ValueError('odom frame mismatch')
    cam=rt.tf(world,color.header.frame_id,color.header.stamp)
    base_tf=rt.tf(world,'base_footprint',color.header.stamp)
    base=(float(base_tf[0,3]),float(base_tf[1,3]),math.atan2(base_tf[1,0],base_tf[0,0]))
    point,roi=target.locate(decode(color),decode(depth),depth.encoding,meta['K'],cam)
    if rig.config.get('scene_check_mode')=='operator_observed':
        scan_points(scan,np.eye(4),rig.config)  # validate coverage; proximity isn't used in this mode
        obstacle=np.empty((0,2))
    else:
        obstacle=scan_points(scan,rt.tf(world,scan.header.frame_id,scan.header.stamp),rig.config)
    ages=dict(target=ros_now-stamp(color),depth=ros_now-stamp(depth),tf=ros_now-stamp(color),odom=ros_now-stamp(odom),scan=ros_now-stamp(scan))
    ages['joints']=abs(meta['joints_stamp']-stamp(color))
    snap=Snapshot(stamp(color),base,q,cam[:3,3],cam[:3,:3],point,target.identity,ages,obstacle)
    velocity=odom.twist.twist
    snap.base_velocity=(math.hypot(velocity.linear.x,velocity.linear.y),velocity.angular.z)
    if not np.isfinite(snap.base_velocity).all():raise ValueError('invalid measured base velocity')
    return snap,(color,depth,dict(meta,frame_profile=PROFILE,offsets=list(rig.config['offsets']),logical_joints=logical(q,rig.config['offsets']),roi=roi,base_pose=list(base),camera_to_odom=cam.tolist(),target_optical=point.tolist(),orbit_group='same_session_never_cross_split'))


class InspectDone(Exception):pass


def write_capture_provenance(writer,rig,profile_bytes,urdf_path):
    urdf=Path(urdf_path).read_bytes()
    if hashlib.sha256(urdf).hexdigest()!=rig.config['urdf_sha256']:raise ValueError('URDF changed before recording')
    writer.meta.update(orbit_control=True,no_motor_commands=False,direct_cmd_vel_publisher=False,motor_command_source='Pi robot_task/arm_task',session_state='started',training_eligible=False,frame_profile=PROFILE,
        offsets=list(rig.config['offsets']),calibration_profile_sha256=hashlib.sha256(profile_bytes).hexdigest(),urdf_sha256=rig.config['urdf_sha256'],
        # Lv3 L3-06 C2: camera extrinsics are only partly verified; 3D reconstruction/synthesis must not treat them as verified.
        camera_tf_scope=rig.config.get('camera_tf_scope','unknown'),camera_yaw_xy_verified=rig.config.get('camera_yaw_xy_verified') is True,
        measurement_quality=rig.config.get('measurement_quality'),scene_check_mode=rig.config.get('scene_check_mode','lidar_verified'))
    (writer.path/'calibration_profile.json').write_bytes(profile_bytes)
    (writer.path/'nominal_model.urdf').write_bytes(urdf)
    (writer.path/'session.json').write_text(json.dumps(writer.meta,indent=2))


PROMPT_TIMEOUT_S=120.   # Lv3 L3-15 D2: no answer in time = 'n' (arm is holding pose B ~409 mA meanwhile)


def timed_answer(prompt,timeout_s,poll,ask=input,clock=time.monotonic,sleep=time.sleep):
    """Ask in a background thread; while waiting call poll() every 0.1 s (arm-current guard).
    Returns (answer or None, reason): None on timeout / guard stop / EOF."""
    import threading
    box={}
    def run():
        try:box['a']=ask(prompt)
        except EOFError:box['eof']=True
        except Exception as exc:box['err']=repr(exc)
    threading.Thread(target=run,daemon=True).start()
    end=clock()+timeout_s
    while clock()<end:
        if 'a' in box:return box['a'],'answered'
        if 'eof' in box or 'err' in box:return None,'no_input'
        why=poll()
        if why:return None,why
        sleep(.1)
    return None,'prompt_timeout_%.0fs'%timeout_s


def depth_check_prompt(writer,latest,controller,segment,stats,ask=input,opener=None,poll=lambda:None,timeout_s=PROMPT_TIMEOUT_S,**timing):
    """Base is stopped. Show the newest RGB frame on the PC monitor and ask the operator whether the product is
    still well in view. Returns 'y' or 'n'. Records the check in stats (and the image in the run folder)."""
    import subprocess
    from PIL import Image
    path=writer.path/('depth_check_%02d.png'%segment)
    try:Image.fromarray(decode(latest[0])).save(path)
    except Exception as exc:path=None;print('화면 저장 실패: '+repr(exc),flush=True)
    if path:
        try:(opener or (lambda f:subprocess.Popen(['xdg-open',str(f)],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)))(path)
        except Exception:pass
        print('카메라 화면: '+str(path),flush=True)
    print('깊이 이탈로 정지: 시작 깊이 %.3f m, 현재 차이 > %.2f m, 진행 %.0f°.'%(controller.depth0,controller.depth_check_m,math.degrees(controller.progress)),flush=True)
    raw,why=timed_answer('제품이 화면에 잘 보이면 계속합니다. %.0f초 안에 답하세요. 계속할까요? [Y/n] '%timeout_s,timeout_s,poll,ask=ask,**timing)
    ans='y' if raw is not None and raw.strip().lower() in ('','y','yes') else 'n'
    if raw is None:print('응답 없음/정지(%s) → 종료'%why,flush=True)
    stats.setdefault('depth_checks',[]).append(dict(segment=segment,image=str(path) if path else None,progress_rad=controller.progress,depth0=controller.depth0,answer=ans,prompt_result=why))
    return ans


def continuation_preflight(controller,rig,direction,s,clear):
    """Lv3 L3-15 D1: before a continuation session run every first-start check again (raises ValueError -> run ends).
    The new start radius must be inside the profile initial_radius_range_m ([.48,.53]): that range is the premise of
    the lap simulation and of the FCL/lidar clearances."""
    problem=controller.invalid(s)
    if problem:raise ValueError('continuation: '+problem)
    if not clear(s):raise ValueError('continuation: obstacle/clearance')
    if rig.start_deviation(s.joints)>rig.START_MATCH_RAD:raise ValueError('continuation: arm differs from profile (>0.01 rad)')
    try:rig.capture_contract.check_start(direction,s.base,s.camera_origin+s.camera_rotation@s.target_camera)
    except ValueError as e:raise ValueError('continuation: '+str(e))


def finish_resources(rt,writer,coord,stats,exit_code):
    """All cleanup attempts are independent; success is decided only after cleanup."""
    errors=[]
    if coord:
        try:coord.stop('shutdown')
        except Exception as exc:errors.append('stop_cleanup: '+repr(exc))
        errors.extend('stop_send: '+str(row) for row in coord.stop_errors)
        if coord.stop_pending:errors.append('unresolved_stop_transports: '+str(sorted(coord.stop_pending)))
    try:errors.extend(rt.close() or [])
    except Exception as exc:errors.append('ROS_cleanup: '+repr(exc))
    if writer and getattr(writer,'saver',None):
        try:errors.extend(writer.saver.close())
        except Exception as exc:errors.append('frame_save_cleanup: '+repr(exc))
    if writer:
        if writer.count<=0 or stats.get('saved_while_applied_motion',0)<=0:errors.append('capture_has_zero_saved_frames')
        try:errors.extend(writer.close(dict(stats,cleanup_errors=list(errors),coordinator_events=coord.events if coord else [])) or [])
        except Exception as exc:errors.append('writer_cleanup: '+repr(exc))
    if errors:exit_code=2
    result=dict(stats,exit_code=exit_code,cleanup_errors=errors,saved_frames=writer.count if writer else 0)
    if writer:
        try:(writer.path/'completion.json').write_text(json.dumps(result,indent=2))
        except Exception as exc:
            errors.append('completion_write: '+repr(exc));exit_code=2;result['exit_code']=2
    print(json.dumps(dict(event='capture_completion',**result),ensure_ascii=False),flush=True)
    return exit_code


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--execute',action='store_true');p.add_argument('--profile');p.add_argument('--urdf')
    p.add_argument('--roi',type=lambda s:tuple(map(int,s.split(','))),help='x,y,width,height: selected product only')
    p.add_argument('--product',choices=['can','pet','pack']);p.add_argument('--orientation',choices=['standing','lying','crushed'])
    p.add_argument('--out',default='~/product_orbit_captures');p.add_argument('--seconds',type=float,default=1200.)
    p.add_argument('--direction',type=int,choices=[-1,1],default=1)
    p.add_argument('--item',help='item variant name, e.g. coke250 / coke250_nolabel (lowercase, digits, _)')
    p.add_argument('--stage2-log',default='~/product_orbit_captures/stage2_runs.jsonl',help='C7: one log per capture day (rest >=60 s, j2/j3 current +15%% stop)')
    p.add_argument('--key-views',type=int,default=30,help='mark first saved frame after each 360/N deg boundary (default 30 = every 12 deg)')
    a=p.parse_args(argv)
    import re
    if a.item is not None and not re.fullmatch(ITEM_RE,a.item):p.error('--item must match '+ITEM_RE)
    if not 1<=a.key_views<=360:p.error('--key-views must be 1..360')
    if not 0<a.seconds<=1800 or not math.isfinite(a.seconds):p.error('seconds must be (0,1800]')
    if a.execute and (not all((a.profile,a.urdf,a.roi,a.product,a.orientation,a.item)) or len(a.roi)!=4):p.error('execute needs reviewed profile/urdf/roi/product/item/orientation')
    # Validate BEFORE importing ROS or creating any publisher/recorder.
    profile_bytes=Path(a.profile).expanduser().read_bytes() if a.execute else None
    rig=R6Rig(a.urdf,json.loads(profile_bytes)) if a.execute else None
    if rig:rig.config['_loaded_profile_sha256']=hashlib.sha256(profile_bytes).hexdigest()
    if rig and rig.capture_contract.direction is not None and a.direction!=rig.capture_contract.direction:p.error('--direction must equal contract orbit_direction %d (side %s)'%(rig.capture_contract.direction,rig.capture_contract.side))
    if a.execute:
        from PIL import Image # Verify recorder dependency before any ROS task.
    guard=Stage2Guard(a.stage2_log) if a.execute else None
    if guard:
        try:guard.check_rest()
        except ValueError as e:p.error(str(e))
    rt=Runtime();writer=None;coord=None;latest=None;last_saved=-math.inf;exit_code=2;stats={'saved_while_applied_motion':0,'reason':'not_started'}
    try:
        # The capture launch starts executors after 12 s; tolerate startup
        # discovery before any motion command rather than failing after 5 s.
        rt.start();deadline=time.monotonic()+a.seconds;startup=time.monotonic()+30.
        if not a.execute:
            while time.monotonic()<startup and rt.alive():
                ex=rt.get_extra()
                if all(k in ex for k in ('scan','odom','arm')) and rt.snapshot()['color']:break
                time.sleep(.05)
            ex=rt.get_extra()
            print(json.dumps(dict(mode='inspect',actuator_publications=0,available=list(ex),arm_status=json.loads(ex['arm'][0].data) if 'arm' in ex else None,cache=rt.counters()),ensure_ascii=False,indent=2));raise InspectDone()
        target=Target(a.roi);controller=Orbit(rig,direction=a.direction,max_v=.04,max_w=.15,calibration_verified=True)
        segment=0
        def clear(snapshot):
            issue=publication_issue(rt,rig,snapshot)
            if issue:raise ValueError(issue)
            return True
        def record(s,command):
            nonlocal last_saved
            base_ack=coord.ack.get('base',({},0))[0]
            if base_ack.get('phase')!='applied' or not (abs(base_ack.get('applied_vx',0))+abs(base_ack.get('applied_wz',0))>0):return
            if abs(command['vx'])+abs(command['wz'])==0 or abs(s.base_velocity[0])+abs(s.base_velocity[1])<.001:return
            if s.time-last_saved<.2:return
            color,depth,meta=latest
            if len(writer.saver.futures)>=SAVE_QUEUE_MAX:writer.saver._reap()
            if len(writer.saver.futures)>=SAVE_QUEUE_MAX:stats['frames_skipped_save_queue_full']=stats.get('frames_skipped_save_queue_full',0)+1;return
            kv=keys.mark(command.get('progress_rad'))
            writer.saver.submit(writer.save,color,depth,dict(meta,tf_model_status='checked_against_calibrated_nominal_R6_model',command=command,session=coord.session,base_ack=base_ack,key_view=kv))
            stats['key_views_marked']=len(keys.marked);stats['key_views_skipped']=list(keys.skipped)
            if stats['saved_while_applied_motion']==0:print('원주 명령 적용·odom 운동·첫 프레임 확인: '+str(writer.path),flush=True)
            last_saved=s.time;stats['saved_while_applied_motion']+=1
        # Read-only preflight must succeed before any orbit task is issued.
        while True:
            try:
                s,latest=make_snapshot(rt,rig,target)
                problem=controller.invalid(s)
                if problem:raise ValueError(problem)
                clear(s)
                break
            except ValueError:
                if time.monotonic()>startup:raise
                time.sleep(.05)
        if rig.start_deviation(s.joints)>rig.START_MATCH_RAD:raise ValueError('present arm differs from profile measurement (>0.01 rad): re-measure profile')
        # Contract v5 (Lv3 L3-14 C1): direction / target side / initial radius checked before any /robot_task.
        rig.capture_contract.check_start(a.direction,s.base,s.camera_origin+s.camera_rotation@s.target_camera)
        writer=Writer(a.out,a.product,a.orientation,item=a.item,key_views=a.key_views);writer.saver=AsyncSaver();keys=KeyViews(a.key_views)
        writer.meta['initial_roi']=list(a.roi)
        write_capture_provenance(writer,rig,profile_bytes,a.urdf)
        while True:   # segments: a depth_check_pause may be continued by the operator (same run folder, same lap progress)
            coord=Coordinator(controller,rig.config['offsets'],rt.send,record,time.monotonic,clear,execute=True)
            # Probe handshake (12-04 fix): the Pi acks a probe once and its lease is 0.3 s, but one make_snapshot takes
            # ~0.13 s on the Pi, so the first update used to come after the 0.2 s probe window ('probe timeout').
            # Take a paired snapshot FIRST, then probe, wait (<=0.15 s) for both acks and update with that snapshot.
            pre_deadline=time.monotonic()+1.
            while True:
                try:s0,latest=make_snapshot(rt,rig,target);break
                except ValueError as exc:
                    if str(exc) not in TRANSIENT_SYNC or time.monotonic()>pre_deadline:raise
                    time.sleep(.02)
            coord.start();last_sensor=None;last_received=time.monotonic()
            print('원주 준비(probe 대기): '+str(writer.path),flush=True)
            ack_wait=time.monotonic()+.15
            while time.monotonic()<ack_wait and not all(k in coord.ack for k in ('base','arm')) and coord.state!='stopped':
                for source,data,received in rt.acks():coord.on_ack(source,json.loads(data),received)
                time.sleep(.005)
            if coord.state!='stopped':coord.update(s0);last_sensor=s0.time;last_received=time.monotonic()
            while coord.state!='stopped' and time.monotonic()<deadline:
                if not rt.alive():coord.stop('ROS executor stopped');break
                for source,data,received in rt.acks():coord.on_ack(source,json.loads(data),received)
                js=rt.snapshot()['joints']
                cur=Stage2Guard.currents(list(js[-1].name),list(js[-1].effort)) if js else None
                if cur is None:coord.stop('arm effort (j2/j3 current) missing: overlay v2 required (C7)');break
                why=guard.observe(time.monotonic(),*cur)
                if why:coord.stop(why);break
                try:s,latest=make_snapshot(rt,rig,target)
                except ValueError as exc:
                    # D435 drops ~14 % of aligned-depth frames on the Pi (measured 12-04): skip an unpaired RGB frame,
                    # stop only when no paired frame for SYNC_GAP_STOP_S (same bound as 'RGB stream stopped').
                    if str(exc) not in TRANSIENT_SYNC:raise
                    if time.monotonic()-last_received>SYNC_GAP_STOP_S:coord.stop('%s for > %.1f s'%(exc,SYNC_GAP_STOP_S));break
                    time.sleep(.02);continue
                for source,data,received in rt.acks():coord.on_ack(source,json.loads(data),received)  # acks that came in during make_snapshot
                if last_sensor!=s.time:coord.update(s);last_sensor=s.time;last_received=time.monotonic()
                elif time.monotonic()-last_received>.2:coord.stop('RGB stream stopped')
                time.sleep(.02)
            if coord.state!='stopped':coord.stop('time_limit')
            stats['reason']=coord.reason
            # Stop output and observed stop are separate facts. No further movement is sent.
            until=time.monotonic()+1.;settled=None;stats['observed_base_stop']=False
            while time.monotonic()<until and rt.alive():
                ex=rt.get_extra();item=ex.get('odom')
                if item and 0<=time.monotonic()-item[1]<=.2:
                    twist=item[0].twist.twist
                    if math.hypot(twist.linear.x,twist.linear.y)<=.005 and abs(twist.angular.z)<=.02:
                        if settled is None:settled=time.monotonic()
                        if time.monotonic()-settled>=.2:stats['observed_base_stop']=True;break
                    else:settled=None
                else:settled=None
                time.sleep(.02)
            if coord.reason!='depth_check_pause' or not stats['observed_base_stop'] or time.monotonic()>=deadline-5:break
            stats.setdefault('segment_events',[]).append(coord.events)
            def arm_poll():   # D2: keep the C7 current guard running while the operator looks
                js=rt.snapshot()['joints']
                cur=Stage2Guard.currents(list(js[-1].name),list(js[-1].effort)) if js else None
                if cur is None:return 'arm effort missing during prompt'
                return guard.observe(time.monotonic(),*cur)
            ans=depth_check_prompt(writer,latest,controller,segment,stats,poll=arm_poll)
            if ans!='y':stats['reason']='depth_check_operator_stop';break
            retry=time.monotonic()+3.
            while True:   # fresh read-only preflight before the continuation session
                try:s,latest=make_snapshot(rt,rig,target);break
                except ValueError:
                    if time.monotonic()>retry:raise
                    time.sleep(.05)
            nxt=Orbit(rig,direction=a.direction,max_v=.04,max_w=.15,calibration_verified=True,resume_progress=controller.progress)
            continuation_preflight(nxt,rig,a.direction,s,clear)   # D1: same checks as the first start, else end
            controller=nxt
            segment+=1;print('계속: 진행 %.0f° 부터 새 거리로 이어서 돈다'%math.degrees(controller.progress),flush=True)
        stats['segments']=segment+1
        exit_code=0 if coord.reason=='lap_complete' and stats['observed_base_stop'] else 2
    except InspectDone:
        exit_code=0;stats['reason']='inspect_complete'
    except KeyboardInterrupt:
        if coord:coord.stop('Ctrl+C')
        stats['reason']='Ctrl+C';exit_code=130
    except Exception as e:
        if coord:coord.stop(str(e))
        stats['reason']=str(e);print('차단/정지: '+str(e),flush=True);exit_code=2
    finally:
        if guard and coord:   # the robot was commanded: record the run (rest timer + current) even if it stopped early
            try:stats['stage2']=guard.finish(dict(item=a.item,orientation=a.orientation,reason=stats.get('reason'),run=str(writer.path) if writer else None))
            except Exception as exc:stats['stage2_log_error']=repr(exc);exit_code=2
        exit_code=finish_resources(rt,writer,coord,stats,exit_code)
    return exit_code

if __name__=='__main__':raise SystemExit(main())
