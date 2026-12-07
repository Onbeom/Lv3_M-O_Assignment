#!/usr/bin/env python3
"""Pi-only, subscribe-only RealSense scene capture. No wheel/arm commands, no USB access.
RGB/depth timestamp pairing is explicit; no target crop/mask is invented.
"""
import argparse
from collections import deque
from datetime import datetime, timezone
import json
import platform
from pathlib import Path
import shutil
import threading
import time
import uuid

import numpy as np


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def decode(msg):
    encoding=msg.encoding.lower();raw=np.frombuffer(msg.data,dtype=np.uint8).reshape(msg.height,msg.step)
    if encoding in ('rgb8','bgr8'):
        image=raw[:,:msg.width*3].reshape(msg.height,msg.width,3).copy()
        return image if encoding=='rgb8' else image[...,::-1].copy()
    if encoding in ('16uc1','32fc1'):
        dtype=np.dtype(('>' if msg.is_bigendian else '<')+('u2' if encoding=='16uc1' else 'f4'))
        return np.ndarray((msg.height,msg.width),dtype=dtype,buffer=bytes(msg.data),strides=(msg.step,dtype.itemsize)).astype(dtype.newbyteorder('='))
    raise ValueError('unsupported image encoding: '+msg.encoding)


def pair(color, depths, infos, joints, tolerance):
    """Missing measurements are explicit. K and aligned depth are mandatory."""
    t=stamp(color)
    def nearest(messages):return min(messages,key=lambda m:abs(stamp(m)-t)) if messages else None
    depth,info,joint=nearest(depths),nearest(infos),nearest(joints)
    if depth is None or abs(stamp(depth)-t)>tolerance:return None,'depth_sync_missing'
    if info is None or abs(stamp(info)-t)>tolerance:return None,'camera_info_sync_missing'
    joint_ok=joint is not None and abs(stamp(joint)-t)<=.1
    meta=dict(rgb_stamp=t,depth_stamp=stamp(depth),depth_delta_s=stamp(depth)-t,
              sync_tolerance_s=tolerance,color_frame_id=color.header.frame_id,
              depth_frame_id=depth.header.frame_id,camera_info_stamp=stamp(info),K=list(info.k),
              source_rgb_encoding=color.encoding,source_depth_encoding=depth.encoding,
              joints_status='matched' if joint_ok else 'missing_or_outside_0.1s',
              joints=dict(zip(joint.name,joint.position)) if joint_ok else None,
              joints_stamp=stamp(joint) if joint_ok else None,target_annotation='scene_original_no_bbox_or_mask',
              tf_model_status='recorded_transform_not_validated_for_R6')
    return (color,depth,meta),None


ITEM_RE=r'[a-z][a-z0-9_]{0,31}'


class KeyViews:
    """Marks the first saved frame after each 360/n degree orbit boundary (key_view 0..n-1). Pure, no I/O."""
    def __init__(self,n=30):
        if type(n) is not int or not 1<=n<=360:raise ValueError('key view count must be int 1..360')
        self.n=n;self.next=0;self.marked=[];self.skipped=[]
    def mark(self,progress_rad):
        if type(progress_rad) not in (int,float) or not np.isfinite(progress_rad):return None
        crossed=None
        while self.next<self.n and progress_rad>=self.next*2*np.pi/self.n-1e-9:
            crossed=self.next;self.next+=1
        if crossed is None:return None
        self.skipped.extend(range(self.marked[-1]+1 if self.marked else 0,crossed))
        self.marked.append(crossed);return crossed


class Writer:
    def __init__(self,root,product,orientation,min_free_mb=500,item=None,key_views=None):
        import re
        if item is not None and not re.fullmatch(ITEM_RE,item):raise ValueError('item must match '+ITEM_RE)
        root=Path(root).expanduser();root.mkdir(parents=True,exist_ok=True)
        if shutil.disk_usage(root).free<min_free_mb*1024**2:raise OSError('insufficient free disk space')
        name=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'-'+uuid.uuid4().hex[:6]
        self.path=(root/product/item/orientation/name) if item else (root/product/orientation/name);self.path.mkdir(parents=True,exist_ok=False)
        self.manifest=(self.path/'frames.jsonl').open('w')
        self.min_free_mb=min_free_mb;self.count=0
        self.meta=dict(product=product,orientation=orientation,run_id=name,**({'item':item} if item else {}),**({'key_views':key_views} if key_views else {}),
                       split_group=name,stored_rgb='lossless RGB8 PNG',stored_depth='uint16 millimetres; invalid or >65535mm=0',
                       purpose='scene original, not isolated product images; frames from this run share split_group',
                       no_motor_commands=True)
        (self.path/'session.json').write_text(json.dumps(self.meta,indent=2))

    def save(self,color,depth,metadata):
        from PIL import Image
        if shutil.disk_usage(self.path).free<self.min_free_mb*1024**2:raise OSError('disk space below reserve')
        rgb,d=decode(color),decode(depth)
        if rgb.shape[:2]!=d.shape:raise ValueError('unaligned RGB/depth dimensions')
        encoding=depth.encoding.lower()
        mm=d.astype(np.float64)*(1000 if encoding=='32fc1' else 1)
        valid=np.isfinite(mm)&(mm>0)&(mm<=65535)
        image=np.where(valid,np.rint(mm),0).astype(np.uint16)
        name=f'{self.count:06d}'
        # compress_level=1: still lossless PNG; level 6 took 0.41 s per RGB frame on the Pi (12-04)
        Image.fromarray(rgb).save(self.path/(name+'_rgb.png'),compress_level=1)
        Image.fromarray(image).save(self.path/(name+'_depth.png'),compress_level=1)
        if encoding=='32fc1':np.save(self.path/(name+'_depth_native_m.npy'),d)
        entry=dict(metadata,id=name,depth_invalid_pixels=int((~valid).sum()),
                   depth_overflow_pixels=int((np.isfinite(mm)&(mm>65535)).sum()),
                   width=rgb.shape[1],height=rgb.shape[0])
        self.manifest.write(json.dumps(entry)+'\n');self.manifest.flush();self.count+=1

    def close(self,stats):
        errors=[]
        try:self.manifest.close()
        except Exception as exc:errors.append('manifest_close: '+repr(exc))
        summary=dict(stats,saved=self.count,manifest_close_errors=errors)
        try:(self.path/'summary.json').write_text(json.dumps(summary,indent=2))
        except Exception as exc:errors.append('summary_write: '+repr(exc))
        return errors



class RosRuntime:
    def __init__(self):
        self.node=self.executor=self.thread=self.rclpy=None
        self.spin_error=None;self.lock=threading.Lock()
        self.cache={k:deque(maxlen=12 if k!='joints' else 60) for k in ('color','depth','info','joints')}
        self.received={k:0 for k in self.cache};self.evicted={k:0 for k in self.cache}
        self.started=False

    def start(self):
        import rclpy
        from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import Image,CameraInfo,JointState
        import tf2_ros
        self.rclpy=rclpy
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO);self.started=True
        self.node=rclpy.create_node('product_capture_readonly')
        qos=QoSProfile(depth=3,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)
        def callback(key):
            def put(msg):
                with self.lock:
                    if len(self.cache[key])==self.cache[key].maxlen:self.evicted[key]+=1
                    self.cache[key].append(msg);self.received[key]+=1
            return put
        for key,typ,topic in [('color',Image,'/camera/color/image_raw'),('depth',Image,'/camera/aligned_depth_to_color/image_raw'),
                              ('info',CameraInfo,'/camera/color/camera_info'),('joints',JointState,'/joint_states')]:
            self.node.create_subscription(typ,topic,callback(key),qos)
        self.buffer=tf2_ros.Buffer();self.listener=tf2_ros.TransformListener(self.buffer,self.node)
        self.executor=rclpy.executors.SingleThreadedExecutor();self.executor.add_node(self.node)
        def spin():
            try:self.executor.spin()
            except Exception as exc:self.spin_error=repr(exc)
        self.thread=threading.Thread(target=spin,daemon=True);self.thread.start()

    def alive(self):return self.thread is not None and self.thread.is_alive() and self.spin_error is None

    def snapshot(self):
        with self.lock:return {k:list(v) for k,v in self.cache.items()}

    def transform(self,color):
        from rclpy.time import Time
        from rclpy.duration import Duration
        tf=self.buffer.lookup_transform('base_footprint',color.header.frame_id,Time.from_msg(color.header.stamp),timeout=Duration(seconds=.02))
        tr,rot=tf.transform.translation,tf.transform.rotation
        return dict(tf_status='matched',tf_stamp=stamp(tf),tf_target=tf.header.frame_id,tf_source=tf.child_frame_id,
                    translation=[tr.x,tr.y,tr.z],quaternion=[rot.x,rot.y,rot.z,rot.w])

    def counters(self):
        return dict(received=self.received,cache_evictions_including_intentionally_unsaved_frames=self.evicted,
                    bounded_cache_maxlen={k:v.maxlen for k,v in self.cache.items()},spin_error=self.spin_error)

    def close(self):
        errors=[]
        def attempt(name,fn):
            try:fn()
            except Exception as exc:errors.append(name+': '+repr(exc))
        if self.executor:attempt('executor_shutdown',lambda:self.executor.shutdown(timeout_sec=1))
        if self.thread:attempt('thread_join',lambda:self.thread.join(1))
        if self.node:attempt('destroy_node',self.node.destroy_node)
        if self.started:attempt('rclpy_shutdown',self.rclpy.try_shutdown)
        if self.thread and self.thread.is_alive():errors.append('spin_thread_still_alive')
        return errors


def run_capture(args,runtime_factory=RosRuntime,writer_factory=Writer,sleep=time.sleep):
    """Main resource lifecycle, injectable for failure-path tests without ROS."""
    runtime=writer=None
    stats=dict(skipped={},save_failures=0,tf_missing=0,storage_overruns=0,spin_failed=False,
               initialization_error=None,cleanup_errors=[])
    last_stamp=None
    try:
        writer=writer_factory(args.out,args.product,args.pose)
        print('SAVING',writer.path,flush=True)
        runtime=runtime_factory();runtime.start()
        start=time.monotonic()
        while time.monotonic()-start<args.seconds:
            if not runtime.alive():stats['spin_failed']=True;break
            tick=time.monotonic();snapshot=runtime.snapshot();reason='no_new_color'
            color=snapshot['color'][-1] if snapshot['color'] else None
            if color is not None and stamp(color)!=last_stamp:
                sample,reason=pair(color,snapshot['depth'],snapshot['info'],snapshot['joints'],args.sync_ms/1000)
                if sample:
                    color,depth,meta=sample
                    try:meta.update(runtime.transform(color))
                    except Exception as exc:
                        stats['tf_missing']+=1;meta.update(tf_status='missing_or_extrapolated',tf_error=str(exc),translation=None,quaternion=None)
                    try:writer.save(color,depth,meta)
                    except Exception as exc:
                        stats['save_failures']+=1;print('SAVE FAILED',repr(exc),flush=True);break
                    last_stamp=stamp(color)
                    if writer.count%10==0:print('saved',writer.count,flush=True)
            if reason:stats['skipped'][reason]=stats['skipped'].get(reason,0)+1
            if time.monotonic()-tick>1/args.hz:stats['storage_overruns']+=1
            sleep(max(0,1/args.hz-(time.monotonic()-tick)))
    except KeyboardInterrupt:pass
    except Exception as exc:stats['initialization_error']=repr(exc)
    finally:
        if runtime:
            if not stats['initialization_error'] and not runtime.alive():stats['spin_failed']=True
            try:stats.update(runtime.counters())
            except Exception as exc:stats['cleanup_errors'].append('counters: '+repr(exc))
            try:stats['cleanup_errors'].extend(runtime.close())
            except Exception as exc:stats['cleanup_errors'].append('runtime_close: '+repr(exc))
        if writer:
            try:stats['cleanup_errors'].extend(writer.close(stats))
            except Exception as exc:stats['cleanup_errors'].append('writer_close: '+repr(exc))
    print(json.dumps(dict(stats,saved=writer.count if writer else 0,path=str(writer.path) if writer else None)),flush=True)
    return 2 if (writer is None or writer.count==0 or stats['save_failures'] or stats['spin_failed'] or
                 stats['initialization_error'] or stats['cleanup_errors'] or stats.get('spin_error')) else 0


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--product',choices=['can','pet','pack'],required=True)
    ap.add_argument('--pose',choices=['standing','lying'],required=True)
    ap.add_argument('--out',type=Path,default=Path.home()/'product_captures')
    ap.add_argument('--seconds',type=float,default=60)
    ap.add_argument('--hz',type=float,default=2)
    ap.add_argument('--sync-ms',type=float,default=35)
    args=ap.parse_args()
    if not 0<args.hz<=2 or not 0<args.seconds<=600 or not 0<args.sync_ms<=50:ap.error('hz(0,2],seconds(0,600],sync-ms(0,50]')
    if platform.machine() not in ('aarch64','arm64','armv7l'):ap.error('run on Pi: raw RGB/depth subscription on PC can saturate Wi-Fi')
    return run_capture(args)


if __name__=='__main__':raise SystemExit(main())
