"""ROS-free depth candidates and conservative classification gate.

Visible surface points are not certified object centres or grasp poses.
No motor, ROS, model loading, or calibration inference is performed here.
"""
from collections import deque
import math
import numpy as np


def depth_metres(depth,unit):
    a=np.asarray(depth)
    if a.ndim!=2 or a.size>4_000_000:raise ValueError('invalid depth dimensions')
    if unit not in ('m','mm'):raise ValueError('explicit depth unit required')
    return a.astype(np.float64)*(0.001 if unit=='mm' else 1.)


def transforms(k,t):
    k=np.asarray(k,float);t=np.asarray(t,float)
    if k.shape!=(3,3) or t.shape!=(4,4) or not np.isfinite(k).all() or not np.isfinite(t).all():raise ValueError('nonfinite K/TF')
    if k[0,0]<=0 or k[1,1]<=0 or not np.allclose(k[2],[0,0,1]):raise ValueError('invalid optical K')
    r=t[:3,:3]
    if not np.allclose(t[3],[0,0,0,1]) or not np.allclose(r.T@r,np.eye(3),atol=1e-6) or not math.isclose(np.linalg.det(r),1.,abs_tol=1e-6):raise ValueError('TF must be rigid right-handed SE3')
    return k,t


def candidates(depth,unit,k,t_world_camera,plane,usable_mask,stamps,now,calibration_verified=False,
               min_pixels=30,min_height=.015,max_height=.35,max_depth=2.):
    if calibration_verified is not True:return {'valid':False,'reason':'unverified_calibration','objects':[]}
    if min_pixels<10 or not 0<min_height<max_height or not .1<max_depth<=5:raise ValueError('invalid candidate limits')
    if set(stamps)!= {'depth','color','info','tf'} or not math.isfinite(now) or any(not math.isfinite(v) or not 0<=now-v<=.5 for v in stamps.values()):
        return {'valid':False,'reason':'missing_or_stale_sensor','objects':[]}
    if max(stamps.values())-min(stamps.values())>.05:return {'valid':False,'reason':'sensor_time_mismatch','objects':[]}
    z=depth_metres(depth,unit);k,t=transforms(k,t_world_camera)
    mask=np.asarray(usable_mask)
    p=np.asarray(plane,float)
    if mask.shape!=z.shape or mask.dtype!=np.bool_ or p.shape!=(4,) or not np.isfinite(p).all() or not math.isclose(np.linalg.norm(p[:3]),1.,abs_tol=1e-6):raise ValueError('explicit usable mask/unit support plane required')
    v,u=np.indices(z.shape);rays=np.stack([u,v,np.ones_like(u)],axis=-1)@np.linalg.inv(k).T
    camera=rays*z[:,:,None];world=camera@t[:3,:3].T+t[:3,3]
    height=world@p[:3]+p[3]
    eligible=mask & np.isfinite(z) & (z>.05)&(z<max_depth)&(height>=min_height)&(height<=max_height)
    remaining=eligible.copy();objects=[];h,w=z.shape
    for sy,sx in zip(*np.nonzero(eligible)):
        if not remaining[sy,sx]:continue
        q=deque([(sy,sx)]);remaining[sy,sx]=False;pixels=[]
        while q:
            y,x=q.popleft();pixels.append((y,x))
            for yy,xx in ((y-1,x),(y+1,x),(y,x-1),(y,x+1)):
                if 0<=yy<h and 0<=xx<w and remaining[yy,xx] and abs(z[yy,xx]-z[y,x])<=.04:
                    remaining[yy,xx]=False;q.append((yy,xx))
        if len(pixels)<min_pixels:continue
        yy,xx=np.array(pixels).T;points=world[yy,xx];box=[int(xx.min()),int(yy.min()),int(xx.max()+1),int(yy.max()+1)]
        area=(box[2]-box[0])*(box[3]-box[1]);fill=len(pixels)/area
        if fill<.3:continue
        edge=box[0]<=2 or box[1]<=2 or box[2]>=w-2 or box[3]>=h-2
        objects.append(dict(bbox_xyxy=box,pixel_count=len(pixels),depth_fill=fill,
            visible_surface_median_world=np.median(points,axis=0).tolist(),
            visible_aabb_world=[points.min(0).tolist(),points.max(0).tolist()],
            surface_height_quantiles=np.quantile(height[yy,xx],[.1,.5,.9]).tolist(),
            optical_depth_median=float(np.median(z[yy,xx])),touches_frame_edge=edge,
            requires_reobserve=edge,grasp_pose_certified=False))
    return {'valid':True,'reason':'ok','objects':objects,'frame':'supplied world/plane',
            'note':'depth foreground clusters only; no semantic/instance correctness or true object centre guarantee'}


def classification_gate(label,quality,model_approved=False,calibration_approved=False,threshold=None):
    if model_approved is not True:return {'decision':'hold','reason':'unapproved_model'}
    if label not in ('can','pet','pack','other'):return {'decision':'hold','reason':'unknown_label'}
    if label=='other':return {'decision':'reject','reason':'non_target'}
    if calibration_approved is not True or threshold is None:return {'decision':'hold','reason':'uncalibrated_decision_score'}
    try:
        valid=math.isfinite(quality) and math.isfinite(threshold) and 0<=quality<=1 and 0<=threshold<=1
    except (TypeError,ValueError):valid=False
    if not valid:return {'decision':'hold','reason':'invalid_calibrated_score'}
    return {'decision':'accept' if quality>=threshold else 'reobserve',
            'reason':'calibrated_gate_pass' if quality>=threshold else 'low_quality'}
