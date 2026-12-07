#!/usr/bin/env python3
"""Recognised region + depth cluster -> visible-surface grasp position CANDIDATE (L3-21 C5~C8).

Built on recycle_geometry.candidates() (unchanged): its validity/stale/calibration hold is authoritative,
and its cluster boxes must be reproduced exactly here before any point is used (fail-closed otherwise).
Not included: IK, reachability, R6 limits, gripper width, ROS, real TF. grasp_pose_certified is always False.
This module only returns a reobserve reason; it never counts retries or gives up (C7) - the behaviour
layer owns that budget (separate request).
"""
from collections import deque
import math
import numpy as np
from recycle_geometry import candidates,depth_metres,transforms

# ---- pre-recorded constants (L3-21) ----
ASSOC_IOU=.30           # region <-> cluster bbox IoU to link; two links at this level -> ambiguous
MIN_REGION_DEPTH_FILL=.50   # valid depth pixels / region pixels (transparent PET often fails: reobserve is correct)
MIN_POINTS=40
MIN_BAND_POINTS=20
TOP_Q=.98               # visible top height estimate
TOP_BAND_M=.010         # points within this of the top estimate give the plan-view centre and axis
BODY_Q=.80              # standing grasp height quantile, below roof ridge / cap (C6)
EXTENT_Q=(.02,.98)      # in-plane extent quantiles along PCA axes
YAW_MIN_RATIO=1.3       # length/width below this -> yaw undefined (C5); standing -> always undefined
TOL_ABS_M=.015;TOL_REL=.10
# user measurements (TRACK_ITEMS_MEASURED.md); pokeball height EXCLUDES the decorative ball (C6)
PRODUCTS={'coke250':dict(label='can',height=.133,cross=(.0525,.0525)),
          'pokeball_soda220':dict(label='pet',height=.170,cross=(.0528,.0528)),
          'chocoemong190':dict(label='pack',height=.118,cross=(.050,.037))}


def near(measured,expected):
    return abs(measured-expected)<=TOL_ABS_M+TOL_REL*expected


def bbox_iou(a,b):
    ix=max(0,min(a[2],b[2])-max(a[0],b[0]));iy=max(0,min(a[3],b[3])-max(a[1],b[1]));inter=ix*iy
    ua=(a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-inter
    return inter/ua if ua>0 else 0.


def clusters(depth,unit,k,t,plane,usable_mask,min_pixels=30,min_height=.015,max_height=.35,max_depth=2.):
    """Reproduces candidates() clustering to recover member pixels (same defaults and rules)."""
    z=depth_metres(depth,unit);k,t=transforms(k,t);p=np.asarray(plane,float)
    v,u=np.indices(z.shape);rays=np.stack([u,v,np.ones_like(u)],axis=-1)@np.linalg.inv(k).T
    world=(rays*z[:,:,None])@t[:3,:3].T+t[:3,3];height=world@p[:3]+p[3]
    eligible=np.asarray(usable_mask)&np.isfinite(z)&(z>.05)&(z<max_depth)&(height>=min_height)&(height<=max_height)
    remaining=eligible.copy();out=[];h,w=z.shape
    for sy,sx in zip(*np.nonzero(eligible)):
        if not remaining[sy,sx]:continue
        q=deque([(sy,sx)]);remaining[sy,sx]=False;pix=[]
        while q:
            y,x=q.popleft();pix.append((y,x))
            for yy,xx in ((y-1,x),(y+1,x),(y,x-1),(y,x+1)):
                if 0<=yy<h and 0<=xx<w and remaining[yy,xx] and abs(z[yy,xx]-z[y,x])<=.04:
                    remaining[yy,xx]=False;q.append((yy,xx))
        if len(pix)<min_pixels:continue
        yy,xx=np.array(pix).T;box=[int(xx.min()),int(yy.min()),int(xx.max()+1),int(yy.max()+1)]
        if len(pix)/((box[2]-box[0])*(box[3]-box[1]))<.3:continue
        out.append(dict(bbox_xyxy=box,yy=yy,xx=xx))
    return out,world,height,z


def plane_basis(n):
    n=np.asarray(n,float);a=np.array([1.,0,0]) if abs(n[0])<.9 else np.array([0,1.,0])
    e1=np.cross(n,a);e1/=np.linalg.norm(e1);return e1,np.cross(n,e1)


def posture(H,L,W,label_hint=None):
    """Compare visible extents with measured products; both postures checked, must be unique."""
    matches=[]
    for name,p in PRODUCTS.items():
        if label_hint is not None and p['label']!=label_hint:continue
        cmax=max(p['cross'])
        if near(H,p['height']) and L<=cmax+TOL_ABS_M+TOL_REL*cmax:matches.append((name,'standing'))
        if any(near(H,c) for c in p['cross']) and near(L,p['height']):matches.append((name,'lying'))
    kinds={m[1] for m in matches}
    return (kinds.pop() if len(kinds)==1 else None),matches


def grasp_candidates(regions,depth,unit,k,t_world_camera,plane,usable_mask,stamps,now,calibration_verified=False,label_hints=None):
    """regions: list of [x0,y0,x1,y1] or bool masks. Returns one result per region."""
    geo=candidates(depth,unit,k,t_world_camera,plane,usable_mask,stamps,now,calibration_verified)
    if not geo['valid']:return [{'decision':'hold','reason':geo['reason'],'grasp_pose_certified':False} for _ in regions]
    cl,world,height,z=clusters(depth,unit,k,t_world_camera,plane,usable_mask)
    if [c['bbox_xyxy'] for c in cl]!=[o['bbox_xyxy'] for o in geo['objects']]:raise RuntimeError('cluster reproduction mismatch')
    shape=np.asarray(depth).shape;boxes=[];masks=[]
    for r in regions:
        if isinstance(r,np.ndarray) and r.dtype==np.bool_:
            if r.shape!=shape or not r.any():raise ValueError('invalid region mask')
            ys,xs=np.nonzero(r);boxes.append([int(xs.min()),int(ys.min()),int(xs.max()+1),int(ys.max()+1)]);masks.append(r)
        else:
            b=[int(v) for v in r]
            if not (0<=b[0]<b[2]<=shape[1] and 0<=b[1]<b[3]<=shape[0]):raise ValueError('invalid region box')
            m=np.zeros(shape,bool);m[b[1]:b[3],b[0]:b[2]]=True;boxes.append(b);masks.append(m)
    links=[[i for i,c in enumerate(cl) if bbox_iou(b,c['bbox_xyxy'])>=ASSOC_IOU] for b in boxes]
    n=np.asarray(plane,float)[:3];e1,e2=plane_basis(n);hints=label_hints or [None]*len(regions);out=[]
    for ri,(b,m,link) in enumerate(zip(boxes,masks,links)):
        base=dict(region_bbox=b,grasp_pose_certified=False,from_visible_surface_only=True,yaw=None,yaw_defined=False)
        fill=float((m&np.isfinite(z)&(z>.05)).sum()/m.sum())
        if fill<MIN_REGION_DEPTH_FILL:out.append(dict(base,decision='reobserve',reason='low_depth_fill',region_depth_fill=fill));continue
        if not link:out.append(dict(base,decision='reobserve',reason='no_depth_cluster'));continue
        if len(link)>1 or sum(link[0] in other for other in links)>1:
            out.append(dict(base,decision='reobserve',reason='ambiguous_association'));continue
        c=cl[link[0]];o=geo['objects'][link[0]]
        if o['touches_frame_edge']:out.append(dict(base,decision='reobserve',reason='frame_edge',cluster_bbox=c['bbox_xyxy']));continue
        sel=m[c['yy'],c['xx']];yy,xx=c['yy'][sel],c['xx'][sel]
        if len(yy)<MIN_POINTS:out.append(dict(base,decision='reobserve',reason='too_few_points'));continue
        P=world[yy,xx];h=height[yy,xx];q=np.stack([P@e1,P@e2],1)
        top=float(np.quantile(h,TOP_Q));band=h>=top-TOP_BAND_M;qb=q[band]
        # plan-view centre = middle of the top band's extent (near-side rim points stay inside the footprint)
        centre2=(np.quantile(qb,EXTENT_Q[0],0)+np.quantile(qb,EXTENT_Q[1],0))/2
        # axis from the top band (top strip / top face) when large enough; the visible end face would tilt it
        axis_pts=qb if len(qb)>=MIN_BAND_POINTS else q
        evals,evecs=np.linalg.eigh(np.cov((axis_pts-axis_pts.mean(0)).T));major=evecs[:,1];minor=evecs[:,0]
        lo,hi=np.quantile(q@major,EXTENT_Q);L=float(hi-lo);lo2,hi2=np.quantile(q@minor,EXTENT_Q);W=float(hi2-lo2)
        kind,matches=posture(top,L,W,hints[ri])
        stats=dict(top_height_m=top,plane_length_m=L,plane_width_m=W,points=int(len(yy)),posture_matches=matches)
        if kind is None:out.append(dict(base,**stats,decision='reobserve',reason='unknown_posture'));continue
        if kind=='lying':
            # centre along the axis = middle of visible extent; across = top band median
            lo3,hi3=np.quantile(qb@minor,EXTENT_Q);along=float((lo+hi)/2);across=float((lo3+hi3)/2);centre2=major*along+minor*across
        centre=centre2[0]*e1+centre2[1]*e2-n*np.asarray(plane,float)[3]  # point on plane
        centre_world=centre+n*(top/2)
        grasp_h=float(np.quantile(h,BODY_Q)) if kind=='standing' else top/2
        res=dict(base,**stats,decision='candidate',reason='ok',posture=kind,centre_world=centre_world.tolist(),
                 grasp_point_world=(centre+n*grasp_h).tolist(),approach_direction_world=(-n).tolist())
        if kind=='lying' and L/max(W,1e-6)>=YAW_MIN_RATIO:
            axis=major[0]*e1+major[1]*e2;res.update(yaw=float(math.atan2(axis[1],axis[0])%math.pi),yaw_defined=True,
                                                     yaw_note='axis direction mod pi in world XY')
        out.append(res)
    return out
