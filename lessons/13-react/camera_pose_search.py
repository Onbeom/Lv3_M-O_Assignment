"""Offline nominal camera-pose candidates. No ROS, devices, commands or certificates."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import numpy as np
from arm_ik import LIM_R6
from arm_frames import motor, raw_safe
from nominal_urdf_fk import Tree

OFFSETS=[.7563,.0245,.6243,.0276]
K=np.array([[605.850769,0,324.365814],[0,605.679871,245.139175],[0,0,1.]])

def project(transform, points):
    points=np.asarray(points,float)
    local=(transform[:3,:3].T@(points-transform[:3,3]).T).T
    if not np.isfinite(local).all() or np.any(local[:,2]<=.05):return None
    pixels=(K@local.T).T
    return pixels[:,:2]/pixels[:,2,None]

def search(path, distance, steps=17):
    if not .3<=distance<=1.5 or not 3<=steps<=25:raise ValueError('bounded nominal study inputs required')
    tree=Tree(path);best=[];count=0
    # Deliberate nominal scenarios, not measured initial depth or a prescribed orbit radius.
    points=[[distance,y,z] for y in (-.04,.04) for z in (0,.17)]
    for j2 in np.linspace(*LIM_R6[1],steps):
      for j3 in np.linspace(*LIM_R6[2],steps):
       for j4 in np.linspace(*LIM_R6[3],steps):
        q=[0.,float(j2),float(j3),float(j4)];raw=motor(q,OFFSETS)
        if not raw_safe(raw,OFFSETS):continue
        positions=dict(zip(('joint1','joint2','joint3','joint4'),q))
        t=tree.transform('camera_color_optical_frame',positions,root='base_footprint')
        if not .16<=t[2,3]<=.48 or t[0,2]<=0 or t[2,2]>=-.05:continue
        uv=project(t,points)
        if uv is None or np.any(uv[:,0]<40) or np.any(uv[:,0]>600) or np.any(uv[:,1]<40) or np.any(uv[:,1]>440):continue
        # Link-origin floor screen only. It is NOT a collision-mesh check.
        zs=[tree.transform(link,positions,root='base_footprint')[2,3] for link in ('link3','link4','link5','end_effector_link')]
        if min(zs)<.08:continue
        centre=uv.mean(axis=0);height=float(np.ptp(uv[:,1]));edge=min(float(uv.min()),float((np.array([640,480])-uv).min()))
        margin=min(min(x-lo,hi-x) for x,(lo,hi) in zip(q,LIM_R6))
        score=float(np.linalg.norm((centre-[320,240])/[640,480]))+.12/(margin+.08)-.001*edge
        best.append(dict(logical=q,conditional_raw=raw,score=score,camera_xyz=t[:3,3].tolist(),optical_forward=t[:3,2].tolist(),object_corners_px=uv.tolist(),object_height_px=height,minimum_link_origin_z=min(zs),joint_margin_rad=margin))
        count+=1
    best.sort(key=lambda x:x['score'])
    return dict(nominal_object_x_m=distance,feasible_screened=count,candidates=best[:3])

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--urdf',required=True);p.add_argument('--out',required=True);p.add_argument('--steps',type=int,default=17);a=p.parse_args()
    result=dict(status='nominal_camera_candidates_only',execution_allowed=False,physical_pose_certified=False,urdf_sha256=hashlib.sha256(Path(a.urdf).read_bytes()).hexdigest(),offsets_assumed=OFFSETS,camera_K_assumed=K.tolist(),studies=[search(a.urdf,d,a.steps) for d in (.45,.7,1.)],limitations=['Nominal URDF motor-to-geometry convention and wrist camera mount are not physically verified','Target locations and K are study assumptions, not current target depth or a fixed orbit radius','Only link-origin floor screen: mesh self/body/support/camera/cable collisions are NOT checked','No current start pose: earlier snapshot predates user lowering arm','No certified trajectory and no ROS or hardware execution'])
    dest=Path(a.out);dest.parent.mkdir(parents=True,exist_ok=True)
    with dest.open('x') as f:json.dump(result,f,indent=2)
    print(json.dumps(dict(status=result['status'],execution_allowed=False,screened=[x['feasible_screened'] for x in result['studies']])))

if __name__=='__main__':main()
