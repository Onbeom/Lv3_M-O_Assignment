"""Bounded-grid nominal camera visibility study, without hardware or pose approval."""
import hashlib
import itertools
import json
from pathlib import Path
import numpy as np
from arm_frames import motor,raw_safe
from arm_ik import LIM_R6
from camera_pose_search import K,OFFSETS,project
from nominal_urdf_fk import Tree,floor_intersection

def study(urdf,steps=17):
    tree=Tree(urdf);nearest=None;coverage={};counts={};best={};joint_counts={};joint_best={};area_counts={};area_best={}
    # Base collision box ends at x=.069 in this nominal URDF. .119 is a
    # study point 50mm ahead of it, NOT the actual measured robot footprint.
    near_points=(.119,.20,.25,.30)
    for x in near_points:coverage[str(x)]=0
    for x in (.45,.7,1.):
        counts[str(x)]=0;best[str(x)]=None
        joint_counts[str(x)]={str(n):0 for n in near_points};joint_best[str(x)]={str(n):None for n in near_points}
        area_counts[str(x)]={str(n):0 for n in near_points};area_best[str(x)]={str(n):None for n in near_points}
    tested=0
    for a,b,c in itertools.product(np.linspace(*LIM_R6[1],steps),np.linspace(*LIM_R6[2],steps),np.linspace(*LIM_R6[3],steps)):
        q=[0.,float(a),float(b),float(c)]
        if not raw_safe(motor(q,OFFSETS),OFFSETS):continue
        pos=dict(zip(('joint1','joint2','joint3','joint4'),q));t=tree.transform('camera_color_optical_frame',pos,root='base_footprint')
        if not .16<=t[2,3]<=.48 or t[0,2]<=0 or t[2,2]>=-.05:continue
        zs=[tree.transform(link,pos,root='base_footprint')[2,3] for link in ('link3','link4','link5','end_effector_link')]
        if min(zs)<.08:continue
        tested+=1
        hit=floor_intersection(t,[320,440],K)
        if hit is not None and (nearest is None or hit[0]<nearest['ground_x_m']):nearest=dict(ground_x_m=hit[0],logical=q,camera_xyz=t[:3,3].tolist())
        visible_near=[]
        for x in near_points:
            uv=project(t,[[x,y,0] for y in (-.08,.08)])
            if uv is not None and np.all((uv>=[40,40])&(uv<=[600,440])):coverage[str(x)]+=1;visible_near.append(x)
        for x in (.45,.7,1.):
            # Conservative bounding volume, encompassing all three upright products.
            points=list(itertools.product((x-.04,x+.04),(-.04,.04),(0,.17)))
            uv=project(t,points)
            if uv is None or not np.all((uv>=[40,40])&(uv<=[600,440])):continue
            counts[str(x)]+=1
            margin=min(min(v-lo,hi-v) for v,(lo,hi) in zip(q,LIM_R6))
            score=float(np.linalg.norm((uv.mean(axis=0)-[320,240])/[640,480]))+.12/(margin+.08)
            candidate=dict(score=score,logical=q,conditional_raw=motor(q,OFFSETS),object_corners_px=uv.tolist(),camera_xyz=t[:3,3].tolist(),optical_forward=t[:3,2].tolist())
            if best[str(x)] is None or score<best[str(x)]['score']:best[str(x)]=candidate
            for n in near_points:
                if n in visible_near:
                    joint_counts[str(x)][str(n)]+=1
                    old=joint_best[str(x)][str(n)]
                    if old is None or score<old['score']:joint_best[str(x)][str(n)]=candidate
                # Entire planar floor rectangle is contained in a pinhole frustum
                # if all four corners are in front and inside. No occlusion test.
                ground=[[xx,yy,0] for xx in (n,x+.04) for yy in (-.16,.16)]
                guv=project(t,ground)
                if guv is not None and np.all((guv>=[40,40])&(guv<=[600,440])):
                    area_counts[str(x)][str(n)]+=1
                    old=area_best[str(x)][str(n)]
                    if old is None or score<old['score']:area_best[str(x)][str(n)]=dict(candidate,floor_rectangle_corners_px=guv.tolist())
    return dict(execution_allowed=False,physical_pose_certified=False,urdf_sha256=hashlib.sha256(Path(urdf).read_bytes()).hexdigest(),grid_steps=steps,screened_poses=tested,near_floor_strip_halfwidth_m=.08,near_floor_strip_visibility_counts=coverage,nearest_bottom_ray_on_grid=nearest,full_3d_box_80x80x170mm_visibility_counts=counts,best_grid_candidates=best,simultaneous_product_and_strip_counts=joint_counts,simultaneous_product_and_strip_candidates=joint_best,floor_rectangle_halfwidth_m=.16,simultaneous_product_and_floor_rectangle_counts=area_counts,simultaneous_product_and_floor_rectangle_candidates=area_best,limitations=['Finite grid zero count does not prove continuous infeasibility','Near-floor strip/rectangle points are nominal examples, not a user-approved visibility requirement','Only link origins screened for floor; collision/support/cables and actual camera TF unverified','Object bounding box is conservative geometry only; texture/occlusion and lying/deformed objects unverified','Distances are virtual scenarios; orbit radius must still use actual initial depth'])

if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser();p.add_argument('--urdf',required=True);p.add_argument('--out',required=True);a=p.parse_args()
    r=study(a.urdf)
    with Path(a.out).open('x') as f:json.dump(r,f,indent=2)
    print(json.dumps({k:r[k] for k in ('screened_poses','near_floor_strip_visibility_counts','full_3d_box_80x80x170mm_visibility_counts')}))
