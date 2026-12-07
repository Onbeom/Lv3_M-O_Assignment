#!/usr/bin/env python3
"""CPU-only scene plan with held-out deformation variants and measured product geometry."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import numpy as np
from gen_products import rotation,CLASSES

SEED=20261204
ZONES=np.array([[.8,.95],[1.15,1.43],[1.35,.79]])
HALF=.205/2
VARIANTS={'train':list(range(28)),'dev':list(range(28,34)),'holdout':list(range(34,41))}


def plan_frame(index,role,data,seed=SEED):
    if role not in VARIANTS:raise ValueError('unknown split')
    rng=np.random.default_rng([seed,index]);zones=rng.permutation(3);objects=[]
    for cls,zone in zip(CLASSES,zones):
        variant=int(rng.choice(VARIANTS[role]));lying=bool(rng.random()<.5);yaw=float(rng.uniform(-math.pi,math.pi));roll=float(rng.uniform(-math.pi,math.pi))
        transform=rotation(yaw,lying,roll);points=data[cls][variant].astype(float)@transform.T
        points[:,2]-=points[:,2].min();low=points[:,:2].min(0);high=points[:,:2].max(0)
        span=high-low
        if np.any(span>.205):raise ValueError('deformed product does not fit tape zone')
        centre=ZONES[zone]+rng.uniform(-1,1,2)*(HALF-span/2)
        translation=np.array([*(centre-(low+high)/2),-float((data[cls][variant].astype(float)@transform.T)[:,2].min())])
        world=data[cls][variant].astype(float)@transform.T+translation
        objects.append(dict(cls=cls,zone=int(zone)+1,variant=variant,state='intact' if variant==0 else 'experimental_deformation',
            lying=lying,yaw=yaw,roll=roll,rotation=transform.tolist(),translation=translation.tolist(),
            world_aabb=[world.min(0).tolist(),world.max(0).tolist()]))
    # Experimental camera targets one tape zone per scene; visibility of all three is not assumed.
    focus=ZONES[index%3];az=float(rng.uniform(-math.pi,math.pi));distance=float(rng.uniform(.4,.9));height=float(rng.uniform(.18,.35))
    eye=np.array([focus[0]+distance*math.cos(az),focus[1]+distance*math.sin(az),height]);target=np.array([*focus,.055])
    forward=target-eye;forward/=np.linalg.norm(forward);right=np.cross(forward,[0,0,1]);right/=np.linalg.norm(right);down=np.cross(forward,right)
    return dict(id=f'{index:06d}',split=role,frame_seed=[seed,index],objects=objects,camera_eye=eye.tolist(),
        optical_rotation_world=np.stack([right,down,forward],1).tolist(),camera_calibrated_R6=False,
        light_intensity=float(rng.uniform(400,1600)),floor_color=rng.uniform(.2,.8,3).tolist())


def make(meshes,out):
    meshes=Path(meshes);out=Path(out);out.mkdir(parents=True,exist_ok=False)
    data={}
    for cls in CLASSES:
        with np.load(meshes/(cls+'.npz'),allow_pickle=False) as z:data[cls]=z['points'].copy()
        if len(data[cls])!=41:raise ValueError('requires approved 41 variants per product')
    rows=[];rejected=[]
    for index in range(180):
        role='train' if index<120 else 'dev' if index<150 else 'holdout'
        try:rows.append(plan_frame(index,role,data))
        except ValueError as e:rejected.append(dict(index=index,split=role,reason=str(e)))
    meta=dict(status='planned_only',seed=SEED,frames_requested=180,frames_planned=len(rows),rejected=rejected,
        split_variants=VARIANTS,source_mesh_sha256={c:hashlib.sha256((meshes/(c+'.npz')).read_bytes()).hexdigest() for c in CLASSES},
        product_spec=json.loads((meshes/'report.json').read_text())['spec'],
        render_executed=False,training_eligible=False,coordinate_frame='nominal layout, metres',
        tape_zone_size_m=.205,limitations='Measured shapes with approximate neck/shoulders and plain appearance. Deformations render-only. Experimental camera is not actual R6. Variant holdout is not an independent product/real test.')
    (out/'scenes.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows));(out/'plan.json').write_text(json.dumps(meta,indent=2));return meta

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('meshes');p.add_argument('out');a=p.parse_args();r=make(a.meshes,a.out);print(json.dumps({k:r[k] for k in ('status','frames_requested','frames_planned','rejected')},indent=2))
