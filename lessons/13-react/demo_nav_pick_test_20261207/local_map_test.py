"""Read-only LiDAR map construction for a new TEST odom map, not A/B/C or localization truth.

Only finite valid returns carve rays. Inf/NaN/unseen remain unknown; no free-space extrapolation.
No moving robot, planner or publisher. This 2-D map cannot certify low obstacles or arm clearance.
"""
import math,json
from pathlib import Path
import numpy as np


def ray_cells(a,b):
    x,y=a;xx,yy=b;dx=abs(xx-x);dy=-abs(yy-y);sx=1 if x<xx else -1;sy=1 if y<yy else -1;e=dx+dy
    while True:
        yield x,y
        if (x,y)==(xx,yy):break
        e2=2*e
        if e2>=dy:e+=dy;x+=sx
        if e2<=dx:e+=dx;y+=sy


def build(scans,resolution=.05,size_m=8.):
    if not scans:raise ValueError('measured scan and odom<-scan transform required')
    if not .02<=resolution<=.1 or not 2<=size_m<=12:raise ValueError('bounded map configuration required')
    n=math.ceil(size_m/resolution);origin=np.array([-size_m/2,-size_m/2]);g=np.full((n,n),-1,np.int8)
    hits=set();carved=0
    for s in scans:
        t=np.asarray(s['t_odom_scan'],float)
        if t.shape!=(4,4) or not np.isfinite(t).all() or not np.allclose(t[3],[0,0,0,1]):raise ValueError('finite rigid scan transform required')
        r=t[:3,:3]
        if not np.allclose(r.T@r,np.eye(3),atol=1e-5) or not np.isclose(np.linalg.det(r),1.,atol=1e-5):raise ValueError('invalid rotation')
        lo,hi=s['range_min'],s['range_max'];inc=s['angle_increment'];start=s['angle_min']
        if not all(type(x) in (int,float) and math.isfinite(x) for x in (lo,hi,inc,start)) or not 0<lo<hi<=12 or inc==0:raise ValueError('invalid scan metadata')
        if np.max(np.abs(t[:2,3]))>20 or len(s['ranges'])>5000:raise ValueError('bounded scan extent required')
        o=t[:2,3];a=tuple(np.floor((o-origin)/resolution).astype(int))
        for i,d in enumerate(s['ranges']):
            if type(d) not in (int,float) or not math.isfinite(d) or not lo<d<hi:continue
            angle=start+i*inc;xyz=t@np.array([d*math.cos(angle),d*math.sin(angle),0,1]);b=tuple(np.floor((xyz[:2]-origin)/resolution).astype(int))
            cells=list(ray_cells(a,b))
            for x,y in cells[:-1]:
                if 0<=x<n and 0<=y<n:g[y,x]=0;carved+=1
            if 0<=b[0]<n and 0<=b[1]<n:hits.add(b)
    for x,y in hits:g[y,x]=100
    return g,dict(frame='odom',origin=[*origin,0.],resolution=resolution,source='finite_measured_lidar_rays',
        scan_count=len(scans),valid_hits=len(hits),free_cells=int((g==0).sum()),unknown_cells=int((g<0).sum()),
        physical_motion_allowed=False,low_obstacles_checked=False,full_arm_clearance_checked=False,
        localization='local_odometry_only_NOT_AMCL_NOT_arena_map',writes_existing_maps=False)


def save(root,grid,meta):
    from PIL import Image
    root=Path(root);root.mkdir(parents=True,exist_ok=False)
    pixels=np.where(grid<0,205,np.where(grid==0,254,0)).astype(np.uint8)
    Image.fromarray(np.flipud(pixels)).save(root/'local.pgm')
    # Simple YAML scalar values only; no dependency installation or unsafe object construction.
    (root/'local.yaml').write_text('image: local.pgm\nmode: trinary\nresolution: '+str(meta['resolution'])+'\norigin: '+json.dumps(meta['origin'])+'\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    (root/'evidence.json').write_text(json.dumps(meta,indent=2))
    np.save(root/'grid.npy',grid)
