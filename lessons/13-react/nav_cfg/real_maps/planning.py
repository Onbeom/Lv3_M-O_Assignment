#!/usr/bin/env python3
"""Pure A* fixture on derived SLAM rasters with proposed layout transforms/keepout."""
import argparse
from collections import Counter
import heapq
import json
import math
from pathlib import Path
import numpy as np
from PIL import Image
import yaml

# STATUS0-C approximate map->layout fits, not live calibration.
FITS={'A':(4.,.44,.32),'B':(-.5,.40,.38),'C':(.5,.38,.36)}
GOALS={'pickup1_west':(.45,.95),'pickup2_south':(1.15,1.08),'pickup3_south':(1.35,.44),
       'bin_can_proposed':(1.85,.5),'bin_pet_proposed':(1.85,1.),'bin_pack_proposed':(1.85,1.5)}
TAPES=((.8,.95),(1.15,1.43),(1.35,.79))
BINS=((2.2,.5),(2.2,1.),(2.2,1.5))


def to_layout(xy,fit):
    deg,x,y=fit;a=math.radians(deg);r=np.array([[math.cos(a),-math.sin(a)],[math.sin(a),math.cos(a)]])
    return np.asarray(xy)@r.T+[x,y]


def to_map(xy,fit):
    deg,x,y=fit;a=math.radians(deg);r=np.array([[math.cos(a),-math.sin(a)],[math.sin(a),math.cos(a)]])
    return (np.asarray(xy)-[x,y])@r


def cell_to_world(cell,meta):
    return np.asarray(meta['origin'][:2])+(np.asarray(cell)+.5)*meta['resolution']


def world_to_cell(xy,meta):
    return tuple(np.floor((np.asarray(xy)-meta['origin'][:2])/meta['resolution']).astype(int))


def occupancy(image,meta):
    pixels=np.asarray(image)
    if pixels.ndim!=2 or meta['mode']!='trinary' or meta['negate']!=0 or meta['origin'][2]!=0:raise ValueError('unsupported map contract')
    occ=1.-pixels.astype(float)/255.
    # Unknown and occupied are both blocked. Flip once to ROS bottom-left origin.
    return np.flipud(occ>meta['free_thresh'])


def inflate(blocked,radius,resolution):
    if not math.isfinite(radius) or radius<=0:raise ValueError('positive fixture radius')
    h,w=blocked.shape;result=blocked.copy();n=math.ceil((radius+resolution*math.sqrt(2)/2)/resolution)
    # Raster cell squares, not point obstacles; conservatively add half diagonal.
    for dy in range(-n,n+1):
        for dx in range(-n,n+1):
            if math.hypot(dx,dy)*resolution>radius+resolution*math.sqrt(2)/2:continue
            for y,x in zip(*np.nonzero(blocked)):
                yy,xx=y+dy,x+dx
                if 0<=yy<h and 0<=xx<w:result[yy,xx]=True
    # Exterior of raster is also unknown/blocked.
    margin=math.ceil(radius/resolution);result[:margin]=True;result[-margin:]=True;result[:,:margin]=True;result[:,-margin:]=True
    return result


def astar(blocked,start,goal):
    h,w=blocked.shape
    def free(c):return 0<=c[0]<w and 0<=c[1]<h and not blocked[c[1],c[0]]
    if not free(start) or not free(goal):return None
    heap=[(math.dist(start,goal),0.,start)];cost={start:0.};parents={}
    while heap:
        _,g,c=heapq.heappop(heap)
        if g!=cost.get(c):continue
        if c==goal:
            path=[c]
            while c in parents:c=parents[c];path.append(c)
            return list(reversed(path))
        # Four-connected edges avoid diagonal corner cutting.
        for dx,dy in ((1,0),(-1,0),(0,1),(0,-1)):
            nxt=(c[0]+dx,c[1]+dy);ng=g+1
            if free(nxt) and ng<cost.get(nxt,math.inf):cost[nxt]=ng;parents[nxt]=c;heapq.heappush(heap,(ng+math.dist(nxt,goal),ng,nxt))
    return None


def analyze(root,out,radius=.265):
    root=Path(root);out=Path(out);out.mkdir(parents=True,exist_ok=False);records=[]
    for letter in 'ABC':
        meta=yaml.safe_load((root/f'p3_{letter}.yaml').read_text());fit=FITS[letter]
        with Image.open(root/meta['image']) as im:blocked=occupancy(im,meta)
        unknown_count=int(blocked.sum());h,w=blocked.shape
        for y in range(h):
            for x in range(w):
                lx,ly=to_layout(cell_to_world((x,y),meta),fit)
                # Conservative cell-intersection expansion, then robot radius inflation.
                pad=meta['resolution']*math.sqrt(2)/2
                if any(abs(lx-a)<=.1025+pad and abs(ly-b)<=.1025+pad for a,b in TAPES) or any(abs(lx-a)<=.098+pad and abs(ly-b)<=.123+pad for a,b in BINS):blocked[y,x]=True
        expanded=inflate(blocked,radius,meta['resolution']);start=world_to_cell(to_map([.55,.55],fit),meta)
        goals=[]
        for name,xy in GOALS.items():
            target=to_map(xy,fit);end=world_to_cell(target,meta);path=astar(expanded,start,end)
            goals.append(dict(name=name,layout_xy=xy,map_xy=target.tolist(),goal_cell=end,
                path_found=path is not None,path_map=[cell_to_world(p,meta).tolist() for p in path] if path else None,
                operational_verified=False,bin_observed=False))
        records.append(dict(map=letter,fit_degrees_dx_dy=fit,source_blocked_cells=unknown_count,start_layout=[.55,.55],goals=goals))
    record=dict(status='fixture_complete',fixture_enclosing_radius_m=radius,real_envelope_verified=False,live_localization_verified=False,base_footprint_reference=[[-.205,-.16],[.125,-.16],[.125,.16],[-.205,.16]],
        maps=records,limitations='Approximate STATUS map/layout fits, proposed goals/bins. Four-connected grid reachability only; no controller, collision proof, carry-camera evidence or real bin installation confirmation.')
    (out/'planning.json').write_text(json.dumps(record,indent=2,default=lambda v:int(v) if isinstance(v,np.integer) else v))
    print([(r['map'],[(g['name'],g['path_found']) for g in r['goals']]) for r in records]);return record

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root');p.add_argument('out');a=p.parse_args();analyze(a.root,a.out)
