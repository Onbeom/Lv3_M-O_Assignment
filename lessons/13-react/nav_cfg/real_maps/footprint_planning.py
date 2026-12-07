#!/usr/bin/env python3
"""Pure SE2 fixture with current Nav2 asymmetric base footprint; no arm safety claim."""
import argparse
import heapq
import json
import math
from pathlib import Path
import time
import numpy as np
from PIL import Image
import yaml
from planning import FITS,GOALS,TAPES,BINS,to_layout,to_map,world_to_cell,cell_to_world,occupancy


def overlaps(center,angle,hx,hy,boxes):
    b=np.asarray(boxes,float).reshape(-1,4)
    if not len(b):return np.zeros(0,bool)
    d=b[:,:2]-center;c,s=math.cos(angle),math.sin(angle);ac,ass=abs(c),abs(s)
    return ((np.abs(d[:,0])<=hx*ac+hy*ass+b[:,2]) & (np.abs(d[:,1])<=hx*ass+hy*ac+b[:,3]) &
            (np.abs(d[:,0]*c+d[:,1]*s)<=hx+b[:,2]*ac+b[:,3]*ass) &
            (np.abs(-d[:,0]*s+d[:,1]*c)<=hy+b[:,2]*ass+b[:,3]*ac))


def wrap(a):return math.atan2(math.sin(a),math.cos(a))

class World:
    def __init__(self,blocked,meta,fit,with_layout=True):
        self.blocked=np.asarray(blocked,bool);self.meta=meta;self.fit=fit;self.res=meta['resolution'];self.h,self.w=self.blocked.shape
        self.pose_cache={};self.edge_cache={};self.with_layout=with_layout
        self.rects=np.array([[x,y,.1025,.1025] for x,y in TAPES]+[[x,y,.098,.123] for x,y in BINS])
    def collides(self,pose,padding=.01):
        x,y,yaw=pose;key=tuple(round(v,7) for v in (*pose,padding))
        if key in self.pose_cache:return self.pose_cache[key]
        # Nav2 footprint [-.205,.125]x[-.16,.16]: centre offset -.04, half-length .165.
        c,s=math.cos(yaw),math.sin(yaw);centre=np.array([x-.04*c,y-.04*s]);hx=.165+padding;hy=.16+padding
        extent=np.array([hx*abs(c)+hy*abs(s),hx*abs(s)+hy*abs(c)])
        lo=np.floor((centre-extent-self.meta['origin'][:2])/self.res).astype(int);hi=np.floor((centre+extent-self.meta['origin'][:2])/self.res).astype(int)
        collision=bool(np.any(lo<0) or hi[0]>=self.w or hi[1]>=self.h)
        if not collision:
            yy,xx=np.nonzero(self.blocked[lo[1]:hi[1]+1,lo[0]:hi[0]+1]);cells=np.stack([xx+lo[0],yy+lo[1]],1)
            centres=np.array(self.meta['origin'][:2])+(cells+.5)*self.res
            boxes=np.column_stack([centres,np.full((len(cells),2),self.res/2)])
            collision=bool(np.any(overlaps(centre,yaw,hx,hy,boxes)))
        if not collision and self.with_layout:
            lc=to_layout(centre,self.fit);angle=yaw+math.radians(self.fit[0]);collision=bool(np.any(overlaps(lc,angle,hx,hy,self.rects)))
        self.pose_cache[key]=collision;return collision
    def pose(self,state):
        x,y,h=state;xy=cell_to_world((x,y),self.meta);return np.array([*xy,h*math.pi/4])
    def edge_clear(self,a,b):
        key=tuple(sorted((a,b)))
        if key in self.edge_cache:return self.edge_cache[key]
        p=self.pose(a);q=self.pose(b);delta=wrap(q[2]-p[2]);distance=np.linalg.norm(q[:2]-p[:2]);n=max(1,math.ceil(distance/.02),math.ceil(abs(delta)/math.radians(5)))
        # Bound deviation between samples using maximum corner radius + half translation interval.
        margin=.01+distance/(2*n)+.275*abs(delta)/(2*n)
        clear=all(not self.collides([*(p[:2]+(q[:2]-p[:2])*i/n),p[2]+delta*i/n],margin) for i in range(n+1))
        self.edge_cache[key]=clear;return clear
    def path(self,start,goal_layout,object_layout,max_nodes=15000,timeout_s=20.):
        if self.collides(self.pose(start)):return None,'start_footprint_blocked',0
        target=np.array(goal_layout);obj=np.array(object_layout);deadline=time.monotonic()+timeout_s
        def goal(state):
            p=self.pose(state);xy=to_layout(p[:2],self.fit);yaw=p[2]+math.radians(self.fit[0]);bearing=math.atan2(obj[1]-xy[1],obj[0]-xy[0])
            return np.linalg.norm(xy-target)<=.20 and .25<=np.linalg.norm(xy-obj)<=.55 and abs(wrap(yaw-bearing))<=.40
        obj_map=to_map(obj,self.fit)
        def heuristic(state):return max(0.,np.linalg.norm(self.pose(state)[:2]-obj_map)-.55)
        heap=[(heuristic(start),0.,start)];cost={start:0.};parents={};visited=0
        while heap:
            if visited>=max_nodes or time.monotonic()>deadline:return None,'search_budget_exhausted',visited
            _,g,state=heapq.heappop(heap)
            if g!=cost.get(state):continue
            visited+=1
            if goal(state):
                trace=[state]
                while state in parents:state=parents[state];trace.append(state)
                return list(reversed(trace)),'fixture_path_found',visited
            x,y,h=state;a=h*math.pi/4;dx,dy=round(math.cos(a)),round(math.sin(a))
            neighbours=[((x,y,(h+1)%8),.08),((x,y,(h-1)%8),.08),((x+dx,y+dy,h),math.hypot(dx,dy)*self.res),((x-dx,y-dy,h),1.4*math.hypot(dx,dy)*self.res)]
            for nxt,step in neighbours:
                if not 0<=nxt[0]<self.w or not 0<=nxt[1]<self.h:continue
                ng=g+step
                if ng>=cost.get(nxt,math.inf) or not self.edge_clear(state,nxt):continue
                parents[nxt]=state;cost[nxt]=ng;heapq.heappush(heap,(ng+heuristic(nxt),ng,nxt))
        return None,'no_path_in_discrete_fixture',visited


def analyze(root,out):
    root=Path(root);out=Path(out);out.mkdir(parents=True,exist_ok=False);records=[]
    for letter in 'ABC':
        meta=yaml.safe_load((root/f'p3_{letter}.yaml').read_text());fit=FITS[letter]
        with Image.open(root/meta['image']) as im:b=occupancy(im,meta)
        world=World(b,meta,fit);cell=world_to_cell(to_map([.55,.55],fit),meta);start=(*cell,0);goals=[]
        for index,(name,xy) in enumerate(GOALS.items()):
            obj=TAPES[index] if index<3 else BINS[index-3]
            path,reason,n=world.path(start,xy,obj)
            goals.append(dict(name=name,path_found=path is not None,reason=reason,nodes=n,
                proposed_stance_map=world.pose(path[-1]).tolist() if path else None,
                trace_map=[world.pose(s).tolist() for s in path] if path else None,
                grasp_feasible_verified=False,arm_extent_verified=False,bin_observed=False))
        records.append(dict(map=letter,start_fixture_map=world.pose(start).tolist(),fit=fit,goals=goals))
    result=dict(status='pure_SE2_fixture_complete',base_footprint=[[-.205,-.16],[.125,-.16],[.125,.16],[-.205,.16]],
        arm_and_payload_included=False,live_localization_verified=False,waypoints_operational=False,ros_started=False,
        maps=records,limitations='Known raster+proposed tape/bins; approximate map-layout fit; 8 headings; sampled edges with extra displacement bound. No arm/payload envelope, real collision proof, grasp reach or carry camera evidence. Not an executable route.')
    (out/'planning.json').write_text(json.dumps(result,indent=2));print([(r['map'],[(g['name'],g['reason']) for g in r['goals']]) for r in records]);return result

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root');p.add_argument('out');a=p.parse_args();analyze(a.root,a.out)
