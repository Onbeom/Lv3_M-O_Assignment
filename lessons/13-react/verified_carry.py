"""ROS-free return-path lock: traversed centres AND camera-cleared whole swept envelope.

A conservative enclosing disk covers base, arm and held object at every yaw.
No navigation goal, velocity or motor command is published by this module.
"""
import math
import time
import numpy as np


def point_segment_distance(p,a,b):
    p,a,b=np.asarray(p,float),np.asarray(a,float),np.asarray(b,float);delta=b-a
    t=np.clip(np.dot(p-a,delta)/np.dot(delta,delta),0,1) if np.dot(delta,delta)>0 else 0.
    return float(np.linalg.norm(p-(a+t*delta)))


class VerifiedCarry:
    def __init__(self,map_revision,resolution=.05,clock=time.monotonic,evidence_ttl=30.,pose_ttl=.5):
        if not map_revision or not math.isfinite(resolution) or not .01<=resolution<=.1:raise ValueError('explicit map revision/resolution required')
        if not all(math.isfinite(v) and v>0 for v in (evidence_ttl,pose_ttl)):raise ValueError('positive time limits required')
        self.clock=clock;self.evidence_ttl=evidence_ttl;self.pose_ttl=pose_ttl;self.pose_stamp=None;self.history_stamps=[]
        self.revision=map_revision;self.resolution=resolution;self.history=[];self.clear={};self.blocked={};self.locked=None

    def validate_stamp(self,stamp,ttl):
        now=self.clock()
        if stamp is None or not math.isfinite(stamp) or not math.isfinite(now) or not 0<=now-stamp<=ttl:raise ValueError('stale or future observation')
        return stamp

    def fresh_cells(self):
        now=self.clock()
        return {c for c,t in self.clear.items() if 0<=now-t<=self.evidence_ttl}

    def current_pose_fresh(self):
        try:self.validate_stamp(self.pose_stamp,self.pose_ttl);return True
        except (TypeError,ValueError):return False

    def check_revision(self,revision):
        if revision!=self.revision:raise ValueError('map/localization revision changed; evidence invalid')

    def record_traversed_pose(self,xy,revision,observed_position=False,stamp=None):
        self.check_revision(revision);self.validate_stamp(stamp,self.pose_ttl);xy=np.asarray(xy,float)
        if xy.shape!=(2,) or not np.isfinite(xy).all() or observed_position is not True:raise ValueError('actual observed pose required')
        if self.locked is not None:raise ValueError('cannot rewrite pre-pick history while carrying')
        if self.history and np.linalg.norm(xy-self.history[-1])>.15:raise ValueError('pose jump; missing traversed segment')
        if self.pose_stamp is not None and stamp<self.pose_stamp:raise ValueError('out of order pose')
        self.history.append(xy.copy());self.history_stamps.append(stamp);self.pose_stamp=stamp

    def camera_clear(self,cells,stamp,revision,calibration_verified=False,full_ground_visibility=False):
        self.check_revision(revision)
        self.validate_stamp(stamp,self.evidence_ttl)
        if calibration_verified is not True or full_ground_visibility is not True:raise ValueError('verified camera ground evidence required')
        for cell in cells:
            if len(cell)!=2 or not all(isinstance(x,(int,np.integer)) for x in cell):raise ValueError('integer world-grid cell required')
            key=tuple(int(x) for x in cell)
            # Older free observations cannot erase a newer obstacle.
            if stamp>self.blocked.get(key,-math.inf):self.clear[key]=max(stamp,self.clear.get(key,-math.inf))

    def invalidate(self,cells,stamp,revision):
        self.check_revision(revision)
        self.validate_stamp(stamp,self.evidence_ttl)
        for c in cells:
            if len(c)!=2 or not all(isinstance(x,(int,np.integer)) for x in c):raise ValueError('integer obstacle cell required')
            key=tuple(c);self.blocked[key]=max(stamp,self.blocked.get(key,-math.inf))
            if self.clear.get(key,-math.inf)<=stamp:self.clear.pop(key,None)

    def capsule_cells(self,a,b,radius):
        a=np.asarray(a,float);b=np.asarray(b,float);s=self.resolution
        if a.shape!=(2,) or b.shape!=(2,) or not np.isfinite([a,b]).all() or not math.isfinite(radius) or not .05<=radius<=1.:raise ValueError('invalid swept envelope')
        # Cell-centre distance + half diagonal conservatively includes every intersecting cell.
        expansion=radius+s*math.sqrt(2)/2
        lo=np.floor((np.minimum(a,b)-expansion)/s).astype(int);hi=np.floor((np.maximum(a,b)+expansion)/s).astype(int)
        return {(x,y) for x in range(lo[0],hi[0]+1) for y in range(lo[1],hi[1]+1)
                if point_segment_distance([(x+.5)*s,(y+.5)*s],a,b)<=expansion}

    def lock_return(self,current_xy,radius,revision,envelope_verified=False,target_index=0):
        self.check_revision(revision)
        if self.locked is not None:raise ValueError('return already locked')
        if envelope_verified is not True or not self.current_pose_fresh() or len(self.history)<2 or not isinstance(target_index,int) or not 0<=target_index<len(self.history)-1:
            return {'allowed':False,'reason':'unverified_envelope_or_history'}
        current=np.asarray(current_xy,float)
        if current.shape!=(2,) or not np.isfinite(current).all() or np.linalg.norm(current-self.history[-1])>.03:
            return {'allowed':False,'reason':'pickup_pose_not_at_last_traversed_pose'}
        path=[current.copy(),*reversed(self.history[target_index:-1])]
        route_cells=set()
        for a,b in zip(path,path[1:]):route_cells|=self.capsule_cells(a,b,radius)
        missing=route_cells-self.fresh_cells()
        if missing:return {'allowed':False,'reason':'swept_envelope_not_camera_cleared','missing_cells':len(missing)}
        self.locked={'path':path,'radius':radius,'revision':revision,'actual_trace':[current.copy()],'route_cells':route_cells}
        return {'allowed':True,'path':[p.tolist() for p in path],
                'mode':'explicit reversed traversed polyline; general goal planning forbidden while carrying',
                'envelope':'verified enclosing disk including arm and held object'}

    def record_loaded_pose(self,xy,revision,observed_position=False,stamp=None):
        self.check_revision(revision)
        if self.locked is None or observed_position is not True:raise ValueError('observed carry pose required')
        self.validate_stamp(stamp,self.pose_ttl)
        if self.pose_stamp is not None and stamp<self.pose_stamp:raise ValueError('out of order carry pose')
        xy=np.asarray(xy,float);last=self.locked['actual_trace'][-1]
        if xy.shape!=(2,) or not np.isfinite(xy).all() or np.linalg.norm(xy-last)>.15:raise ValueError('carry pose jump')
        if self.pose_stamp is not None and stamp-self.pose_stamp>self.pose_ttl and np.linalg.norm(xy-last)>.03:
            raise ValueError('localization gap with unobserved motion')
        if not self._historical_segment_valid(last,xy):raise ValueError('carry motion left certified historical segment')
        if np.linalg.norm(xy-last)>1e-9:self.locked['actual_trace'].append(xy.copy())
        self.pose_stamp=stamp

    def at_return_goal(self):
        return self.locked is not None and self.current_pose_fresh() and np.linalg.norm(self.locked['actual_trace'][-1]-self.locked['path'][-1])<=.03

    def finish_carry(self,revision,release_confirmed=False):
        self.check_revision(revision)
        if release_confirmed is not True or not self.at_return_goal():raise ValueError('verified arrival and release required')
        self.history.extend(self.locked['actual_trace'][1:]);self.locked=None

    def segment_from_current(self,a,b):
        if self.locked is None:return False
        a=np.asarray(a,float)
        if a.shape!=(2,) or not np.isfinite(a).all() or np.linalg.norm(a-self.locked['actual_trace'][-1])>.03:return False
        return self.check_motion_segment(a,b,self.revision)

    def route_valid(self):
        if self.locked is None or not self.current_pose_fresh():return False
        try:
            self.check_revision(self.locked['revision'])
            return self.locked['route_cells']<=self.fresh_cells()
        except ValueError:return False

    def check_motion_segment(self,a,b,revision):
        self.check_revision(revision)
        if self.locked is None or not self.current_pose_fresh():return False
        return self._historical_segment_valid(a,b)

    def _historical_segment_valid(self,a,b):
        if self.locked is None:return False
        path=self.locked['path'];radius=self.locked['radius']
        # Must follow one local historical segment; a chord across a bend is not accepted.
        if not any(point_segment_distance(a,p,q)<=.03 and point_segment_distance(b,p,q)<=.03 for p,q in zip(path,path[1:])):
            return False
        return self.capsule_cells(a,b,radius)<=self.fresh_cells()
