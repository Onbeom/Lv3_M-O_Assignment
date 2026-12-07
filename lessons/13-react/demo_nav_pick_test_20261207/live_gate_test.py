"""New TEST real-motion preconditions. Pure calculations, no device/publisher or approval creation."""
import math
import numpy as np


def vec(v,n):
    if not isinstance(v,(list,tuple)) or len(v)!=n or any(type(x) not in (int,float) or not math.isfinite(x) for x in v):raise ValueError('finite_vector_required')
    return tuple(float(x) for x in v)


def safe_path(grid,origin,resolution,path,radius):
    """Conservative continuous polyline disk sweep, including fractional centre and complete cell areas.
    Sampling spacing <= res/2; add res/4 to cover any inter-sample centre. Closed cell intersections block.
    """
    g=np.asarray(grid);o=vec(origin,2)
    if g.ndim!=2 or not .02<=resolution<=.1 or not .25<=radius<=1.5:raise ValueError('bounded_geometry_required')
    if not path or len(path)>5000:raise ValueError('bounded_path_required')
    xy=[vec(p,2) for p in path];samples=[xy[0]]
    for a,b in zip(xy,xy[1:]):
        distance=math.dist(a,b)
        if distance>12:raise ValueError('unbounded_path_segment')
        n=max(1,math.ceil(distance/(resolution/2)))
        samples.extend((a[0]+(b[0]-a[0])*k/n,a[1]+(b[1]-a[1])*k/n) for k in range(1,n+1))
    # Between sampled centres, distance to the nearest sample <= resolution/4 by triangle inequality.
    r=radius+resolution/4 if len(xy)>1 else radius
    for x,y in samples:
        ix0=math.floor((x-r-o[0])/resolution);ix1=math.floor((x+r-o[0])/resolution)
        iy0=math.floor((y-r-o[1])/resolution);iy1=math.floor((y+r-o[1])/resolution)
        if ix0<0 or iy0<0 or ix1>=g.shape[1] or iy1>=g.shape[0]:return False
        xx=o[0]+np.arange(ix0,ix1+1)*resolution;yy=o[1]+np.arange(iy0,iy1+1)*resolution
        dx=np.maximum(np.maximum(xx-x,x-(xx+resolution)),0.)
        dy=np.maximum(np.maximum(yy-y,y-(yy+resolution)),0.)
        overlap=dy[:,None]**2+dx[None,:]**2<=r*r+1e-14
        if np.any((g[iy0:iy1+1,ix0:ix1+1]!=0)&overlap):return False
    return True


def path_connection(pose,path,max_cross_track=.10,previous_progress=None):
    """Measured centre must connect to remaining reviewed path; no teleport/backward reset accepted."""
    x,y,yaw=vec(pose,3);points=[vec(p,2) for p in path]
    if len(points)<2:raise ValueError('nontrivial_path_required')
    best=None;arc=0.
    for a,b in zip(points,points[1:]):
        dx,dy=b[0]-a[0],b[1]-a[1];length=math.hypot(dx,dy)
        if length<1e-9:continue
        u=max(0.,min(1.,((x-a[0])*dx+(y-a[1])*dy)/(length*length)))
        closest=(a[0]+u*dx,a[1]+u*dy);distance=math.dist((x,y),closest)
        candidate=(distance,arc+u*length,math.atan2(dy,dx),closest)
        if best is None or candidate[0]<best[0]:best=candidate
        arc+=length
    if best is None or best[0]>max_cross_track:raise ValueError('actual_pose_not_on_reviewed_path')
    if previous_progress is not None and best[1]<previous_progress-.05:raise ValueError('path_progress_reset_or_backward_motion')
    return dict(distance=best[0],progress=best[1],heading_error=abs(math.remainder(yaw-best[2],2*math.pi)),closest=best[3])


def command_clearance(grid,origin,resolution,path,pose,vx,wz,measured_vx,measured_wz,radius,stop_delay_s,previous_progress=None):
    """Whole free stopping disk independent of whether the local arc follows the global polyline.
    stop_delay_s must come from separately reviewed measured controller/scheduler bound, not a lease claim.
    With no measured bound, execution stays unsupported. This geometric gate cannot certify that bound.
    """
    if (type(stop_delay_s) not in (int,float) or not math.isfinite(stop_delay_s) or not .3<=stop_delay_s<=.8):raise ValueError('measured_stop_delay_bound_required')
    vx,wz,actual_v,actual_w=vec([vx,wz,measured_vx,measured_wz],4)
    if not 0<=vx<=.04 or abs(wz)>.15 or abs(actual_v)>.05 or abs(actual_w)>.22:raise ValueError('speed_outside_measured_test_contract')
    p=vec(pose,3);connection=path_connection(p,path,previous_progress=previous_progress)
    if vx>.001 and connection['heading_error']>.5:raise ValueError('forward_heading_not_on_reviewed_path')
    speed=max(abs(vx),abs(actual_v));braking_distance=speed*speed/(2*.25)
    # Full disk covers every possible centre arc whose travelled distance is below this bound.
    stop_distance=speed*stop_delay_s+braking_distance
    if not safe_path(grid,origin,resolution,[(p[0],p[1])],radius+stop_distance):raise ValueError('current_and_stopping_sweep_not_free')
    if not safe_path(grid,origin,resolution,[(p[0],p[1]),connection['closest']],radius):raise ValueError('current_to_path_connection_not_free')
    return dict(progress=connection['progress'],stopping_distance_m=stop_distance,heading_error=connection['heading_error'])


class FixedArmGate:
    def __init__(self,raw_hold,offsets,gripper):
        self.raw=vec(raw_hold,4);self.offsets=vec(offsets,4);self.gripper=vec([gripper],1)[0]
        self.locked=False;self.last_odom_seq=-1;self.zero=[];self.last_pose=None;self.zero_after=-math.inf;self.last_interval=None
    def inspect(self,state,sent,received):
        if self.locked:raise ValueError('motion_gate_locked')
        try:
            if not 0<=received-sent<=.15:raise ValueError('evidence_RTT')
            s=state['sensors'];a=s['arm']['data'];j=s['joints']['data'];o=s['odom']['data']
            if (a.get('busy') is not False or a.get('fault') not in ('',None) or a.get('auto_home') is not False or
                a.get('joint_state_frame')!='raw_motor' or a.get('limits_frame')!='logical_urdf' or
                a.get('limits_profile')!='r6-logical-v2' or a.get('orbit_ready') is not True):raise ValueError('arm_contract_or_hold_unknown')
            if vec(a.get('offsets'),4)!=self.offsets:raise ValueError('offset_changed')
            names=j.get('names');positions=j.get('position')
            if not isinstance(names,list) or not isinstance(positions,list) or len(names)!=len(positions) or len(set(names))!=len(names):raise ValueError('invalid_joint_names')
            by_name=dict(zip(names,positions));raw=vec([by_name.get('joint'+str(i)) for i in range(1,5)],4)
            grip=by_name.get('gripper_left_joint')
            if type(grip) not in (int,float) or not math.isfinite(grip) or abs(grip-self.gripper)>.001:raise ValueError('gripper_changed')
            if max(abs(x-y) for x,y in zip(raw,self.raw))>.01:raise ValueError('arm_moved')
            v,w=vec([o.get('vx'),o.get('wz')],2);pose=vec([o.get('x'),o.get('y'),o.get('yaw')],3)
            if o.get('frame')!='odom':raise ValueError('odom_frame_changed')
            seq=s['odom']['source_seq'];age=s['odom']['age_s']
            if type(seq) is not int or type(age) not in (int,float) or not math.isfinite(age) or not 0<=age<=.3:raise ValueError('odom_identity')
            interval=(sent-age,received-age)
            if seq>self.last_odom_seq:
                if self.last_pose is not None and self.last_interval is not None:
                    dt=interval[1]-self.last_interval[0]
                    if not 0<dt<=.35:raise ValueError('odom_generation_gap_or_reset')
                    if math.dist(pose[:2],self.last_pose[:2])>.05*dt+.01:raise ValueError('odom_position_jump')
                    if abs(math.remainder(pose[2]-self.last_pose[2],2*math.pi))>.22*dt+.02:raise ValueError('odom_yaw_jump')
                if abs(v)>.005 or abs(w)>.01:self.zero=[]
                elif self.zero and (interval[1]-self.zero[-1][0]>.2 or math.dist(pose[:2],self.zero[0][2][:2])>.005 or abs(math.remainder(pose[2]-self.zero[0][2][2],2*math.pi))>.01):self.zero=[]
                if abs(v)<=.005 and abs(w)<=.01 and interval[0]>self.zero_after:self.zero.append((*interval,pose))
                self.last_odom_seq=seq
            elif seq<self.last_odom_seq:raise ValueError('odom_sequence_reset')
            self.last_pose=pose;self.last_interval=interval
            return dict(raw=raw,gripper=grip,pose=pose,vx=v,wz=w,zero_confirmed=self.zero_confirmed())
        except (KeyError,ValueError,TypeError):
            self.locked=True;self.zero=[];raise ValueError('motion_gate_unconfirmed_locked')
    def start_zero(self,now):
        self.zero=[];self.zero_after=now
    def zero_confirmed(self,now=None):
        return (len(self.zero)>=4 and self.zero[-1][0]-self.zero[0][1]>=.5
                and (now is None or 0<=now-self.zero[-1][0]<=.3))
