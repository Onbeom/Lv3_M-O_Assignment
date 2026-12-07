"""Pure orbit/gaze model: no ROS, no hardware adapter. Simulation only.
ROI optical depth is NOT a base radius; physical calibration remains a prerequisite.
"""
from dataclasses import dataclass
import math
import numpy as np
from arm_frames import motor


def wrap(angle):return math.atan2(math.sin(angle),math.cos(angle))


@dataclass
class Snapshot:
    time: float
    base: tuple
    joints: tuple
    camera_origin: np.ndarray
    camera_rotation: np.ndarray  # columns = optical right/down/forward in world
    target_camera: np.ndarray   # K-backprojected selected ROI point in metres
    target_id: str
    ages: dict
    obstacles: np.ndarray


class SimRig:
    """Explicitly approximate fixture, never an R6 physical calibration."""
    def __init__(self,pitch,arm_length=.15,height=.20,pivot=(0,0),yaw_bias=0):
        self.pitch,self.arm_length,self.height,self.pivot,self.yaw_bias=pitch,arm_length,height,pivot,yaw_bias
        self.limits=[(-2.7774,2.7774),(-1.7407,1.07),(-.8924,.20),(-1.25,.30)]
        self.body_radius=.265;self.arm_radius=.05;self.tool_extra=.10

    def pose(self,base,joints):
        x,y,yaw=base;c,s=math.cos(yaw),math.sin(yaw)
        pivot=np.array([x+c*self.pivot[0]-s*self.pivot[1],y+s*self.pivot[0]+c*self.pivot[1]])
        angle=yaw+joints[0]+self.yaw_bias
        direction=np.array([math.cos(angle),math.sin(angle)])
        eye=np.array([*(pivot+self.arm_length*direction),self.height])
        forward=np.array([math.cos(self.pitch)*direction[0],math.cos(self.pitch)*direction[1],-math.sin(self.pitch)])
        right=np.array([direction[1],-direction[0],0]);down=np.cross(forward,right)
        return eye,np.stack([right,down,forward],axis=1),pivot,direction

    def swept_clear(self,state,v,w,q_next,horizon=.3):
        points=np.asarray(state.obstacles).reshape(-1,2)
        if not len(points):return True
        x,y,yaw=state.base
        for t in np.linspace(0,horizon,7):
            if abs(w)>1e-8:
                b=(x+v/w*(math.sin(yaw+w*t)-math.sin(yaw)),y-v/w*(math.cos(yaw+w*t)-math.cos(yaw)),yaw+w*t)
            else:b=(x+v*t*math.cos(yaw),y+v*t*math.sin(yaw),yaw)
            q=np.array(state.joints)+(np.array(q_next)-state.joints)*t/horizon
            eye,_,pivot,direction=self.pose(b,q)
            if np.any(np.linalg.norm(points-np.array(b[:2]),axis=1)<self.body_radius+.03):return False
            tip=eye[:2]+self.tool_extra*direction;segment=tip-pivot
            projected=np.clip(((points-pivot)@segment)/(segment@segment),0,1)
            if np.any(np.linalg.norm(points-(pivot+projected[:,None]*segment),axis=1)<self.arm_radius+.03):return False
        return True


class Orbit:
    DEPTH_CHECK_M=.05   # |optical depth - start depth| above this pauses for an operator view check (C4: normal lap <= .02)

    def __init__(self,rig,direction=1,max_v=.04,max_w=.15,calibration_verified=False,depth_check_m=None,resume_progress=None):
        if direction not in (-1,1):raise ValueError('direction must be +1/-1')
        if not all(math.isfinite(v) and v>0 for v in (max_v,max_w)):raise ValueError('speed limits must be finite and positive')
        self.rig,self.sign=rig,direction
        self.max_v,self.max_w=min(max_v,.08),min(max_w,.20)
        self.verified=calibration_verified is True;self.target=None;self.progress=0.;self.finished=False
        self.last_alpha=None;self.last_time=None;self.halted=None;self.reverse_progress=0.;self.camera_aligned=False
        self.depth_check_m=self.DEPTH_CHECK_M if depth_check_m is None else float(depth_check_m)
        # Operator-approved continuation of the same lap: progress carries over, the new start depth/radius are the
        # present ones (closer/farther is accepted once the operator saw the product in view).
        self.resumed=resume_progress is not None
        if self.resumed:
            if not (isinstance(resume_progress,(int,float)) and 0<=resume_progress<2*math.pi):raise ValueError('resume progress must be in [0,2pi)')
            self.progress=float(resume_progress)

    def invalid(self,s):
        if not self.verified:return 'unverified_camera_and_arm_calibration'
        numbers=np.concatenate([np.asarray(s.base),np.asarray(s.joints),s.camera_origin,
                                np.asarray(s.camera_rotation).reshape(-1),s.target_camera,[s.time],np.asarray(s.obstacles).reshape(-1)])
        if not np.isfinite(numbers).all():return 'nonfinite_input'
        if any(k not in s.ages or not math.isfinite(s.ages[k]) or not 0<=s.ages[k]<=.5 for k in ('target','depth','tf','odom','scan')):return 'sensor_missing_or_stale'
        if any(not lo<=q<=hi for q,(lo,hi) in zip(s.joints,self.rig.limits)):return 'joint_limit'
        drift=getattr(self.rig,'present_drift',None)  # measured present j2~4 vs fixed capture pose (C1)
        if drift is not None and drift(s.joints)>self.rig.PRESENT_DRIFT_RAD:return 'arm_present_drift'
        if s.target_camera[2]<=0:return 'invalid_optical_depth'
        r=s.camera_rotation
        if not np.allclose(r.T@r,np.eye(3),atol=1e-4) or not np.isclose(np.linalg.det(r),1,atol=1e-4):return 'invalid_rotation'
        expected=self.rig.pose(s.base,s.joints)
        if np.linalg.norm(expected[0]-s.camera_origin)>.01 or not np.allclose(expected[1],r,atol=.02):return 'tf_model_mismatch'
        return None

    def stop(self,reason):
        self.halted=reason
        return dict(vx=0.,wz=0.,joints=None,state='stop',reason=reason,progress_rad=self.progress)

    def update(self,s):
        if self.halted:return self.stop(self.halted)
        try:return self._update(s)
        except (ValueError,TypeError,IndexError,AttributeError,ZeroDivisionError):return self.stop('malformed_snapshot')

    def _update(self,s):
        if len(s.base)!=3 or len(s.joints)!=4 or np.shape(s.camera_origin)!=(3,) or np.shape(s.camera_rotation)!=(3,3) or np.shape(s.target_camera)!=(3,):return self.stop('snapshot_shape')
        problem=self.invalid(s)
        if problem:return self.stop(problem)
        observed=s.camera_origin+s.camera_rotation@s.target_camera
        if self.target is None:
            self.fixed_start_joints=np.array(s.joints,dtype=float)
            self.target=observed.copy();self.token=s.target_id;self.depth0=float(s.target_camera[2])
            self.radius0=float(np.linalg.norm(self.target[:2]-s.base[:2]));self.start_xy=np.array(s.base[:2])
            if self.radius0<self.rig.body_radius+.03:return self.stop('radius_inside_body_clearance')
        if s.target_id!=self.token:return self.stop('target_identity_changed')
        if np.linalg.norm(observed-self.target)>.08:return self.stop('target_position_jump')
        radial=np.array(s.base[:2])-self.target[:2];radius=float(np.linalg.norm(radial))
        if radius<self.rig.body_radius+.03:return self.stop('radius_inside_body_clearance')
        if abs(radius-self.radius0)>max(.10,self.radius0*.25):return self.stop('excessive_radius_error')
        alpha=math.atan2(radial[1],radial[0])
        dt=.1 if self.last_time is None else s.time-self.last_time
        if not 0<dt<=.5:return self.stop('nonmonotonic_or_stale_time')
        if self.last_alpha is not None:
            delta=wrap(alpha-self.last_alpha)
            if abs(delta)>.25:return self.stop('odom_angle_jump')
            signed=self.sign*delta
            self.progress+=signed
            if signed<-.003:self.reverse_progress-=signed
            if self.reverse_progress>.2:return self.stop('inconsistent_orbit_direction')
        self.last_alpha,self.last_time=alpha,s.time
        depth_error=float(s.target_camera[2])-self.depth0
        manual=getattr(self.rig,'config',{}).get('scene_check_mode')=='operator_observed'
        if (not manual or self.camera_aligned) and abs(depth_error)>self.depth_check_m:return self.stop('depth_check_pause')
        if self.progress>=2*math.pi-.04 and (self.resumed or np.linalg.norm(np.array(s.base[:2])-self.start_xy)<max(.03,.1*self.radius0)) and abs(depth_error)<.03 and abs(radius-self.radius0)<max(.02,.05*self.radius0):
            self.finished=True;return self.stop('lap_complete')
        q=np.array(s.joints,dtype=float)
        if hasattr(self.rig,'capture_contract'):
            fixed=(self.fixed_start_joints if self.rig.capture_contract.data.get('scene_check_mode')=='operator_observed'
                   else motor(self.rig.capture_contract.pose,self.rig.capture_contract.offsets))
            q[1:]=fixed[1:] # Fixed target: do not ratchet gravity/servo error into a new pose.
        for _ in range(10):
            eye,r,_,_=self.rig.pose(s.base,q)
            optical_yaw=math.atan2(r[1,2],r[0,2]);bearing=math.atan2(self.target[1]-eye[1],self.target[0]-eye[0])
            candidate=q[0]+wrap(bearing-optical_yaw)
            choices=[candidate+k*2*math.pi for k in (-1,0,1) if self.rig.limits[0][0]<=candidate+k*2*math.pi<=self.rig.limits[0][1]]
            if not choices:
                if getattr(self.rig,'config',{}).get('scene_check_mode')=='operator_observed':
                    # Centre the target by turning the base, rather than
                    # requesting an out-of-range yaw or stopping before motion.
                    error=wrap(candidate-s.joints[0])
                    align=q.copy();align[0]=s.joints[0]
                    return dict(vx=0.,wz=float(np.clip(1.2*error,-self.max_w,self.max_w)),
                                joints=align.tolist(),state='model_command',reason='align_camera',
                                progress_rad=self.progress,initial_optical_z=self.depth0,
                                initial_base_radius=self.radius0,depth_error=depth_error)
                return self.stop('gaze_joint_limit')
            q[0]=min(choices,key=lambda a:abs(a-s.joints[0]))
        eye,r,_,_=self.rig.pose(s.base,q);camera=(self.target-eye)@r
        if camera[2]<=0 or abs(math.atan2(camera[1],camera[2]))>.20:return self.stop('vertical_gaze_out_of_range')
        q[0]=float(np.clip(q[0],s.joints[0]-.3*dt,s.joints[0]+.3*dt))
        if manual and not self.camera_aligned:
            if abs(q[0]-s.joints[0])>.01:
                return dict(vx=0.,wz=0.,joints=q.tolist(),state='model_command',reason='centre_camera',
                            progress_rad=self.progress,initial_optical_z=self.depth0,
                            initial_base_radius=self.radius0,depth_error=depth_error)
            self.camera_aligned=True
            self.depth0=float(s.target_camera[2]);depth_error=0.
        # Tangential feedforward and depth-error radial correction. Smaller radius => smaller v.
        tangential=min(self.max_v,.7*self.max_w*radius)
        inward=-.4*depth_error/max(math.cos(self.rig.pitch),.2)
        rhat=radial/radius;tangent=self.sign*np.array([-rhat[1],rhat[0]])
        velocity=tangential*tangent+inward*rhat
        heading=math.atan2(velocity[1],velocity[0]);error=wrap(heading-s.base[2])
        correction=1.2*error;feed=self.sign*tangential/radius
        if abs(error)>.3:v=0.;w=float(np.clip(correction,-self.max_w,self.max_w))
        elif abs(feed+correction)>self.max_w:
            # Do not just clip w while leaving v unchanged: stop translation to realign.
            v=0.;w=float(np.clip(correction,-self.max_w,self.max_w))
        else:v=min(self.max_v,tangential)*max(0,math.cos(error));w=feed+correction
        if not self.rig.swept_clear(s,v,w,q):return self.stop('swept_body_or_arm_obstacle')
        return dict(vx=float(v),wz=float(w),joints=q.tolist(),state='model_command',reason='orbit',
                    progress_rad=self.progress,initial_optical_z=self.depth0,initial_base_radius=self.radius0,
                    depth_error=depth_error,target_world_estimate=self.target.tolist(),
                    target_note='initial ROI surface point estimate, not certified object geometric centre')
