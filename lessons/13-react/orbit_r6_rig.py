"""Nominal URDF rig with externally verified capture profile; no SimRig inheritance."""
import hashlib
import math
from pathlib import Path
import numpy as np
from nominal_urdf_fk import Tree,rotation
from arm_ik import LIM_R6
from arm_frames import PROFILE,logical,raw_limits,MOTOR_LIMITS
from orbit_capture_contract import CaptureContract,required_verifications
from arm_r6_safety import vector,scalar

REQUIRED=('calibration_verified','motor_to_urdf_verified','camera_tf_verified',
          'full_swept_envelope_verified','single_target_scene_verified','scan_self_intervals_verified')

def verify_profile(p,urdf_path):
    if p.get('schema') not in ('r6_orbit_capture_v3','r6_orbit_capture_v4','r6_orbit_capture_v5') or p.get('frame_profile')!=PROFILE or any(p.get(k) is not True for k in required_verifications(p)):raise ValueError('unverified real R6 capture profile')
    if p.get('urdf_sha256')!=hashlib.sha256(Path(urdf_path).read_bytes()).hexdigest():raise ValueError('URDF hash mismatch')
    CaptureContract(p)
    vector(p.get('offsets'),4)
    if any(lo>=hi for lo,hi in raw_limits(p['offsets'])):raise ValueError('empty calibrated command intersection')
    radius=scalar(p.get('swept_radius_m'))
    if not .265<=radius<=1.:raise ValueError('invalid certified full swept radius')
    for interval in p.get('scan_self_intervals',[]):
        row=vector(interval,4)
        if not -math.pi<=row[0]<=row[1]<=math.pi or not 0<row[2]<row[3]<=radius:raise ValueError('invalid self interval')
    if not isinstance(p.get('scan_self_intervals'),list):raise ValueError('explicit self intervals required, [] means no self filtering')
    k=vector(p.get('camera_K'),9)
    if k[0]<=0 or k[4]<=0 or k[8]!=1:raise ValueError('invalid camera K')
    if p.get('camera_frame')!='camera_color_optical_frame':raise ValueError('explicit supported optical frame required')
    return p

class R6Rig:
    def __init__(self,path,profile):
        self.config=verify_profile(profile,path);self.capture_contract=CaptureContract(profile);self.tree=Tree(path)
        # contract envelope (v3=LIM_R6, v4=LIM_CAPTURE) in raw, intersected with motor limits; pick path unaffected
        self.limits=[(max(lo+o,ml),min(hi+o,mh)) for (lo,hi),o,(ml,mh) in zip(self.capture_contract.limits,vector(profile['offsets'],4),MOTOR_LIMITS)]
        self.limits[0]=(max(self.limits[0][0],profile['joint1_logical_range'][0]+profile['offsets'][0]),min(self.limits[0][1],profile['joint1_logical_range'][1]+profile['offsets'][0]))
        self.body_radius=float(profile['swept_radius_m']) # Certified enclosing radius over ALL capture joint targets.
        self.pitch=0. # Orbit uses max(cos(pitch),.2); updated from actual FK at every pose.
    PRESENT_DRIFT_RAD=.03  # Lv3 L3-06 C1: ~10 mm at the tool, inside the 3 cm cable margin of swept_radius_m
    START_MATCH_RAD=.01    # Lv3 L3-06 C3: present at start must match the profile measurement (all 4 joints)
    def present_drift(self,joints):
        if self.config.get('scene_check_mode')=='operator_observed':return 0.
        q=logical(vector(list(joints),4),self.config['offsets'])
        return max(abs(a-b) for a,b in zip(q[1:],self.capture_contract.pose[1:]))
    def start_deviation(self,joints):
        if self.config.get('scene_check_mode')=='operator_observed':return 0.
        q=logical(vector(list(joints),4),self.config['offsets'])
        return max(abs(a-b) for a,b in zip(q,self.capture_contract.pose))
    def pose(self,base,joints):
        raw=joints.tolist() if isinstance(joints,np.ndarray) else joints
        q=logical(vector(raw,4),self.config['offsets']);b=vector(base,3)
        t=self.tree.transform(self.config['camera_frame'],dict(zip(('joint1','joint2','joint3','joint4'),q)),root='base_footprint')
        r=rotation([0,0,1],b[2]);eye=r@t[:3,3]+np.array([b[0],b[1],0.]);opt=r@t[:3,:3]
        self.pitch=math.asin(float(np.clip(-opt[2,2],-1,1)))
        return eye,opt,np.array(b[:2]),opt[:2,2]
    def swept_clear(self,state,v,w,q_next,horizon=.6):
        # Circumscribed envelope is independent of joint angle, so covers arm during rotation too.
        points=np.asarray(state.obstacles,float).reshape(-1,2)
        if not np.isfinite(points).all():return False
        if self.config.get('scene_check_mode')=='operator_observed':return True
        x,y,yaw=state.base
        # Inflate by movement between samples and the certified 0.3s lease plus braking allowance.
        padding=.04+abs(v)*.3
        for t in np.linspace(0,horizon,13):
            b=np.array([x+v/w*(math.sin(yaw+w*t)-math.sin(yaw)),y-v/w*(math.cos(yaw+w*t)-math.cos(yaw))]) if abs(w)>1e-8 else np.array([x+v*t*math.cos(yaw),y+v*t*math.sin(yaw)])
            if len(points) and np.any(np.linalg.norm(points-b,axis=1)<=self.body_radius+padding):return False
        return True

def scan_points(msg,transform,profile):
    """Coverage is required; operator scene mode omits invalid rays, strict mode refuses them."""
    rr=np.asarray(msg.ranges,float)
    if len(rr)<180 or not np.isfinite([msg.angle_min,msg.angle_increment,msg.range_min,msg.range_max]).all() or msg.angle_increment<=0 or msg.range_max<2 or abs(len(rr)*msg.angle_increment-2*math.pi)>.1:raise ValueError('incomplete scan coverage')
    if profile.get('scene_check_mode')!='operator_observed' and (np.isnan(rr).any() or np.isneginf(rr).any() or np.any(rr<=msg.range_min)):raise ValueError('unknown/too-close scan return')
    angles=msg.angle_min+np.arange(len(rr))*msg.angle_increment
    angles=np.arctan2(np.sin(angles),np.cos(angles));mask=np.zeros(len(rr),bool)
    for lo,hi,a,b in profile['scan_self_intervals']:mask|=(angles>=lo)&(angles<=hi)&(rr>=a)&(rr<=b)
    valid=np.isfinite(rr)&(rr>msg.range_min)&(rr<=msg.range_max)&~mask
    points=np.stack([rr[valid]*np.cos(angles[valid]),rr[valid]*np.sin(angles[valid]),np.zeros(valid.sum()),np.ones(valid.sum())])
    t=np.asarray(transform,float)
    if t.shape!=(4,4) or not np.isfinite(t).all():raise ValueError('invalid scan TF')
    return (t@points)[:2].T
