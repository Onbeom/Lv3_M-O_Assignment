"""Same verified fixed-pose capture contract enforced by PC and Pi; no ROS imports."""
import hashlib,json,math
from pathlib import Path
from arm_frames import PROFILE,logical,motor,raw_safe,vec
from arm_ik import LIM_R6
import capture_limits as CL
import capture_limits_v2 as CL2

VERIFIED=('calibration_verified','motor_to_urdf_verified','camera_tf_verified','full_swept_envelope_verified','single_target_scene_verified','scan_self_intervals_verified')
def required_verifications(data):
    # Explicit operator scene assessment replaces only offline empty-scene checks.
    # Coverage/freshness and motor stopping rules remain independent.
    if data.get('scene_check_mode') == 'operator_observed':
        if data.get('schema') != 'r6_orbit_capture_v5' or data.get('target_measurement_verified') is not True:
            raise ValueError('operator scene mode requires v5 and measured target')
        return VERIFIED[:4]
    if data.get('scene_check_mode', 'lidar_verified') != 'lidar_verified':
        raise ValueError('unknown scene check mode')
    return VERIFIED

class CaptureContract:
    def __init__(self,data):
        # v3 = legacy R6 floor-pick envelope; v4 = capture-only LIM_CAPTURE (capture path only, pick gates unchanged)
        schema=data.get('schema')
        # v5 = side capture pose (LIM_CAPTURE_V2) + explicit side/direction/initial radius (Lv3 L3-14 C1)
        self.side=self.direction=self.radius_range=None
        if schema=='r6_orbit_capture_v5':
            if data.get('joint_envelope')!=CL2.ENVELOPE_ID_V2 or data.get('joint_envelope_sha256')!=CL.limits_sha(CL2.LIM_CAPTURE_V2):raise ValueError('capture envelope id/sha mismatch')
            self.limits,self.raw_ok=CL2.LIM_CAPTURE_V2,CL2.capture_raw_safe_v2
            side,direction=data.get('capture_side'),data.get('orbit_direction')
            if side not in CL2.CAPTURE_SIDES_V2:raise ValueError('capture side must be one of '+','.join(CL2.CAPTURE_SIDES_V2))
            if type(direction) is not int or direction!=CL2.CAPTURE_SIDES_V2[side]:raise ValueError('orbit direction does not match capture side')
            rr=data.get('initial_radius_range_m');lo,hi=CL2.INITIAL_RADIUS_RANGE_V2
            if not isinstance(rr,list) or len(rr)!=2 or any(type(x) not in (int,float) or not math.isfinite(x) for x in rr) or not lo<=rr[0]<rr[1]<=hi:raise ValueError('initial radius range must lie inside [%.3f,%.3f] m'%(lo,hi))
            self.side,self.direction,self.radius_range=side,direction,(float(rr[0]),float(rr[1]))
        elif schema=='r6_orbit_capture_v4':
            if data.get('joint_envelope')!=CL.ENVELOPE_ID or data.get('joint_envelope_sha256')!=CL.limits_sha():raise ValueError('capture envelope id/sha mismatch')
            self.limits,self.raw_ok=CL.LIM_CAPTURE,CL.capture_raw_safe
        elif schema=='r6_orbit_capture_v3':self.limits,self.raw_ok=LIM_R6,raw_safe
        else:raise ValueError('unverified capture contract')
        if data.get('frame_profile')!=PROFILE or any(data.get(k) is not True for k in required_verifications(data)):raise ValueError('unverified capture contract')
        self.data=data;self.offsets=vec(data.get('offsets'));self.pose=vec(data.get('capture_pose_logical'))
        bounds=data.get('joint1_logical_range');tol=data.get('capture_tolerance_rad',.01)
        if not isinstance(bounds,list) or len(bounds)!=2 or any(type(x) not in (int,float) or not math.isfinite(x) for x in bounds):raise ValueError('explicit joint1 capture range required')
        if not self.limits[0][0]<=bounds[0]<bounds[1]<=self.limits[0][1]:raise ValueError('capture yaw outside geometric limits')
        if type(tol) not in (int,float) or not math.isfinite(tol) or not 0<tol<=.01:raise ValueError('capture tolerance must be <=.01rad')
        if any(not lo<=v<=hi for v,(lo,hi) in zip(self.pose,self.limits)):raise ValueError('capture pose outside contract envelope')
        if not bounds[0]<=self.pose[0]<=bounds[1]:raise ValueError('measured capture yaw outside certified range')
        for yaw in bounds:
            if not self.raw_ok(motor([yaw,*self.pose[1:]],self.offsets),self.offsets):raise ValueError('certified yaw range exceeds conservative command envelope')
        self.yaw=bounds;self.tol=float(tol)
        grip=data.get('capture_gripper_m')
        if type(grip) not in (int,float) or not math.isfinite(grip) or not -.016<=grip<=.019:raise ValueError('measured fixed gripper within URDF range required')
        self.gripper=grip
        if self.side=='left' and not 0<bounds[0]:raise ValueError('left capture needs joint1 range on the left (+)')
    def check_start(self,direction,base,target_world):
        """v5 only: refuse before any /robot_task if direction, target side or initial radius disagree with the contract."""
        if self.side is None:return None
        if direction!=self.direction:raise ValueError('orbit direction %r differs from contract %r'%(direction,self.direction))
        x,y,yaw=(float(v) for v in base);tx,ty=(float(v) for v in target_world[:2])
        if not all(math.isfinite(v) for v in (x,y,yaw,tx,ty)):raise ValueError('nonfinite start geometry')
        dx,dy=tx-x,ty-y;lateral=-math.sin(yaw)*dx+math.cos(yaw)*dy;radius=math.hypot(dx,dy)
        if (lateral>0)!=(self.side=='left') or abs(lateral)<.5*radius:raise ValueError('target not on the %s side of the robot'%self.side)
        if self.data.get('scene_check_mode')!='operator_observed' and not self.radius_range[0]<=radius<=self.radius_range[1]:raise ValueError('initial target radius %.3f m outside [%.3f,%.3f]'%(radius,*self.radius_range))
        return radius
    def validate(self,raw,offsets,gripper=None):
        if any(abs(a-b)>1e-8 for a,b in zip(vec(offsets),self.offsets)):raise ValueError('capture offsets changed')
        if not self.raw_ok(raw,offsets):raise ValueError('capture target outside calibrated limits')
        q=logical(raw,offsets)
        if not self.yaw[0]-1e-9<=q[0]<=self.yaw[1]+1e-9:raise ValueError('capture yaw outside verified range')
        if self.data.get('scene_check_mode')!='operator_observed' and any(abs(a-b)>self.tol for a,b in zip(q[1:],self.pose[1:])):raise ValueError('non-yaw capture joints changed')
        if gripper is not None and abs(gripper-self.gripper)>.001:raise ValueError('fixed capture gripper changed')
        return q

def load_contract(path,expected):
    if not path or not expected:raise ValueError('explicit reviewed capture profile and SHA required')
    raw=Path(path).expanduser().read_bytes()
    if hashlib.sha256(raw).hexdigest()!=expected:raise ValueError('capture profile SHA mismatch')
    return CaptureContract(json.loads(raw))
