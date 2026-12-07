#!/usr/bin/env python3
"""Pure R6 saved-pose audit. Never homes, clamps, publishes, copies or connects."""
import argparse
import ast
import json
import math
from pathlib import Path
from arm_ik import LIM_R6
from arm_frames import PROFILE,raw_safe,raw_limits,logical as to_logical

REQUIRED=('home','ready','reach')


def vector(value,length,name):
    if not isinstance(value,(list,tuple)) or len(value)!=length or any(type(x) not in (int,float) or not math.isfinite(x) for x in value):
        raise ValueError('finite numeric '+name+' required')
    return [float(x) for x in value]


def source_defaults(path):
    tree=ast.parse(Path(path).read_text())
    for node in tree.body:
        if isinstance(node,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='POSES' for t in node.targets):
            return ast.literal_eval(node.value)
    raise ValueError('literal POSES assignment missing')


def audit(saved,defaults,current_raw=None,calibration_current=False,pose_path_verified=False):
    if not isinstance(saved,dict) or not isinstance(defaults,dict):raise ValueError('pose object required')
    issues=[];offsets=None
    try:
        offsets=vector([saved['_j1_front'],*vector(saved['_offsets'],3,'joint2..4 offsets')],4,'offsets')
    except (KeyError,TypeError,ValueError):issues.append('missing_or_invalid_saved_offsets')
    if not calibration_current:issues.append('current_R6_calibration_not_verified')
    if not pose_path_verified:issues.append('swept_arm_camera_floor_clearance_not_verified')
    current=None
    if current_raw is not None:
        current=vector(current_raw,4,'current raw joints')
        if offsets is None or not raw_safe(current,offsets):issues.append('current_outside_calibrated_R6_or_motor_limits')
    rows=[]
    for name in REQUIRED:
        explicit=name in saved
        if not explicit:issues.append(name+'_not_explicitly_saved')
        value=saved.get(name,defaults.get(name))
        if value is None:
            rows.append(dict(name=name,explicit_saved=explicit,logical=None,conditional_raw=None,violations=[]))
            issues.append(name+'_raw_target_incomplete');continue
        logical=vector(value,4,name)
        raw=[a+b for a,b in zip(logical,offsets)] if offsets is not None else None
        # Current pi_arm semantics retain actual joint1 for ready/reach.
        if raw is not None and name in ('ready','reach'):raw[0]=current[0] if current is not None else None
        violations=[]
        if raw is not None:
            violations=[dict(joint=i+1,raw=v,range=[lo,hi]) for i,(v,(lo,hi)) in enumerate(zip(raw,raw_limits(offsets))) if v is not None and not lo<=v<=hi]
        if violations:issues.append(name+'_outside_R6_margin')
        if raw is None or any(v is None for v in raw):issues.append(name+'_raw_target_incomplete')
        rows.append(dict(name=name,explicit_saved=explicit,logical=logical,conditional_raw=raw,violations=violations))
    if current is None:issues.append('fresh_current_joint_state_missing')
    return dict(profile=PROFILE,limits_frame='logical_urdf',motor_feedback_frame='raw_motor',numeric_limits=LIM_R6,poses=rows,issues=issues,
                numeric_check_only=True,may_execute=False,needs_separate_runtime_gate=True,
                calibration_current=calibration_current,pose_path_verified=pose_path_verified,
                proposed_runtime_contract='auto_home false; no fallback pose; reject invalid raw targets instead of clamping',
                note='Even a numerical pass does not certify the arm path, travel camera view, IK or grasp.')

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('saved');p.add_argument('--source',default=str(Path(__file__).with_name('pi_arm_exec.py')));p.add_argument('--out',required=True)
    a=p.parse_args();out=Path(a.out)
    if out.exists():raise FileExistsError('preserve prior audit')
    out.write_text(json.dumps(audit(json.loads(Path(a.saved).read_text()),source_defaults(a.source)),indent=2))
