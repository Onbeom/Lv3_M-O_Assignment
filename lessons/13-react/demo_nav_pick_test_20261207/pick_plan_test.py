"""Pure test IK planner. Builds candidates, never sends hardware commands.

The current physical capture/drive pose must NOT be accepted by weakening pick_r6_guard.
Missing drive->pick transition, whole-path collision or calibration evidence remains a real blocker.
"""
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np

LESSON=Path(__file__).resolve().parent.parent
if str(LESSON) not in sys.path: sys.path.insert(0,str(LESSON))
import arm_ik
from arm_frames import logical, motor, inside
from pick_r6_guard import validate_arm
from recycle_geometry import transforms

LIM=arm_ik.LIM_R6


def solve(point):
    for i in range(26):
        phi=1.45-i*.05
        q=arm_ik.ik_phi(*point,phi)
        if q is not None and inside(q,LIM):
            actual,_=arm_ik.fk(q)
            if math.dist(actual,point) <= 1e-6: return q
    raise ValueError('R6_IK_unreachable')


def build_pick_plan(snapshot, point_map, t_link1_map, floor_link1, now, empty_confirmed=False):
    """Input target is already metric 3D, freshly re-observed AFTER Nav2, not LLM coordinates."""
    try:
        if empty_confirmed is not True: raise ValueError('load_unknown_no_automatic_open')
        d=validate_arm(snapshot,now)
        if d.get('busy') is not False: raise ValueError('arm_busy')
        point=np.asarray(point_map,float)
        if point.shape != (3,) or not np.isfinite(point).all(): raise ValueError('invalid_metric_target')
        _,tf=transforms(np.eye(3),t_link1_map)
        target=(tf@np.r_[point,1.])[:3]
        if not math.isfinite(floor_link1) or target[2] < floor_link1+.03:
            raise ValueError('grasp_below_floor_clearance')
        poses=[]
        for name,dz in (('pregrasp',.04),('grasp',0.),('lift',.06)):
            xyz=target+np.array([0.,0.,dz])
            poses.append((name,solve(xyz.tolist())))
        current=logical(d['joints'],d['offsets'])
        steps=[dict(action='grip',value=.008,label='open_empty_gripper')]
        minimum_tip_z=math.inf
        for name,q in poses:
            n=max(1,math.ceil(max(abs(a-b) for a,b in zip(current,q))/.03))
            for i in range(1,n+1):
                v=[a+(b-a)*i/n for a,b in zip(current,q)]
                if not inside(v,LIM): raise ValueError('path_outside_R6')
                xyz,_=arm_ik.fk(v)
                minimum_tip_z=min(minimum_tip_z,xyz[2])
                if xyz[2] < floor_link1+.025: raise ValueError('tip_floor_clearance_on_path')
                steps.append(dict(action='joints',value=v,raw_target=motor(v,d['offsets']),label=name))
            current=q
            if name=='grasp': steps.append(dict(action='grip',value=-.0095,label='close'))
        plan=dict(status='IK_candidate_requires_collision_and_execution_review',
                  method='analytic_IK_not_learned_VLA',steps=steps,start_raw=d['joints'],
                  offsets=d['offsets'],target_link1=target.tolist(),floor_link1=floor_link1,
                  min_sampled_tip_z=minimum_tip_z,whole_arm_collision_checked=False,
                  continuous_path_certified=False,actual_arm_command_allowed=False,
                  terminal='hold_after_attempt_no_carry_no_home_no_auto_open')
        payload=json.dumps(plan,sort_keys=True,separators=(',',':'),allow_nan=False).encode()
        plan['plan_sha256']=hashlib.sha256(payload).hexdigest()
        return plan
    except (ValueError,TypeError,KeyError) as exc:
        return dict(status='not_ready',reason=str(exc),steps=[],actual_arm_command_allowed=False)
