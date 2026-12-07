"""ROS-free orbital task packet contract. No publisher, network or hardware execution.

Only fixture packets can be emitted. A real transport requires a separately reviewed adapter.
Joint targets from the rig are raw URDF radians; Pi arm_task expects relative radians.
"""
import math
import numpy as np
from arm_ik import LIM_R6
from arm_frames import raw_safe


def stopped(reason):
    return dict(state='stop',reason=reason,execution_allowed=False,packets=[
        {'topic':'/robot_task','data':{'action':'stop','value':0}},
        {'topic':'/arm_task','data':{'action':'stop'}}])


def packets(result,offsets,now,observation_stamp,fixture=False,calibration_verified=False,pi_profile_verified=False):
    if not isinstance(result,dict):return stopped('malformed_controller_output')
    if result.get('state')=='stop':return stopped(result.get('reason','controller_stop'))
    if fixture is not True:return stopped('real_transport_not_reviewed')
    if calibration_verified is not True or pi_profile_verified is not True:return stopped('unverified_calibration_or_pi_profile')
    try:
        if not all(math.isfinite(v) for v in (now,observation_stamp)) or not 0<=now-observation_stamp<=.2:return stopped('stale_or_future_control_sample')
        q=np.asarray(result['joints'],float);off=np.asarray(offsets,float);v=float(result['vx']);w=float(result['wz'])
        if result.get('state')!='model_command' or q.shape!=(4,) or off.shape!=(4,) or not np.isfinite(q).all() or not np.isfinite(off).all() or not math.isfinite(v) or not math.isfinite(w):return stopped('nonfinite_or_invalid_command')
        if not 0<=v<=.04 or abs(w)>.15:return stopped('orbit_speed_limit')
        if not raw_safe(q.tolist(),off.tolist()):return stopped('calibrated_R6_or_motor_limit')
        logical=(q-off).tolist()
        return dict(state='fixture_packets',execution_allowed=False,real_transport_implemented=False,
            coordination='fixture must check measured joints/TF before wheel displacement; publishing these packets is not authorized',
            raw_target=q.tolist(),packets=[{'topic':'/arm_task','data':{'action':'joints','value':logical,'label':'orbit_fixture'}},
                {'topic':'/robot_task','data':{'action':'twist','vx':v,'wz':w}}],
            expected_pi_twist_lease_s=.6)
    except (KeyError,TypeError,ValueError):return stopped('malformed_controller_output')
