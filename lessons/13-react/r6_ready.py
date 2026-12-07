"""R6 start readiness gate (L3-24 A, C1, C4). Pure: no ROS, no publishing, no motion.

check_ready() only reads evidence and returns {'ok', 'reason', ...}. It never sends home/open or any command.
Any missing, stale or ambiguous evidence -> ok=False (fail-closed). Callers must not move wheels or arm on False
and must end the job without LLM replanning (vla_agent treats 'not_ready' as terminal).
"""
import math
import os
import drive_pose_contract as D
from arm_r6_safety import vector, scalar
from arm_frames import PROFILE, MOTOR_LIMITS, inside, logical

STILL_TOL_RAD = .01          # two consecutive joint samples must agree within this (j1..j4)
SAMPLE_MAX_AGE_S = .5        # same freshness as pick_r6_guard
CAMERA_MAX_AGE_S = .7        # same as RobotIO.observe default
GRIP_HOLDING_BAND = (-.0085, 0.)   # vla_agent.Executor.holding(): closed on something; heuristic, not a load sensor


def arm_mode(env=None):
    """'classic' only for the explicit value 'classic'; missing or unknown -> 'r6' (fail-closed, Lv3 C1)."""
    v = (os.environ if env is None else env).get('ARM_IK_LIM')
    return 'classic' if isinstance(v, str) and v.strip().lower() == 'classic' else 'r6'


def _fail(reason, **kw):
    return dict(ok=False, reason=reason, **kw)


def validate_arm_for_drive(snapshot, now):
    """Same checks as pick_r6_guard.validate_arm except the current-joint R6 range test, which the drive pose
    (j4 outside R6 by design) can never pass. Instead the Pi status must declare this exact drive contract
    (id + SHA), joints must be inside the motor command envelope AND within drive tolerance (i) (Lv3 R1 b).
    Only check_ready() may call this; pick/arm-target paths must not (AST test).
    Note: Pi motion_ready currently includes R6 raw_safe, so even with a drive declaration the Pi stays not ready
    until its motion_ready definition is changed in a separate reviewed Pi request.
    The current Pi status declares no drive contract -> always rejected (intended until a reviewed Pi change)."""
    if not isinstance(snapshot, tuple) or len(snapshot) != 2:
        raise ValueError('missing R6 status')
    d, received = snapshot
    if not isinstance(d, dict) or not 0 <= scalar(now) - scalar(received) <= .5:
        raise ValueError('R6 status stale')
    if (d.get('limits_profile') != PROFILE or d.get('limits_frame') != 'logical_urdf' or d.get('joint_state_frame') != 'raw_motor'
            or d.get('motion_ready') is not True or d.get('auto_home') is not False or d.get('fault')):
        raise ValueError('R6 profile/command rejected or not ready')
    if d.get('drive_contract_id') != D.CONTRACT_ID or d.get('drive_contract_sha256') != D.contract_sha():
        raise ValueError('Pi status does not declare drive contract ' + D.CONTRACT_ID)
    vector(d.get('offsets'), 4)
    if not inside(vector(d.get('joints'), 4), MOTOR_LIMITS):
        raise ValueError('current raw joints outside motor command envelope')
    if D.hold_error(logical(d['joints'], d['offsets'])) > D.HOLD_TOL_RAD:      # Lv3 R1(b): (i) inside the envelope check
        raise ValueError('current joints outside drive pose tolerance (i)')
    if not 0 <= scalar(d.get('joint_age_s')) <= .5:
        raise ValueError('joint measurement stale')
    if not 0 <= scalar(d.get('grip_age_s')) <= .5:
        raise ValueError('gripper measurement stale')
    scalar(d.get('gripper'))
    if type(d.get('status_seq')) is not int or d['status_seq'] < 0:
        raise ValueError('missing arm status generation')
    return d


def check_ready(arm_snapshot, now, joint_samples, camera_age_s, pi_idle_confirmed, load_state):
    """arm_snapshot: (arm_status dict, received monotonic), same shape as pick_r6_guard.validate_arm.
    joint_samples: list of (monotonic_t, raw[4]) from /joint_states, newest last.
    load_state: dict with explicit booleans held / load_unknown (None -> unknown -> not ready)."""
    try:
        d = validate_arm_for_drive(arm_snapshot, now)
    except (ValueError, TypeError, KeyError) as e:
        return _fail('arm_status_invalid', detail=str(e))
    if not isinstance(load_state, dict) or load_state.get('held') is not False or load_state.get('load_unknown') is not False:
        return _fail('load_state_unknown_or_loaded')
    try:
        grip = float(d.get('gripper'))
    except (TypeError, ValueError):
        return _fail('gripper_missing')
    if not math.isfinite(grip) or GRIP_HOLDING_BAND[0] < grip < GRIP_HOLDING_BAND[1]:
        return _fail('gripper_may_hold_object', gripper=grip)
    if pi_idle_confirmed is not True:
        return _fail('pi_idle_unconfirmed')
    try:
        cam = float(camera_age_s)
    except (TypeError, ValueError):
        return _fail('camera_missing')
    if not (math.isfinite(cam) and 0 <= cam <= CAMERA_MAX_AGE_S):
        return _fail('camera_stale', camera_age_s=camera_age_s)
    off = d['offsets']
    try:
        lg = logical(d['joints'], off)
    except (TypeError, ValueError):
        return _fail('joints_invalid')
    err = D.hold_error(lg)
    if err > D.HOLD_TOL_RAD:          # tolerance (i) only; study range (ii) is never a pass criterion
        return _fail('not_in_drive_pose', contract_id=D.CONTRACT_ID, hold_error_rad=round(err, 5), logical=[round(v, 5) for v in lg])
    if not isinstance(joint_samples, (list, tuple)) or len(joint_samples) < 2:
        return _fail('joint_samples_missing')
    try:
        (t1, a), (t2, b) = joint_samples[-2], joint_samples[-1]
        t1, t2 = float(t1), float(t2)
        a, b = [float(x) for x in a][:4], [float(x) for x in b][:4]
    except (TypeError, ValueError):
        return _fail('joint_samples_invalid')
    if len(a) != 4 or len(b) != 4 or not all(math.isfinite(x) for x in a + b):
        return _fail('joint_samples_invalid')
    if not (0 <= now - t2 <= SAMPLE_MAX_AGE_S and 0 <= now - t1 <= SAMPLE_MAX_AGE_S and t1 < t2):
        return _fail('joint_samples_stale')
    if max(abs(x - y) for x, y in zip(a, b)) > STILL_TOL_RAD:
        return _fail('arm_moving')
    for raw in (a, b):               # samples themselves must also be in the drive pose (tolerance (i))
        if D.hold_error(logical(raw, off)) > D.HOLD_TOL_RAD:
            return _fail('not_in_drive_pose', contract_id=D.CONTRACT_ID)
    return dict(ok=True, reason='ready', contract_id=D.CONTRACT_ID, contract_sha256=D.contract_sha(), hold_error_rad=round(err, 5))


def drive_hold_ok(raw, offsets):
    """While wheels move: arm must stay within tolerance (i); False -> stop wheels."""
    try:
        return D.in_drive_pose(logical(raw, offsets))
    except (TypeError, ValueError):
        return False
