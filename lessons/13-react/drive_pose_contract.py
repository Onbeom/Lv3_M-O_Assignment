"""Drive-pose contract drive_read3_v1 (L3-24 C4). Pure, no ROS/device access.

Centre = user-chosen driving view read3 (logical = raw - saved offsets). The user picked it for the wide floor
view ahead; it is NOT re-selected here and it is NOT a capture pose (0-BG). Its wrist j4 is outside the R6
floor-pick command range, so this is a separate contract; LIM_R6 (pick/VLA/IK) is unchanged and the withdrawn
capture contract capture_read3_v1 / LIM_CAPTURE is not used as this contract.

Two tolerances with different meanings (Lv3 C4):
 (i)  HOLD_TOL_RAD: "arm is in the drive pose / stays still while driving": every joint |q - centre| <= .03 rad.
      r6_ready and the wheel approach decide with (i) only. Leaving (i) while driving stops the wheels.
 (ii) STUDY_LIMITS = centre +/- 10 deg, intersected with original OM-X - .05: range used ONLY for the nominal
      FCL / camera-view study. It is never a pass criterion ("inside (ii)" does not mean "in the drive pose").
Real hold sag may exceed .03 rad; then the result is not_ready. The tolerance must not be relaxed for that.
"""
import hashlib
import json
import math

CONTRACT_ID = 'drive_read3_v1'
CENTER_LOGICAL = (0.07972, -0.8145, -0.32671, 1.65518)
HOLD_TOL_RAD = .03
STUDY_MARGIN_DEG = 10.
PI = math.pi
M = .05
LIM_OMX = ((-PI * .9, PI * .9), (-PI * .57, PI * .5), (-PI * .3, PI * .44), (-PI * .57, PI * .65))


def _study_limits():
    out = []
    for c, (lo, hi) in zip(CENTER_LOGICAL, LIM_OMX):
        a, b = max(c - math.radians(STUDY_MARGIN_DEG), lo + M), min(c + math.radians(STUDY_MARGIN_DEG), hi - M)
        if not a < c < b:
            raise ValueError('drive centre outside original OM-X envelope')
        out.append((a, b))
    return tuple(out)


STUDY_LIMITS = _study_limits()


def contract_sha():
    body = dict(id=CONTRACT_ID, center=[round(v, 9) for v in CENTER_LOGICAL], hold_tol_rad=HOLD_TOL_RAD,
                study_limits=[[round(a, 9), round(b, 9)] for a, b in STUDY_LIMITS])
    return hashlib.sha256(json.dumps(body, sort_keys=True).encode()).hexdigest()


def _vec4(v):
    if not isinstance(v, (list, tuple)) or len(v) != 4:
        raise ValueError('4 joints required')
    out = [float(x) for x in v]
    if not all(math.isfinite(x) for x in out):
        raise ValueError('finite joints required')
    return out


def hold_error(logical_q):
    """Max |q - centre| over j1..j4 (rad)."""
    q = _vec4(logical_q)
    return max(abs(a - c) for a, c in zip(q, CENTER_LOGICAL))


def in_drive_pose(logical_q):
    """Tolerance (i) only. Any invalid input -> False."""
    try:
        return hold_error(logical_q) <= HOLD_TOL_RAD
    except (TypeError, ValueError):
        return False


def in_study_range(logical_q):
    """Tolerance (ii): study range for FCL/view only. Never use as a pass criterion."""
    q = _vec4(logical_q)
    return all(a <= v <= b for v, (a, b) in zip(q, STUDY_LIMITS))
