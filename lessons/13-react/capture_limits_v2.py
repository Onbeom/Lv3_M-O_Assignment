"""Capture-only joint envelope v2 (Lv3 L3-14 C1/C6): side capture pose B-left, contract schema v5.

Separate module so capture_limits.py (v1, read3 envelope, bound by SHA in the v1 FCL proof and v13c) stays
byte-identical. Pick/VLA/IK paths keep LIM_R6 unchanged.
"""
import math
from arm_frames import MOTOR_LIMITS, inside, logical
from capture_limits import LIM_OMX, M, MIN_CLEAR_M, limits_sha, edge_samples, corners  # noqa: F401  (re-exported)
# Pose B-left from capture_pose_v2_search.py (CAPTURE_POSE_V2.md). joint1 = steady-state orbit value, not 90 deg.
# Lidar clearance at the user-measured 83 +- 8 mm: >= 13.69 mm over this envelope (lidar_measured_v2/report.json).
B_LEFT_LOGICAL = (1.333, -0.27303, 1.10982, -0.80752)
MARGIN_DEG_V2 = (15., 5., 5., 5.)
ENVELOPE_ID_V2 = 'capture_side_v2'
CAPTURE_SIDES_V2 = {'left': 1}             # side -> orbit direction (+1 = counter-clockwise). v13d carries B-left only.
INITIAL_RADIUS_RANGE_V2 = (.388, .70)      # Lv3 cap for the start radius (target centre to base centre), follow-up (1).
# The profile's initial_radius_range_m must lie inside this cap. Proposal for v13d (L3-15):
# static table (distance_table_v1.json) allowed [.43, .57]; the C4 lap re-simulation (lap_sim_v2/range_check.json:
# start heading +-5 deg x 9 odometry drifts, 40 px margin over the whole lap) narrows it to [.48, .53] m.
# .43~.47: heading -5 deg -> gaze_joint_limit at the start; .54+: product leaves the 40 px margin mid-lap.
VIEW_RADIUS_RANGE_V2 = (.48, .53)


def build_v2(center=B_LEFT_LOGICAL, margin_deg=MARGIN_DEG_V2):
    out = []
    for c, m, (lo, hi) in zip(center, margin_deg, LIM_OMX):
        if not 0 < m <= 15:
            raise ValueError('capture v2 margin must be in (0,15] deg')
        a, b = max(c - math.radians(m), lo + M), min(c + math.radians(m), hi - M)
        if not a < c < b:
            raise ValueError('capture v2 center outside original OM-X envelope')
        out.append((a, b))
    return out


LIM_CAPTURE_V2 = build_v2()


def capture_raw_safe_v2(raw, offsets):
    """Capture path v5 contract only. Same structure as capture_raw_safe with LIM_CAPTURE_V2."""
    return offsets is not None and inside(raw, MOTOR_LIMITS) and inside(logical(raw, offsets), LIM_CAPTURE_V2)
