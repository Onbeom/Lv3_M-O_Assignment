"""Capture-only joint envelope LIM_CAPTURE (logical URDF radians, raw - saved offsets).

Used ONLY by the orbit-capture path (CaptureContract schema v4, r6_capture_move). Pick/VLA/IK paths keep
LIM_R6 through arm_frames.raw_safe unchanged. Center = user-chosen view v12 read3 (inside original OM-X, only
the R6 floor-pick wrist upper limit is violated). Envelope = center +/- per-joint margin, intersected with the
original OpenMANIPULATOR-X URDF limits shrunk by M. Nominal FCL proof: capture_limits_fcl.py ->
artifacts/capture_limits_v1/fcl_check.json (non-adjacent contacts 0, min distance >= MIN_CLEAR_M at all box
corners and edges sampled at <= 1 deg). Not a physical certificate: cables and real tolerances are not modelled.
"""
import hashlib, json, math
from arm_frames import MOTOR_LIMITS, inside, logical, vec

PI = math.pi
M = .05
READ3_LOGICAL = (0.07972, -0.8145, -0.32671, 1.65518)  # v12 read3 (user-chosen view), raw - saved offsets; JOINT_LIMIT_REVIEW.md §2
LIM_OMX = [(-PI * .9, PI * .9), (-PI * .57, PI * .5), (-PI * .3, PI * .44), (-PI * .57, PI * .65)]
MARGIN_DEG = (10., 10., 10., 10.)
MIN_CLEAR_M = .010
ENVELOPE_ID = 'capture_read3_v1'


def build(center=READ3_LOGICAL, margin_deg=MARGIN_DEG):
    out = []
    for c, m, (lo, hi) in zip(center, margin_deg, LIM_OMX):
        if not 0 < m <= 10:
            raise ValueError('capture margin must be in (0,10] deg')
        a, b = max(c - math.radians(m), lo + M), min(c + math.radians(m), hi - M)
        if not a < c < b:
            raise ValueError('capture center outside original OM-X envelope')
        out.append((a, b))
    return out


LIM_CAPTURE = build()


def limits_sha(limits=None):
    return hashlib.sha256(json.dumps([[round(a, 9), round(b, 9)] for a, b in (limits or LIM_CAPTURE)]).encode()).hexdigest()


def capture_inside(q):
    return inside(q, LIM_CAPTURE)


def capture_raw_safe(raw, offsets):
    """Capture path only. Same structure as arm_frames.raw_safe but with LIM_CAPTURE."""
    return offsets is not None and inside(raw, MOTOR_LIMITS) and inside(logical(raw, offsets), LIM_CAPTURE)


def corners(limits=None):
    lim = limits or LIM_CAPTURE
    return [[lim[j][(k >> j) & 1] for j in range(4)] for k in range(16)]


def edge_samples(limits=None, step_deg=1.):
    """All 32 box edges sampled at <= step_deg (corners included once)."""
    lim = limits or LIM_CAPTURE
    seen, out = set(), []
    for k in range(16):
        for j in range(4):
            if (k >> j) & 1:
                continue
            a = [lim[i][(k >> i) & 1] for i in range(4)]
            n = max(1, math.ceil(math.degrees(lim[j][1] - lim[j][0]) / step_deg))
            for s in range(n + 1):
                q = list(a); q[j] = lim[j][1] if s == n else lim[j][0] + (lim[j][1] - lim[j][0]) * s / n
                key = tuple(round(v, 9) for v in q)
                if key not in seen:
                    seen.add(key); out.append(q)
    return out
