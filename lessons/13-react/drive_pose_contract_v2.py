"""Drive-pose contract drive_v2 (Lv3 L3-29 R3, E1..E4). Pure, no ROS/device access. Not connected to any runtime yet
(12번 drive_v2 switch waits for the Codex reply, C6).

Centre and look poses = rank 1 of the pre-registered search drive_pose_v2b_search.py (prereg v2) in
artifacts/drive_pose_v2b_run1/search.json (SOURCE below). drive_read3_v1 (drive_pose_contract.py) is WITHDRAWN as the
drive pose (user 12-05: read3 not used); its file stays byte-unchanged for history and for the current 12번 code.

(i)  HOLD_TOL_RAD: arm is in the drive pose: every joint |q - centre| <= .03 rad (same meaning as v1).
Look poses (C3/E4): centre with joint1 +/- LOOK_THETA; every look step carries a zero wheel command.
E1 start rule: before starting from standstill and before the first forward motion after an in-place turn, every cell
     of the front rectangle x in [E1_X_MIN, ROBUST_FRONT_X + .02], |y| <= E1_HALF_WIDTH (E1 outline half width
     + .01) must be seen_clear (history or look accepted). Otherwise: do not start. Lv3 L3-30 F2: until the physical
     base front is measured (D4), E1_X_MIN = URDF base front .069 (not the Nav2 footprint .125), because after a turn or
     a reverse the cells between them may have been under the footprint. Replace with the measured front after D4.
E2 memory rule: while driving straight the blind band ahead may be covered by memory only if the motion between two
     accepted frames is shorter than BAND_MIN_M (and image stale > STALE_S stops). Values recorded below.
E4 rotation rule: an in-place turn only if every cell of the rotation disk (radius ROT_RADIUS_M = E1 outline disk) is
     seen_clear (history + look); one unseen cell -> no turn. Lv3 L3-30 F3: reverse along the path already driven only
     if every cell of that path is still valid in carry_cells (not invalidated by D1/D2/D4) AND the rear lidar is valid
     free; otherwise wait (stop, user decision 3).
Numbers are nominal model values (URDF, gravity estimate), not measured.
"""
import hashlib
import json
import math

CONTRACT_ID = 'drive_v2'
WITHDRAWN = {'drive_read3_v1': 'user 12-05: read3 not used as the drive pose; Lv3 L3-29 R3 (marker only, file unchanged)'}
CENTER_LOGICAL = (-0.1112, -0.7407, -0.7125, 1.9293)   # SOURCE rank 1 (= run3 Q1), 263 mA est. (x1.5 395)
LOOK_THETA_RAD = 1.0             # rank 1 look theta (history+look coverage .9819, 4 unseen cells in the model)
HOLD_TOL_RAD = .03
NAV2_FRONT_X = .125
URDF_FRONT_X = .069              # nominal base collision box front (approach_r6.BASE_FRONT_X); measured front: None (D4)
E1_X_MIN = URDF_FRONT_X          # Lv3 F2: widen E1 down to the URDF front until D4
ROBUST_FRONT_X = .175            # rank 1 robust front x (corners + extrinsic +/-2 deg)
E1_HALF_WIDTH = .18              # E1 outline half width .170 + .01 (width +.02)
ROT_RADIUS_M = .30               # prereg sweep radius; covers the E1 outline disk .2701
BAND_MIN_M = .20                 # rank 1 min straight band (centre + corners); .08/15 Hz = .0053, .08 x .5 s = .04
FRAME_HZ, STALE_S, V_MAX = 15., .5, .08
GRID_M = .025
SOURCE = dict(search='artifacts/drive_pose_v2b_run1/search.json',
              search_sha256='4e1ef7bf8449ebc4248d9bbae25b88fe3179d349215993382719111eeeb909e1',
              prereg_sha256='b0042fe26f2084d01c06b768f781972f7aaac7c64ba4af723ec4970a476d95a6',
              script_sha256='e60af5fa8229612d3c9f091f574d6b6569a1a3619c5d704c9cd72469e34f97b4', rank=1)
PI = math.pi
M = .05
LIM_OMX = ((-PI * .9, PI * .9), (-PI * .57, PI * .5), (-PI * .3, PI * .44), (-PI * .57, PI * .65))
LOOK_WHEELS = (0., 0.)


def look_poses():
    c = list(CENTER_LOGICAL)
    return (tuple([c[0] + LOOK_THETA_RAD] + c[1:]), tuple([c[0] - LOOK_THETA_RAD] + c[1:]))


def contract_sha():
    body = dict(id=CONTRACT_ID, center=[round(v, 9) for v in CENTER_LOGICAL], hold_tol_rad=HOLD_TOL_RAD,
                look=[[round(v, 9) for v in q] for q in look_poses()], e1=[E1_X_MIN, ROBUST_FRONT_X, E1_HALF_WIDTH],
                rot_radius=ROT_RADIUS_M, band_min=BAND_MIN_M, source=SOURCE)
    return hashlib.sha256(json.dumps(body, sort_keys=True).encode()).hexdigest()


def _vec4(v):
    if not isinstance(v, (list, tuple)) or len(v) != 4:
        raise ValueError('4 joints required')
    out = [float(x) for x in v]
    if not all(math.isfinite(x) for x in out):
        raise ValueError('finite joints required')
    return out


def hold_error(logical_q):
    q = _vec4(logical_q)
    return max(abs(a - c) for a, c in zip(q, CENTER_LOGICAL))


def in_drive_pose(logical_q):
    try:
        return hold_error(logical_q) <= HOLD_TOL_RAD
    except (TypeError, ValueError):
        return False


def look_steps():
    """C3: arm-only steps, each with a zero wheel command, ending back at the centre."""
    return [dict(arm=list(q), wheels=LOOK_WHEELS) for q in look_poses() + (tuple(CENTER_LOGICAL),)]


def _cells(xr, yr):
    i0, i1 = math.floor(xr[0] / GRID_M + 1e-9), math.ceil(xr[1] / GRID_M - 1e-9)
    j0, j1 = math.floor(yr[0] / GRID_M + 1e-9), math.ceil(yr[1] / GRID_M - 1e-9)
    return [((i + .5) * GRID_M, (j + .5) * GRID_M) for i in range(i0, i1) for j in range(j0, j1)]


def front_rect_cells():
    """E1 rectangle cell centres in base_footprint (x forward)."""
    return _cells((E1_X_MIN, ROBUST_FRONT_X + .02), (-E1_HALF_WIDTH, E1_HALF_WIDTH))


def rot_disk_cells():
    """E4 rotation disk cell centres in base_footprint (any cell whose square touches the disk)."""
    r = ROT_RADIUS_M; h = GRID_M / 2
    return [(x, y) for x, y in _cells((-r, r), (-r, r)) if math.hypot(max(abs(x) - h, 0), max(abs(y) - h, 0)) <= r]


def _all_seen(cells, seen_clear):
    for x, y in cells:
        try:
            if seen_clear(x, y) is not True:
                return False
        except Exception:
            return False
    return True


def start_allowed(seen_clear):
    """E1. seen_clear(x, y) in base_footprint -> True only for a seen_clear cell. Anything else -> do not start."""
    return _all_seen(front_rect_cells(), seen_clear)


def rotation_decision(seen_clear, reverse_path_valid=None, rear_lidar_free=None):
    """E4 + F3. 'rotate' only if the whole disk is seen_clear. Else 'reverse' only if reverse_path_valid is True (every
    cell of the driven path still in carry_cells now) and rear_lidar_free is True (valid free rear scan); else 'wait'."""
    if _all_seen(rot_disk_cells(), seen_clear):
        return 'rotate'
    return 'reverse' if reverse_path_valid is True and rear_lidar_free is True else 'wait'


def memory_cover_ok(frame_dt_s, v):
    """E2. Motion between accepted frames must be shorter than the visible band; stale frames stop."""
    try:
        dt, v = float(frame_dt_s), abs(float(v))
    except (TypeError, ValueError):
        return False
    if not (math.isfinite(dt) and math.isfinite(v)) or dt <= 0 or dt > STALE_S or v > V_MAX + 1e-9:
        return False
    return v * dt < BAND_MIN_M
