"""Wheel-only approach for R6 (L3-24 B, C2, C3). Pure state machine: no ROS, no publishing.

Obstacle points scan_xy are 2D points in base_footprint from lidar and/or depth. The lidar plane is above the
standing products (h133/h170 may be partly or fully below it), so low obstacles need depth points; this module
cannot tell which sensor produced a point.

ApproachController.step(obs) returns one intent:
  {'kind':'twist','vx','wz','command_id'}  -> caller forwards ONLY as /robot_task twist (Pi pi_exec_cont), never /cmd_vel
  {'kind':'stop','reason'}                 -> terminal; caller sends twist 0 + stop
  {'kind':'arrived','approached':{...}}    -> terminal; fields for RecycleMission 'approached'
There is no arm or gripper output at all. The arm must stay in the drive pose (drive_read3_v1 tolerance (i)).

arrived requires all of (Lv3 C3, handover note (a)):
  (1) grasp candidate decision == 'candidate' (recycle_grasp_candidate; 'hold' and 'reobserve' never count),
  (2) reachable_nominal: an R6 IK solution exists for its grasp point converted to base_footprint (nominal URDF + oracle TF;
      NOT measured; joint limits fixed to arm_ik.LIM_R6 regardless of ARM_IK_LIM, Codex R4),
  (3) base still >= SETTLE_S, then one newer observation that again satisfies (1) and (2).
Target selection must come from an approved gate. The current gates (classification_gate / calibrated_gate) have no
approved model/calibration, so real targets are 'hold' -> no approach starts. 'oracle' selection is test/mock only.
VLA: shadow proposals are recorded only; vla_drive_approved=True is refused (needs a separate review).

Frames and freshness (Codex VLA-SAFETY-CLAUDE-20261205-01 R1/R2):
  * the candidate grasp point is in the map ('world') frame of its producer. It is converted to base_footprint with the
    base pose in that frame at the SAME observation time (obs['base_pose_world'], stamp within TF_SYNC_S of candidate_t);
    standoff, IK, steering all use the converted point. Missing / non-finite / mismatched frame or stamp -> stop.
  * now must be finite and never go backwards; candidate_t / footprint / base pose stamps must be finite, not in the
    future and not older than CANDIDATE_MAX_AGE_S. A repeated old candidate never refreshes the lost timer.
  * any non-finite scan point -> stop (never dropped). An empty scan counts as clear only with scan_coverage_ok is True
    from the sensor adapter (valid returns / valid no-return over the corridor); NaN or missing returns are not clear.
  * arm measurement age (arm_age) must be fresh as well.
"""
import math
import arm_ik
from r6_ready import drive_hold_ok

# Pre-recorded constants (Lv3 C2). Frame: base_footprint, metres / seconds / rad.
MAX_VX, MAX_WZ = .08, .20               # user decision (AGENTS); caller may only lower them
BASE_FRONT_X = .069                     # nominal base collision box front (not a measured footprint)
BASE_HALF_WIDTH = .153                  # nominal waffle half width
CORRIDOR_MARGIN = .05                   # each side
LOOKAHEAD_M = .40                       # front corridor length checked for obstacles
FRONT_MIN_CLEAR_M = .15                 # obstacle in corridor closer than this to the base front -> stop
ROTATE_CLEAR_M = .30                    # any non-target point within this radius of the base origin -> no rotation
TARGET_HULL_MARGIN_M = .02              # obstacle points within this of the target footprint convex hull are the target (Lv3 D2)
STANDOFF_MIN_M = .10                    # target grasp point closer than this to the base front -> stop (never push)
TARGET_CLEAR_MIN_M = .04                # nearest target footprint point closer than this to the base front -> stop (Lv3 D1)
SCAN_MAX_AGE_S = .5
IMAGE_MAX_AGE_S = .5
ODOM_MAX_AGE_S = .5
CANDIDATE_MAX_AGE_S = .5                # candidate / footprint observation older than this -> stop (Codex R2)
ARM_MAX_AGE_S = .5                      # arm joint measurement age used for drive_hold_ok
TF_SYNC_S = .02                         # base pose stamp must match the candidate observation stamp within this
LOST_S = 1.0                            # no 'candidate' for this long -> stop
SETTLE_S = 1.0
TIMEOUT_S = 60.                         # same as RecycleMission 'approach'
BEARING_TOL = .10                       # rotate in place first if |bearing| larger
STILL_VX, STILL_WZ = .01, .02
LINK1_IN_BASE = (-.092, 0., .101)       # nominal URDF base_footprint -> link1 (test checks against the URDF)
PHI_RANGE = (.8, 1.6)                   # tool angle window used for nominal reachability (teacher grasp 1.0~1.3)
REACH_BASIS = 'nominal_urdf_oracle_tf'


def _r6_inside(j):
    return j is not None and all(lo <= v <= hi for v, (lo, hi) in zip(j, arm_ik.LIM_R6))


def reachable_nominal(grasp_point_base):
    """R6 IK exists for the grasp point (base_footprint), tool angle in PHI_RANGE. Nominal only.
    Codex R4: arm_ik.ik_phi checks the process-global arm_ik.LIM (ARM_IK_LIM may select classic). Every returned solution
    is re-checked against arm_ik.LIM_R6 here, so the answer never depends on the environment. (LIM_R6 is inside
    LIM_CLASSIC and ik_phi returns the single elbow-up solution, so the result equals an R6-only IK.)"""
    try:
        x, y, z = (float(v) for v in grasp_point_base)
    except (TypeError, ValueError):
        return False
    if not all(math.isfinite(v) for v in (x, y, z)):
        return False
    lx, ly, lz = x - LINK1_IN_BASE[0], y - LINK1_IN_BASE[1], z - LINK1_IN_BASE[2]
    phi = PHI_RANGE[1]
    while phi >= PHI_RANGE[0] - 1e-9:
        if _r6_inside(arm_ik.ik_phi(lx, ly, lz, phi)):
            return True
        phi -= .05
    return False


def _cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def convex_hull(points):
    """Monotone chain, counter-clockwise, no repeated end point. Fewer than 3 distinct non-collinear points -> None."""
    pts = sorted(set(points))
    if len(pts) < 3:
        return None
    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and _cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and _cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    hull = lower[:-1] + upper[:-1]
    return hull if len(hull) >= 3 else None


def hull_distance(p, hull):
    """0 inside the convex hull, else distance to its boundary."""
    inside = all(_cross(hull[i], hull[(i + 1) % len(hull)], p) >= 0 for i in range(len(hull)))
    if inside:
        return 0.
    best = math.inf
    for i in range(len(hull)):
        a, b = hull[i], hull[(i + 1) % len(hull)]
        dx, dy = b[0] - a[0], b[1] - a[1]
        t = max(0., min(1., ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)))
        best = min(best, math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy))
    return best


def target_footprint(raw):
    """Plane projection [x,y] of the target depth-cluster points (base frame) -> (points, hull) or (None, None)."""
    try:
        pts = [(float(p[0]), float(p[1])) for p in raw]
    except (TypeError, ValueError, IndexError):
        return None, None
    if not pts or not all(math.isfinite(v) for p in pts for v in p):
        return None, None
    hull = convex_hull(pts)
    return (pts, hull) if hull is not None else (None, None)


def _finite(*vals):
    try:
        return all(math.isfinite(float(v)) for v in vals)
    except (TypeError, ValueError):
        return False


def world_to_base(p, pose):
    """p = [x, y, z] in pose['frame']; pose = base_footprint pose (x, y, yaw) in that frame. z is kept (both on the floor)."""
    dx, dy = p[0] - pose['x'], p[1] - pose['y']
    c, s = math.cos(pose['yaw']), math.sin(pose['yaw'])
    return [c * dx + s * dy, -s * dx + c * dy, p[2]]


def _fresh(age, limit):
    try:
        a = float(age)
    except (TypeError, ValueError):
        return False
    return math.isfinite(a) and 0 <= a <= limit


class ApproachController:
    def __init__(self, command_id, target, t0, max_vx=MAX_VX, max_wz=MAX_WZ, oracle_allowed=False, vla_drive_approved=False):
        if vla_drive_approved is not False:
            raise ValueError('VLA wheel output is not approved for R6 approach (shadow only)')
        if not (0 < max_vx <= MAX_VX and 0 < max_wz <= MAX_WZ):
            raise ValueError('speed caps must be within the user limits')
        self.command_id, self.t0 = command_id, float(t0)
        self.max_vx, self.max_wz = float(max_vx), float(max_wz)
        sel = target.get('selection') if isinstance(target, dict) else None
        self.blocked = None
        if sel == 'oracle' and oracle_allowed is not True:
            self.blocked = 'oracle_target_not_allowed'
        elif sel not in ('approved', 'oracle'):
            self.blocked = 'target_selection_hold'
        self.target = target
        self.last_candidate_t = float(t0)
        self.last_now = float(t0)
        self.settle_since = None
        self.settle_obs_after = None
        self.done = False
        self.shadow = []

    def _stop(self, reason, **kw):
        self.done = True
        return dict(kind='stop', reason=reason, command_id=self.command_id, **kw)

    def _twist(self, vx, wz):
        return dict(kind='twist', vx=max(-self.max_vx, min(self.max_vx, vx)), wz=max(-self.max_wz, min(self.max_wz, wz)),
                    command_id=self.command_id)

    def step(self, o):
        """o keys: now, command_id, stop, candidate(dict|None, with 'frame'), candidate_t, image_age, odom=(vx,wz), odom_age,
        scan_xy=list of [x,y] (base frame), scan_age, scan_coverage_ok, arm_raw, arm_offsets, arm_age, vla_shadow=(vx,wz)|None,
        base_pose_world=dict(frame, x, y, yaw, stamp): base_footprint pose at the candidate observation time,
        target_footprint_xy = plane projection [x,y] of the target depth cluster (base_footprint at target_footprint_t);
        missing -> no exclusion and no forward motion toward the target (fail-closed)."""
        if self.done:
            return dict(kind='stop', reason='already_finished', command_id=self.command_id)
        if self.blocked:
            return self._stop(self.blocked)
        if not isinstance(o, dict):
            return self._stop('malformed_observation')
        if o.get('vla_shadow') is not None:
            self.shadow.append((o.get('now'), o.get('vla_shadow')))      # record only; never commanded
        if o.get('stop') is True:
            return self._stop('stop_requested')
        if o.get('command_id') != self.command_id:
            return self._stop('superseded_by_new_command')
        try:
            now = float(o['now'])
        except (KeyError, TypeError, ValueError):
            return self._stop('malformed_observation')
        if not math.isfinite(now):
            return self._stop('clock_invalid')
        if now < self.last_now:
            return self._stop('clock_regressed')
        self.last_now = now
        if now - self.t0 > TIMEOUT_S:
            return self._stop('timeout')
        if not _fresh(o.get('image_age'), IMAGE_MAX_AGE_S):
            return self._stop('image_stale')
        if not _fresh(o.get('odom_age'), ODOM_MAX_AGE_S):
            return self._stop('odom_stale')
        if not _fresh(o.get('scan_age'), SCAN_MAX_AGE_S) or not isinstance(o.get('scan_xy'), (list, tuple)):
            return self._stop('scan_stale')
        if o.get('scan_coverage_ok') is not True:
            return self._stop('scan_coverage_unknown')
        if not _fresh(o.get('arm_age'), ARM_MAX_AGE_S):
            return self._stop('arm_measurement_stale')
        if not drive_hold_ok(o.get('arm_raw'), o.get('arm_offsets')):
            return self._stop('arm_left_drive_pose')
        c = o.get('candidate')
        dec = c.get('decision') if isinstance(c, dict) else None
        if dec == 'hold':
            return self._stop('perception_hold', detail=c.get('reason'))
        gp = gw = ct = None
        if dec == 'candidate':
            try:
                gw = [float(v) for v in c['grasp_point_world']]
                if len(gw) != 3 or not all(math.isfinite(v) for v in gw):
                    raise ValueError
            except (KeyError, TypeError, ValueError):
                return self._stop('candidate_malformed')
            if not _finite(o.get('candidate_t')):
                return self._stop('candidate_time_invalid')
            ct = float(o['candidate_t'])
            if ct > now or now - ct > CANDIDATE_MAX_AGE_S:
                return self._stop('candidate_stale', candidate_age_s=round(now - ct, 3))
            if ct < self.last_candidate_t:
                return self._stop('candidate_out_of_order')
            pose = o.get('base_pose_world')
            if not isinstance(pose, dict) or not _finite(*(pose.get(k) for k in ('x', 'y', 'yaw', 'stamp'))):
                return self._stop('tf_missing')
            if not isinstance(c.get('frame'), str) or c.get('frame') != pose.get('frame'):
                return self._stop('candidate_frame_mismatch')
            pt = float(pose['stamp'])
            if pt > now or abs(pt - ct) > TF_SYNC_S:
                return self._stop('tf_not_synchronised')
            gp = world_to_base(gw, {k: float(pose[k]) for k in ('x', 'y', 'yaw')})
            self.last_candidate_t = ct
        if now - self.last_candidate_t > LOST_S:
            return self._stop('target_lost')
        # obstacles (C2): corridor ahead and rotation radius, target points excluded
        try:
            pts = [(float(p[0]), float(p[1])) for p in o['scan_xy']]
        except (TypeError, ValueError, IndexError):
            return self._stop('scan_malformed')
        if not all(math.isfinite(p[0]) and math.isfinite(p[1]) for p in pts):
            return self._stop('scan_invalid')              # NaN/Inf never becomes 'clear' (Codex R2)
        foot = hull = None
        if gp is not None and o.get('target_footprint_xy') is not None:
            ft = o.get('target_footprint_t')
            if not _finite(ft) or abs(float(ft) - ct) > TF_SYNC_S:
                return self._stop('target_footprint_not_synchronised')
            foot, hull = target_footprint(o.get('target_footprint_xy'))
        def is_target(p):              # D2: only the target cluster hull + margin; no cluster -> nothing excluded
            return hull is not None and hull_distance(p, hull) <= TARGET_HULL_MARGIN_M
        others = [p for p in pts if not is_target(p)]
        half = BASE_HALF_WIDTH + CORRIDOR_MARGIN
        ahead = [p[0] - BASE_FRONT_X for p in others if abs(p[1]) <= half and BASE_FRONT_X <= p[0] <= BASE_FRONT_X + LOOKAHEAD_M]
        front_clear = min(ahead) if ahead else math.inf
        near_rot = any(math.hypot(*p) <= ROTATE_CLEAR_M for p in others)
        if front_clear < FRONT_MIN_CLEAR_M:
            return self._stop('obstacle_ahead', clearance_m=round(front_clear, 3))
        if gp is None:
            self.settle_since = None
            return self._twist(0., 0.)          # reobserve / no candidate: hold still while LOST_S runs
        if gp[0] - BASE_FRONT_X < STANDOFF_MIN_M:
            return self._stop('standoff_violation', standoff_m=round(gp[0] - BASE_FRONT_X, 3))
        if foot is None:
            return self._stop('target_footprint_missing')     # D1 (2) cannot be checked
        near = min(p[0] for p in foot) - BASE_FRONT_X
        if near < TARGET_CLEAR_MIN_M:
            return self._stop('target_clearance_violation', target_clear_m=round(near, 3))
        reach = reachable_nominal(gp)
        try:
            vx_o, wz_o = (float(v) for v in o.get('odom'))
        except (TypeError, ValueError):
            return self._stop('odom_stale')
        if not (math.isfinite(vx_o) and math.isfinite(wz_o)):
            return self._stop('odom_invalid')
        still = abs(vx_o) <= STILL_VX and abs(wz_o) <= STILL_WZ
        if reach:
            if not still:
                self.settle_since = None
                return self._twist(0., 0.)
            if self.settle_since is None:
                self.settle_since = now
                return self._twist(0., 0.)
            if now - self.settle_since < SETTLE_S:
                return self._twist(0., 0.)
            if self.settle_obs_after is None:
                self.settle_obs_after = self.settle_since + SETTLE_S
            if ct <= self.settle_obs_after:
                return self._twist(0., 0.)      # wait for an observation newer than the settle period
            self.done = True
            return dict(kind='arrived', command_id=self.command_id, approached=dict(
                base_stopped=True, within_grasp_range=True, within_grasp_range_basis=REACH_BASIS, reachable_nominal=True,
                grasp_pose_certified=False, grasp_point_world=gw, grasp_point_base=[round(v, 6) for v in gp],
                candidate_frame=c.get('frame'), candidate_t=ct, posture=c.get('posture'), yaw_defined=bool(c.get('yaw_defined')),
                candidate_id=c.get('candidate_id')))
        self.settle_since = self.settle_obs_after = None
        bearing = math.atan2(gp[1] - LINK1_IN_BASE[1], gp[0] - LINK1_IN_BASE[0])
        if abs(bearing) > BEARING_TOL:
            if near_rot:
                return self._stop('obstacle_in_rotation_radius')
            return self._twist(0., math.copysign(min(self.max_wz, 1.0 * abs(bearing)), bearing))
        remaining = (gp[0] - BASE_FRONT_X) - STANDOFF_MIN_M
        return self._twist(min(self.max_vx, max(.01, .5 * remaining)), max(-self.max_wz, min(self.max_wz, .8 * bearing)))
