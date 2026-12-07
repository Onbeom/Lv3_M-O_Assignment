"""Carry evidence rules v2 (L3-28 Q1/Q2/Q3, conditions C1/C2/C3). Pure logic: no ROS, no device, no motion.

Not connected to pc_all / RecycleMission (C6: wait for the Codex reply). verified_carry.py (v1) is unchanged.
Units: m, rad, s. Cells are integer (i, j) on a 2.5 cm world grid in the map frame.

Codex VLA-SAFETY-CLAUDE-20261205-01 (b) conditions (12-05 revision):
  D1 evidence validity: the map carries an explicit evidence contract (time sync, camera extrinsic, floor model, grid
     resolution/origin, outline contract). Any change -> all seen_clear invalid + stop. Every seen cell keeps the pose
     uncertainty at observation; a carry query needs the current pose uncertainty and drops cells whose
     observed + current uncertainty exceeds EVIDENCE_POS_MARGIN_M (re-observe). Unknown uncertainty -> stop.
     Numbers are nominal design values, not measured guarantees.
  D2 lidar obstacles are never released by time. A cell leaves the obstacle set only when a later VALID scan covered
     it as free (ray passed through). Occluded / invalid / missing returns are not free. Stale scan, invalid scan or a
     scan with the lidar plane blocked by arm/load -> stop, also while carrying.
  D3 set-aside: the expected outline + roll/fall area is reserved BEFORE release; after release the reservation stays
     until a re-observation succeeds; then the observed outline (+ margin, by the caller) replaces it with object id,
     last observed pose and spatial uncertainty. Picking it up again never frees cells without a new floor observation.
     Re-review D3-A (12-06): reserve stamp/plan kept, release recorded, and the re-observation is validated (same object,
     finite exact (x, y), strictly after the release) before ANY state change; failures keep the reservation + stop.
  D4 grip lost / new low object: invalidation covers arm, load and drop uncertainty (trace cells dilated by
     spread_m); unknown spread -> all seen_clear invalid. Stops are latched: no automatic resume.
"""
import hashlib
import json
import math

RES_M = .025
DEPTH_TRUST_SLANT_M = 1.0          # C1: camera floor evidence beyond this slant range stays unseen
OBJECT_MARGIN_M = .08              # D2 default (L3-27): camera object outline + .08
SCAN_MAX_AGE_S = .5                # D2: no valid lidar scan newer than this -> stop (also while carrying)
EVIDENCE_POS_MARGIN_M = .03        # D1: observed + current pose uncertainty above this -> cell needs re-observation (nominal)
EVIDENCE_CONTRACT_KEYS = ('time_sync', 'camera_extrinsic', 'floor_model', 'grid_res', 'grid_origin', 'outline_contract')
# (ii) localisation jump: one AMCL update moves differently from odom by more than this -> all seen_clear invalid + stop
JUMP_XY_M, JUMP_YAW_RAD = .05, math.radians(5.)
# (v) slow disagreement / contact suspicion over a sliding window -> cells traversed since last good invalid + stop
DRIFT_WINDOW_S, DRIFT_XY_M, DRIFT_YAW_RAD = 2.0, .04, math.radians(4.)
STALL_V_CMD_MIN, STALL_V_ODOM_MAX, STALL_TIME_S = .03, .01, .5
YAW_RATE_MISMATCH, YAW_RATE_TIME_S = .10, .5
# C2: set-aside limits
MAX_SET_ASIDE_PER_OBJECT, MAX_SET_ASIDE_TOTAL = 1, 3
SET_ASIDE_WALL_MIN_M, PLACE_TOL_M = .10, .03
# L3-31 G1: permanent lidar shadow (arm base link1 top .126 / link2 bottom .137 straddle the .132 scan plane).
# Azimuths in the base_scan frame (deg, 0 = forward, CCW +). Beams here are excluded from obstacle AND free
# (permanently unobserved); their invalid returns do not invalidate the scan. Nominal, conservative: union of the F4
# model (lidar 75/83/91 mm, slab half 10/15 mm, drive_v2 + look +-1.0) = |az| >= 153.43 deg, plus 3.43 deg margin.
# Changing it (e.g. to a measured value) needs a NEW version id + Lv3 confirmation, never an edit of this one.
LIDAR_SHADOW_MASK_V1 = dict(id='lidar_shadow_mask_v1', frame='base_scan', min_abs_az_deg=150.,
                            source='artifacts/f4_lidar_occlusion_v1 (nominal model, not measured)')
# Codex S2 (12-06): approved masks are bound to their exact fields (id + frame + boundary) by a hard-coded digest;
# an edited mask under the same id, an unknown id or an unsupported frame is refused. Excluding shadow beams never
# replaces coverage: the non-shadow sector must be covered by finite, valid beams with no angular gap above
# MAX_BEAM_GAP_DEG (nominal: LDS ~1 deg/beam); an empty / shadow-only / incomplete scan does not refresh the scan.
APPROVED_LIDAR_MASKS = {'lidar_shadow_mask_v1': 'f70b174687efbd9f88ee62cb1e8b6a7854478b5d47e59b8b234a02987bb1bc8f'}
SUPPORTED_SCAN_FRAMES = ('base_scan',)
MAX_BEAM_GAP_DEG = 2.0
# C3: look poses keep the wheels still
LOOK_WHEEL_CMD = (0., 0.)


class StopOperation(Exception):
    """Fail-closed: stop and report. reason is a short machine-readable string."""
    def __init__(self, reason):
        super().__init__(reason); self.reason = reason


class AssumptionViolation(StopOperation):
    pass


def _cell(c):
    if len(c) != 2 or not all(isinstance(x, int) and not isinstance(x, bool) for x in c):
        raise ValueError('integer cell required')
    return (c[0], c[1])


def _contract(c):
    if not isinstance(c, dict) or any(c.get(k) in (None, '') for k in EVIDENCE_CONTRACT_KEYS):
        raise ValueError('evidence contract needs ' + ', '.join(EVIDENCE_CONTRACT_KEYS))
    return {k: c[k] for k in EVIDENCE_CONTRACT_KEYS}


def _nonneg(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) and v >= 0


def _finite(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def in_shadow(az_deg, mask=LIDAR_SHADOW_MASK_V1):
    """True if the azimuth (deg, mask frame) lies in the permanent shadow (|wrapped az| >= min_abs_az_deg)."""
    a = (float(az_deg) + 180.) % 360. - 180.
    return abs(a) >= mask['min_abs_az_deg'] or a == -180.


def mask_digest(mask):
    return hashlib.sha256(json.dumps({k: mask[k] for k in ('id', 'frame', 'min_abs_az_deg')}, sort_keys=True).encode()).hexdigest()


def mask_approved(mask):
    """Codex S2: id registered, frame supported, boundary finite, and the exact fields match the registered digest."""
    try:
        return (isinstance(mask, dict) and mask.get('id') in APPROVED_LIDAR_MASKS and mask.get('frame') in SUPPORTED_SCAN_FRAMES
                and _finite(mask.get('min_abs_az_deg')) and mask_digest(mask) == APPROVED_LIDAR_MASKS[mask['id']])
    except (TypeError, KeyError):
        return False


def check_beams(beams, mask=LIDAR_SHADOW_MASK_V1, frame='base_scan'):
    """Codex S2 shared validation. Returns (reason, obstacle_hits, free_cells, n_masked); reason None = complete valid
    scan. Reasons: lidar_mask_unapproved, lidar_frame_mismatch, lidar_scan_invalid (non-finite az / invalid beam
    outside the mask), lidar_scan_incomplete (no beams outside the mask, or an angular gap > MAX_BEAM_GAP_DEG)."""
    if not mask_approved(mask): return 'lidar_mask_unapproved', [], [], 0
    if frame != mask['frame']: return 'lidar_frame_mismatch', [], [], 0
    if not isinstance(beams, (list, tuple)): return 'lidar_scan_invalid', [], [], 0
    obst, free, masked, azs = [], [], 0, []
    for b in beams:
        az = b.get('az_deg') if isinstance(b, dict) else None
        if not _finite(az): return 'lidar_scan_invalid', [], [], 0
        if in_shadow(az, mask):
            masked += 1; continue
        if b.get('valid') is not True: return 'lidar_scan_invalid', [], [], 0
        azs.append((float(az) + 180.) % 360. - 180.)
        free.extend(b.get('free') or ())
        if b.get('hit') is not None: obst.append(b['hit'])
    if not azs: return 'lidar_scan_incomplete', [], [], masked
    lim = mask['min_abs_az_deg']; pts = [-lim] + sorted(azs) + [lim]
    if max(b - a for a, b in zip(pts, pts[1:])) > MAX_BEAM_GAP_DEG: return 'lidar_scan_incomplete', [], [], masked
    return None, obst, free, masked


def _xy(v):
    """Exactly two finite numbers -> (x, y) floats, else None (D3-A)."""
    if not isinstance(v, (list, tuple)) or len(v) != 2 or not all(_finite(x) for x in v):
        return None
    return (float(v[0]), float(v[1]))


class EvidenceMap:
    def __init__(self, revision, contract):
        if not revision: raise ValueError('explicit map revision required')
        self.revision = revision
        self.contract = _contract(contract)
        self.seen = {}          # cell -> (stamp, pose uncertainty at observation) (seen_clear; no time limit)
        self.blocked = {}       # cell -> stamp (camera object incl. margin)
        self.placed = {}        # object id -> set(cells) (set aside by us, observed; invisible to lidar)
        self.reserved = {}      # object id -> set(cells) (D3: reserved before release, until re-observed)
        self.objects = {}       # object id -> dict(pose, uncertainty_m, stamp) last observation
        self.lidar = {}         # cell -> stamp of the obstacle return (D2: no time decay)
        self.scan = None        # (stamp, valid, plane_clear) of the last scan
        self.trace = []         # (stamp, cell) traversed, for (iii)/(v) invalidation
        self.stopped = None

    def _rev(self, revision):
        if revision != self.revision:
            self.seen.clear(); self.stopped = 'revision_changed'
            raise StopOperation('revision_changed')

    def _alive(self):
        if self.stopped: raise StopOperation(self.stopped)

    def _halt(self, reason, clear=False):
        if clear: self.seen.clear()
        self.stopped = reason
        raise StopOperation(reason)

    def check_contract(self, contract):
        """D1: time sync / extrinsic / floor model / grid / outline contract must be unchanged."""
        try:
            same = _contract(contract) == self.contract
        except ValueError:
            same = False
        if not same: self._halt('evidence_contract_changed', clear=True)

    def _blocked_any(self, c):
        return c in self.blocked or any(c in s for s in self.placed.values()) or any(c in s for s in self.reserved.values())

    # ---- evidence in ----
    def camera_floor(self, cells_with_slant, stamp, revision, depth_calibrated=False, plane_fit_ok=False,
                     contract=None, pose_unc_m=None):
        """C1: only calibrated depth with a confirmed floor plane counts; colour-only or far cells stay unseen.
        D1: contract must match; pose_unc_m = localisation uncertainty at this observation (unknown -> nothing counts)."""
        self._alive(); self._rev(revision); self.check_contract(contract)
        if depth_calibrated is not True or plane_fit_ok is not True or not _nonneg(pose_unc_m): return 0
        if pose_unc_m > EVIDENCE_POS_MARGIN_M: return 0
        n = 0
        for c, slant in cells_with_slant:
            c = _cell(c)
            if not (isinstance(slant, (int, float)) and math.isfinite(slant) and 0 < slant <= DEPTH_TRUST_SLANT_M): continue
            if self._blocked_any(c): continue
            old = self.seen.get(c)
            self.seen[c] = (stamp, pose_unc_m) if old is None or pose_unc_m <= old[1] else old; n += 1
        return n

    def camera_object(self, footprint, margin_cells, stamp, revision, known_id=None):
        """New object seen. (vi): footprint on a seen_clear cell breaks 'no new trash' -> blocked + stop."""
        self._alive(); self._rev(revision)
        fp = {_cell(c) for c in footprint}
        mine = self.placed.get(known_id, set()) if known_id is not None else set()
        hit = sorted(c for c in fp if c in self.seen and c not in mine)
        for c in fp | {_cell(c) for c in margin_cells}:
            self.blocked[c] = stamp; self.seen.pop(c, None)
        if hit:
            self.stopped = 'assumption_violation_new_object_on_seen_clear'
            raise AssumptionViolation(self.stopped)

    def lidar_scan(self, stamp, obstacle_cells, free_cells, valid, plane_clear):
        """D2. obstacle_cells: cells with a valid return. free_cells: cells a VALID ray passed through before its return
        (or a valid max-range no-return). Occluded, invalid or missing returns must not be listed as free.
        valid/plane_clear False -> stop (a blocked lidar plane while carrying is a stop condition)."""
        self._alive()
        if not (isinstance(stamp, (int, float)) and math.isfinite(stamp)): self._halt('lidar_scan_invalid')
        if self.scan is not None and stamp < self.scan[0]: self._halt('lidar_scan_out_of_order')
        self.scan = (stamp, valid is True, plane_clear is True)
        if valid is not True: self._halt('lidar_scan_invalid')
        if plane_clear is not True: self._halt('lidar_plane_blocked_by_carry_pose')
        for c in free_cells:
            c = _cell(c)
            if c in self.lidar and self.lidar[c] < stamp: del self.lidar[c]
        for c in obstacle_cells: self.lidar[_cell(c)] = stamp

    def lidar_beams(self, stamp, beams, plane_clear, mask=LIDAR_SHADOW_MASK_V1, frame='base_scan'):
        """L3-31 G1 entry for per-beam data. beams: list of dict(az_deg, valid, free=[cells], hit=cell|None) with az in
        the mask frame. A beam inside the approved permanent shadow mask is dropped (neither obstacle nor free; its
        invalid return does not invalidate the scan). Codex S2: unapproved/edited mask, frame mismatch, an invalid beam
        outside the mask, or an empty/shadow-only/incomplete scan -> stop WITHOUT refreshing the scan. Then the usual
        D2 update (lidar_scan) with the remaining beams."""
        self._alive()
        why, obst, free, masked = check_beams(beams, mask, frame)
        if why is not None: self._halt(why)
        self.scan_mask = (mask['id'], masked)
        self.lidar_scan(stamp, obst, free, True, plane_clear)

    def lidar_obstacle(self, cells, stamp):
        """Obstacle returns only (no free information): nothing is ever released here."""
        for c in cells: self.lidar[_cell(c)] = stamp

    def traversed(self, cell, stamp):
        self.trace.append((stamp, _cell(cell)))

    # ---- invalidation (ii)(iii)(v) ----
    def localisation_update(self, d_amcl, d_odom, revision, relocalised=False):
        """d_* = (dx, dy, dyaw) of one update. (ii) jump or relocalisation -> all seen_clear invalid + stop."""
        self._rev(revision)
        ex, ey, eyaw = (a - b for a, b in zip(d_amcl, d_odom))
        if relocalised or math.hypot(ex, ey) > JUMP_XY_M or abs(math.atan2(math.sin(eyaw), math.cos(eyaw))) > JUMP_YAW_RAD:
            self._halt('localisation_jump', clear=True)

    def _drop_since(self, t0, reason, spread_m=0.):
        """Invalidate trace cells since t0, dilated by spread_m (D4: arm, load, drop uncertainty)."""
        k = math.ceil(spread_m / RES_M - 1e-9)
        for t, c in self.trace:
            if t >= t0:
                for di in range(-k, k + 1):
                    for dj in range(-k, k + 1):
                        if math.hypot(di, dj) * RES_M <= spread_m + 1e-9: self.seen.pop((c[0] + di, c[1] + dj), None)
        self._halt(reason)

    def drift_check(self, window_err, last_good_stamp):
        """(v) window_err = (dx, dy, dyaw) AMCL-vs-odom over DRIFT_WINDOW_S."""
        ex, ey, eyaw = window_err
        if math.hypot(ex, ey) > DRIFT_XY_M or abs(eyaw) > DRIFT_YAW_RAD:
            self._drop_since(last_good_stamp, 'odom_amcl_mismatch')

    def contact_check(self, v_cmd, v_odom, w_cmd, w_imu, duration, last_good_stamp):
        """(v) contact suspicion: commanded motion not happening, or yaw rate disagreement, for long enough."""
        stall = abs(v_cmd) >= STALL_V_CMD_MIN and abs(v_odom) <= STALL_V_ODOM_MAX and duration >= STALL_TIME_S
        yaw = abs(w_cmd - w_imu) > YAW_RATE_MISMATCH and duration >= YAW_RATE_TIME_S
        if stall or yaw: self._drop_since(last_good_stamp, 'contact_suspected')

    def grip_lost(self, last_ok_stamp, spread_m=None):
        """(iii)/D4 dropped item may lie anywhere the arm/load passed plus drop scatter: trace cells since last ok
        dilated by spread_m (caller: carry outline half-width + drop uncertainty). Unknown spread -> all seen invalid."""
        if not _nonneg(spread_m): self._halt('grip_lost', clear=True)
        self._drop_since(last_ok_stamp, 'grip_lost', spread_m)

    # ---- queries ----
    def lidar_ok(self, now):
        """D2: a valid scan with a clear lidar plane, not older than SCAN_MAX_AGE_S."""
        if self.scan is None or not (self.scan[1] and self.scan[2]) or not 0 <= now - self.scan[0] <= SCAN_MAX_AGE_S:
            self._halt('lidar_scan_stale')

    def carry_cells(self, now, pose_unc_m=None):
        """Cells usable while carrying: seen_clear minus camera objects, set-aside / reserved objects and every lidar
        obstacle not yet re-covered as free. D1: cells whose observed + current pose uncertainty exceeds the margin are
        invalidated (need re-observation). D2: stale/invalid lidar -> stop."""
        self._alive()
        if not _nonneg(pose_unc_m): self._halt('pose_uncertainty_unknown')
        self.lidar_ok(now)
        for c in [c for c, (_, u) in self.seen.items() if u + pose_unc_m > EVIDENCE_POS_MARGIN_M]:
            del self.seen[c]
        out = set(self.seen) - set(self.blocked) - set(self.lidar)
        for s in list(self.placed.values()) + list(self.reserved.values()): out -= s
        return out

    def carry_start_allowed(self, lidar_plane_clear):
        """(iv) arm or load must not block the lidar plane."""
        self._alive()
        if lidar_plane_clear is not True: raise StopOperation('lidar_plane_blocked_by_carry_pose')
        return True


class SetAsidePlanner:
    """D policy with a small A at the decision point (Q2/C2)."""
    def __init__(self, evidence):
        self.ev = evidence; self.count = {}; self.total = 0
        self.meta = {}       # obj_id -> reserve_stamp, planned_xy, release_stamp (D3-A)

    def candidates_ok(self, cand, route_cells, wall_dist, bin_front_cells, now, replan_ok):
        """cand: dict(id, cells, wall_dist_m). All C2 mandatory conditions; replan_ok(cand)->bool re-plans with the item there.
        cand['cells'] must already include the D3 roll/fall area. Lidar obstacles never decay (D2)."""
        cells = {_cell(c) for c in cand['cells']}
        self.ev.lidar_ok(now)
        return (cells <= set(self.ev.seen) and not (cells & set(self.ev.lidar)) and not (cells & set(route_cells))
                and not (cells & set(bin_front_cells)) and wall_dist >= SET_ASIDE_WALL_MIN_M and replan_ok(cand) is True)

    def choose(self, blockers, drops, score):
        """blockers: object ids blocking; drops: list of (blocker_id, cand) already filtered by candidates_ok.
        score(blocker_id, cand) -> cost (lower better). Enumerates every pair (<= 3 objects)."""
        if self.total >= MAX_SET_ASIDE_TOTAL: raise StopOperation('set_aside_total_cap')
        opts = [(score(b, c), b, c) for b, c in drops if b in blockers and self.count.get(b, 0) < MAX_SET_ASIDE_PER_OBJECT]
        if not opts: raise StopOperation('no_set_aside_option')
        _, b, c = min(opts, key=lambda x: x[0])
        return b, c

    def reserve(self, obj_id, reserve_cells, stamp, planned_xy=None):
        """D3: BEFORE release. reserve_cells = expected outline + placement error + roll/fall area (caller).
        Codex re-review D3-A: the reservation stamp (and planned position, when given) is kept to link the later
        re-observation to this placement."""
        self.ev._alive()
        if not _finite(stamp): raise ValueError('finite reservation stamp required')
        if planned_xy is not None and _xy(planned_xy) is None: raise ValueError('planned_xy must be a finite (x, y)')
        cells = {_cell(c) for c in reserve_cells}
        if not cells: raise ValueError('empty reservation')
        self.ev.reserved[obj_id] = cells
        self.meta[obj_id] = dict(reserve_stamp=float(stamp), planned_xy=_xy(planned_xy) if planned_xy is not None else None,
                                 release_stamp=None)
        for c in cells: self.ev.seen.pop(c, None)

    def released(self, obj_id, stamp):
        """D3-A: the gripper opened at stamp. Only an observation strictly after this counts as the placed result."""
        self.ev._alive()
        m = self.meta.get(obj_id)
        if obj_id not in self.ev.reserved or m is None: self.ev._halt('release_without_reservation')
        if not _finite(stamp) or stamp < m['reserve_stamp']: self.ev._halt('release_stamp_invalid')
        m['release_stamp'] = float(stamp)

    def placed(self, obj_id, planned_xy, observed_xy, observed_cells, stamp, uncertainty_m=None, observed_id=None):
        """After release. Codex re-review D3-A: EVERYTHING is validated before any state change; any failure keeps the
        reservation and latches a stop: reservation + release recorded, observed_id == obj_id (same object), planned /
        observed exactly finite (x, y), planned equal to the reserved plan (when one was given), observation stamp
        finite and strictly after the release, uncertainty finite >= 0, observed cells valid and non-empty.
        Then the observed outline (+ margin, by the caller) replaces the reservation; reserved cells that are not part
        of the observed outline stay unseen until a new floor observation. Off by > PLACE_TOL_M -> caller re-plans."""
        self.ev._alive()
        m = self.meta.get(obj_id)
        if obj_id not in self.ev.reserved or m is None: self.ev._halt('placed_without_reservation')
        if m['release_stamp'] is None: self.ev._halt('place_release_unrecorded')
        if self.count.get(obj_id, 0) + 1 > MAX_SET_ASIDE_PER_OBJECT: self.ev._halt('same_object_set_aside_twice')
        if observed_xy is None or not observed_cells or not _nonneg(uncertainty_m): self.ev._halt('place_unobserved')
        if observed_id != obj_id: self.ev._halt('place_observation_other_object')
        pxy, oxy = _xy(planned_xy), _xy(observed_xy)
        if pxy is None or oxy is None: self.ev._halt('place_xy_invalid')
        if m['planned_xy'] is not None and pxy != m['planned_xy']: self.ev._halt('place_plan_mismatch')
        if not _finite(stamp) or stamp <= m['release_stamp']: self.ev._halt('place_observation_not_after_release')
        try:
            cells = {_cell(c) for c in observed_cells}
        except (TypeError, ValueError):
            self.ev._halt('place_cells_invalid')
        err = math.hypot(oxy[0] - pxy[0], oxy[1] - pxy[1])
        if not math.isfinite(err): self.ev._halt('place_xy_invalid')
        # --- validated: state change ---
        self.count[obj_id] = self.count.get(obj_id, 0) + 1; self.total += 1
        self.ev.placed[obj_id] = cells
        self.ev.objects[obj_id] = dict(pose=oxy, uncertainty_m=float(uncertainty_m), stamp=float(stamp),
                                       release_stamp=m['release_stamp'])
        for c in cells | self.ev.reserved.pop(obj_id): self.ev.seen.pop(c, None)
        del self.meta[obj_id]
        return dict(replan_required=err > PLACE_TOL_M, error_m=round(err, 4))

    def picked_up(self, obj_id):
        """D3: the object's cells are not free until a new calibrated floor observation covers them."""
        cells = self.ev.placed.pop(obj_id, set()) | self.ev.reserved.pop(obj_id, set())
        self.meta.pop(obj_id, None)
        for c in cells: self.ev.seen.pop(c, None)
        return cells


def look_around_steps(look_poses):
    """C3: arrival check = arm-only steps; every step carries zero wheel command."""
    return [dict(arm=list(q), wheels=LOOK_WHEEL_CMD) for q in look_poses]
