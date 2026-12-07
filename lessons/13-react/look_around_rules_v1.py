"""Look-around runtime rules v1 (Lv3 L3-33 M2 / L3-34 N4). Pure logic: no ROS, no device, no motion command output.

Not connected to pc_all / RecycleMission (C6). carry_rules_v2.py and drive_pose_contract_v2.py are imported, unchanged.
Units: m, rad, s. Base-frame cells = base_footprint of the STOP pose (x forward, y left); the caller supplies
to_cell(x, y) -> map cell of the EvidenceMap grid, fixed for this stop.

Rules (each one has a test in test_look_around_rules_v1.py):
 L1 Sweep: wheels 0, j2..j4 = drive_v2 centre, j1 in steps <= .05 rad. Empty gripper: centre -> +J1_MAX -> -J1_MAX
    -> centre with the rear (|j1| near J1_MAX) last before the return. Holding an item: never beyond centre +-1.0
    (drive_v2 look poses, F1 FCL-checked); no rear substitution at all while holding (only E4 rotate / F3 reverse
    with lidar, else wait).
 L2 Frames go through EvidenceMap.camera_floor unchanged (calibrated depth + floor plane, slant <= 1.0 m, pose
    uncertainty, contract). A frame is refused (StopOperation) if the arm is not in the sweep pose (j2..j4 off centre
    by > HOLD_TOL, j1 outside the allowed range) or if the base moved since the stop.
 L3 Rotate is preferred: if every rotation-disk cell (r .30) is in carry_cells -> 'rotate' (no reverse).
 L4 Reverse (straight, along the path just driven; F3): the corridor (cells newly entered behind the E1v2p outline
    rear -.215) + target rotation disk cells must be in
    carry_cells (D1..D4 validity) AND
      - a cell FULLY inside the lidar shadow mask (all 4 corners + centre, |az| >= 150 deg from base_scan) may use the
        look evidence of THIS stop instead of lidar free, only if its last look observation is <= REAR_MAX_AGE_S old at
        reverse start, or (L3-33 sec.3) it is a cell the base traversed (evidence.trace) when no camera ray reaches it;
      - every other cell needs lidar valid free in the current scan (lidar_free(cell) is True).
    Distance = the MINIMAL multiple of GRID_M (<= REVERSE_MAX_M) whose target disk is fully in carry_cells; none ->
    'look' (if a fresh look could help, empty gripper) or 'wait'.
 L5 During reverse: any valid lidar hit outside the mask within the monitored area (corridor + target disk + OBJECT
    margin) that was not an obstacle at reverse start -> immediate stop (StopOperation, latched in this session).
    Travel beyond the planned distance -> stop.
 L7 (Lv3 L3-35 O2) rear substitution uses only frames of the FINAL sweep pass (from the first frame at the +J1 end
    onward); a reverse that stops or is interrupted ends this session (relook at the new stop pose, remaining distance
    recomputed there). Exposure limit EXPOSURE_MAX_S = 5.75 s is an operational limit.
 L6 Validity: the look evidence of this stop is void (re-look needed) if the base moved (> BASE_MOVED_XY_M or
    BASE_MOVED_YAW_RAD), the EvidenceMap is stopped (D1..D4 latched stop), its revision changed, or the caller's
    invalidation epoch changed. Void evidence is never reused.
Numbers are nominal design values, not measured (lidar shadow mask = model, G2 static scan pending).
"""
import math

import carry_rules_v2 as C
import drive_pose_contract_v2 as D2

J1_MAX = 2.75                      # D5 prereg look j1_range (LIM_R6 j1 2.76 minus .01), FCL run2 look 13.69 mm
J1_STEP_MAX = .05
HOLDING_J1_MAX = D2.LOOK_THETA_RAD  # 1.0, F1-checked with items
REAR_MAX_AGE_S = 2.0               # D5 prereg look rear_max_age_s, checked at reverse start (L4)
REVERSE_MAX_M = .30                # hard cap = one rotation-disk radius; distance itself is the minimal one (L4)
V_REVERSE = .08                    # project forward speed limit reused for reverse
# Lv3 L3-35 O2(a): the 2.0 s age is checked at reverse start only. Operational limit (stated, not removed): a cell in the
# mask may change unobserved for up to REAR_MAX_AGE_S + REVERSE_MAX_M / V_REVERSE = 5.75 s before the base reaches it.
EXPOSURE_MAX_S = REAR_MAX_AGE_S + REVERSE_MAX_M / V_REVERSE
BASE_MOVED_XY_M, BASE_MOVED_YAW_RAD = .01, math.radians(1.)
LIDAR_XY = (-.024, 0.)             # base_scan in base_footprint (URDF r6_nominal_v1)
MONITOR_MARGIN_M = C.OBJECT_MARGIN_M
OUTLINE_REAR_X = -.215             # E1v2p extent x min (artifacts/d5_drop_contract_v1_run2/m3/envelopes_v2p.json, pad incl.)
MASK = C.LIDAR_SHADOW_MASK_V1


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def cell_fully_in_mask(x, y, mask=MASK, h=D2.GRID_M / 2):
    """Base-frame cell centre (x, y): True only if the centre and all 4 corners lie in the lidar shadow."""
    for dx, dy in ((0, 0), (-h, -h), (-h, h), (h, -h), (h, h)):
        px, py = x + dx - LIDAR_XY[0], y + dy - LIDAR_XY[1]
        if px == 0 and py == 0: return False
        if not C.in_shadow(math.degrees(math.atan2(py, px)), mask): return False
    return True


def sweep_steps(holding):
    """L1: arm-only steps with zero wheel command. Holding: drive_v2 look poses (+-1.0) only."""
    c = list(D2.CENTER_LOGICAL)
    if holding:
        return D2.look_steps()
    def seg(a, b):
        n = max(1, math.ceil(abs(b - a) / J1_STEP_MAX - 1e-9))
        return [a + (b - a) * i / n for i in range(1, n + 1)]
    j1s = seg(c[0], c[0] + J1_MAX) + seg(c[0] + J1_MAX, c[0] - J1_MAX) + seg(c[0] - J1_MAX, c[0])
    # j1 is limited absolutely by LIM_R6 (+-2.76): clamp the reference so centre + J1_MAX never exceeds it
    j1s = [max(-J1_MAX, min(J1_MAX, v)) for v in j1s]
    return [dict(arm=[v] + c[1:], wheels=C.LOOK_WHEEL_CMD) for v in j1s]


def rot_disk_at(dx):
    """Rotation-disk cells (base frame of the stop pose) for the base reversed by dx >= 0 along -x."""
    return [(x - dx, y) for x, y in D2.rot_disk_cells()]


def corridor_cells(dx):
    """Cells the outline newly enters while reversing dx: x in [OUTLINE_REAR_X - dx, OUTLINE_REAR_X), |y| <= E1 half
    width (any cell whose square touches it). The target disk is checked separately (all in carry_cells)."""
    return D2._cells((OUTLINE_REAR_X - dx, OUTLINE_REAR_X), (-D2.E1_HALF_WIDTH, D2.E1_HALF_WIDTH))


class LookSession:
    def __init__(self, evidence, stop_pose, stamp, holding, to_cell, epoch):
        if not isinstance(evidence, C.EvidenceMap): raise ValueError('EvidenceMap required')
        if not (isinstance(stop_pose, (list, tuple)) and len(stop_pose) == 3 and all(C._finite(v) for v in stop_pose)):
            raise ValueError('stop pose (x, y, yaw) required')
        self.ev, self.pose0, self.t0 = evidence, tuple(float(v) for v in stop_pose), float(stamp)
        self.holding, self.to_cell, self.epoch, self.rev = holding is True, to_cell, epoch, evidence.revision
        self.look_seen = {}         # map cell -> last look stamp (this stop, final sweep pass only, L7)
        self.final_pass = False
        self.reverse = None         # active reverse plan
        self.stopped = None

    # ---- L6 ----
    def moved(self, pose):
        dx, dy = pose[0] - self.pose0[0], pose[1] - self.pose0[1]
        return math.hypot(dx, dy) > BASE_MOVED_XY_M or abs(_wrap(pose[2] - self.pose0[2])) > BASE_MOVED_YAW_RAD

    def valid(self, pose, epoch):
        try:
            ok = (not self.moved(pose)) and epoch == self.epoch and self.ev.stopped is None and self.ev.revision == self.rev
        except (TypeError, ValueError, IndexError):
            ok = False
        if not ok: self.look_seen.clear(); self.final_pass = False
        return ok and self.stopped is None

    def _stop(self, reason):
        self.stopped = reason; self.reverse = None
        raise C.StopOperation(reason)

    # ---- L2 ----
    def frame(self, cells_with_slant, stamp, arm_q, base_pose, epoch, depth_calibrated=False, plane_fit_ok=False,
              contract=None, pose_unc_m=None):
        if self.stopped: raise C.StopOperation(self.stopped)
        if not self.valid(base_pose, epoch): self._stop('look_void_base_moved_or_invalidated')
        try:
            q = [float(v) for v in arm_q]
        except (TypeError, ValueError):
            q = []
        lim = HOLDING_J1_MAX if self.holding else J1_MAX
        if len(q) != 4 or not all(math.isfinite(v) for v in q) or abs(q[0] - D2.CENTER_LOGICAL[0]) > lim + D2.HOLD_TOL_RAD \
                or abs(q[0]) > J1_MAX + 1e-9 or any(abs(a - c) > D2.HOLD_TOL_RAD for a, c in zip(q[1:], D2.CENTER_LOGICAL[1:])):
            self._stop('look_arm_out_of_sweep_pose')
        if not self.holding and q[0] >= min(D2.CENTER_LOGICAL[0] + J1_MAX, J1_MAX) - D2.HOLD_TOL_RAD:
            self.final_pass = True                                  # L7: from the +J1 end onward
        cells = list(cells_with_slant)
        n = self.ev.camera_floor(cells, stamp, self.rev, depth_calibrated, plane_fit_ok, contract, pose_unc_m)
        if n and self.final_pass:
            for c, slant in cells:
                c = C._cell(c)
                if isinstance(slant, (int, float)) and math.isfinite(slant) and 0 < slant <= C.DEPTH_TRUST_SLANT_M and c in self.ev.seen:
                    self.look_seen[c] = float(stamp)
        return n

    # ---- L3 / L4 ----
    def decide(self, now, base_pose, epoch, pose_unc_m, lidar_free, reverse_path_valid):
        """-> dict(action='rotate'|'reverse'|'look'|'wait', distance_m, reason). lidar_free(map_cell) -> True only for a
        valid free cell in the current scan. reverse_path_valid: F3 driven path still valid (caller, carry_cells)."""
        if self.stopped: raise C.StopOperation(self.stopped)
        if self.ev.stopped: raise C.StopOperation(self.ev.stopped)          # D1..D4 latched stop: no look, no motion
        if not self.valid(base_pose, epoch):
            return dict(action='look' if not self.holding else 'wait', distance_m=0., reason='look_void')
        cc = self.ev.carry_cells(now, pose_unc_m)
        seen = lambda x, y: self.to_cell(x, y) in cc
        if D2._all_seen(D2.rot_disk_cells(), seen):
            return dict(action='rotate', distance_m=0., reason='disk_seen_clear')
        if reverse_path_valid is not True:
            return dict(action='wait', distance_m=0., reason='reverse_path_invalid')
        trace = {c for _, c in self.ev.trace}
        k, why = 1, 'no_reverse_distance'
        while k * D2.GRID_M <= REVERSE_MAX_M + 1e-9:
            dx = round(k * D2.GRID_M, 4)
            if D2._all_seen(rot_disk_at(dx), seen):
                bad = self._corridor_bad(dx, now, cc, lidar_free, trace)
                if bad is None:
                    self.reverse = dict(dx=dx, t=now, monitor=self._monitor_cells(dx), lidar0=set(self.ev.lidar))
                    return dict(action='reverse', distance_m=dx, reason='minimal_reverse')
                why = bad; break      # the minimal distance is the only one allowed (L4); longer is not tried
            k += 1
        act = 'look' if (not self.holding and why in ('rear_evidence_stale', 'rear_unseen', 'no_reverse_distance')) else 'wait'
        return dict(action=act, distance_m=0., reason=why)

    def _corridor_bad(self, dx, now, cc, lidar_free, trace):
        for x, y in corridor_cells(dx):
            c = self.to_cell(x, y)
            if c not in cc: return 'corridor_not_seen_clear'
            if cell_fully_in_mask(x, y):
                if self.holding: return 'holding_no_rear_substitution'
                t = self.look_seen.get(c)
                if t is not None:
                    if not 0 <= now - t <= REAR_MAX_AGE_S: return 'rear_evidence_stale'
                elif c not in trace:
                    return 'rear_unseen'
            else:
                try:
                    if lidar_free(c) is not True: return 'lidar_not_free'
                except Exception:
                    return 'lidar_not_free'
        return None

    def _monitor_cells(self, dx):
        k = math.ceil(MONITOR_MARGIN_M / D2.GRID_M - 1e-9)
        base = {self.to_cell(x, y) for x, y in corridor_cells(dx) + rot_disk_at(dx)}
        return {(c[0] + i, c[1] + j) for c in base for i in range(-k, k + 1) for j in range(-k, k + 1)
                if math.hypot(i, j) * D2.GRID_M <= MONITOR_MARGIN_M + 1e-9}

    def reverse_interrupted(self, travelled_m=None):
        """L7: the planned reverse stopped before 'done' (any reason). This session ends; the caller starts a new
        LookSession at the new stop pose (look again, remaining distance recomputed there)."""
        self._stop('reverse_interrupted_relook')

    # ---- L5 ----
    def reverse_tick(self, travelled_m, beams):
        """During the planned reverse. beams: dict(az_deg (base_scan), valid, hit=map cell|None). Returns 'continue'
        or 'done'; raises StopOperation on a new obstacle outside the mask, an invalid beam outside the mask, or
        travel beyond the plan."""
        if self.stopped: raise C.StopOperation(self.stopped)
        if self.reverse is None: self._stop('reverse_not_planned')
        if not C._finite(travelled_m) or travelled_m > self.reverse['dx'] + .5 * D2.GRID_M: self._stop('reverse_overrun')
        why, hits, _, _ = C.check_beams(beams, MASK)                    # Codex S2: approved mask + full coverage
        if why is not None: self._stop('reverse_scan_invalid' if why == 'lidar_scan_invalid' else 'reverse_' + why)
        for h in hits:
            h = C._cell(h)
            if h in self.reverse['monitor'] and h not in self.reverse['lidar0']: self._stop('reverse_new_obstacle')
        if travelled_m >= self.reverse['dx'] - 1e-9:
            self.reverse = None; return 'done'
        return 'continue'
