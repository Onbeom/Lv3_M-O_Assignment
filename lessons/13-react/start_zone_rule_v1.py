"""Start-zone rule exemption v1 (user decision 2026-12-07, Lv3 L3-50 Q1 conditional approval D1..D4). Pure logic, no ROS.

User: "the start zone may be passed ignoring the camera rule; obstacles are only where the floor is marked."
Premise used here (only this one; 0-CW (4) 'trash anywhere' is NOT changed): nothing is placed inside the marked start zone.
LIMIT (L3-50 D3): a low object the lidar cannot see (< lidar plane .132 m) inside the zone is NOT caught by this exemption.
That part rests on the user's premise, not on any sensor.

What it gives: a separate layer of map cells `rule_clear` (source SOURCE). It is never written into the camera seen_clear
store. base_motion_gate accepts "seen_clear OR rule_clear" for EMPTY-HAND motion only (L3-50 Q2: carrying through the zone
needs the user's answer first; HELD_ALLOWED = False and carry_route_gate does not use this layer).

Rules
 Z1 zone: ZONE_LAYOUT_M in the installation-drawing frame (origin = outer lower-left tape corner). The SMALLER of the two
    sources is used until the user confirms the taped size (drawing picture ~100-750 x 100-900 mm; Isaac build_usd.py START
    100-1000 x 100-1000 mm is NOT used, L3-50 D2). User confirmed the drawing size 2026-12-07.
 Z2 shrink: a cell is rule_clear only if all four corners lie inside the rectangle shrunk by
    FIT_POS_M + PIXEL_ERR_M + pose_unc + (FIT_YAW_RAD + yaw_unc) x distance(zone centre, corner). Cells straddling the edge
    are excluded.
 Z3 activation (L3-50 D1): at the session's first departure the robot outline (current pose, + pose_unc, + yaw_unc x
    vertex radius) must lie inside the same shrunk rectangle; otherwise the layer is never activated (refusal stays).
    The pose source (fit / localisation) is recorded.
 Z4 later evidence wins: camera object cells, placed / reserved item cells and lidar obstacle cells are removed every time.
 Z5 invalidation: evidence stop (jump etc.) -> nothing usable; map revision change -> cells recomputed with the fit given
    for the new revision (refresh); no fit -> nothing usable. No count limit within a session (user: 'pass through').
All numbers are nominal (drawing + fit uncertainty), not measured.
"""
import hashlib
import json
import math

SOURCE = 'start_zone_rule_v1'
OPERATIONAL = False
ZONE_LAYOUT_M = (.100, .750, .100, .900)        # x0, x1, y0, y1 (drawing picture; user confirmed 2026-12-07 '그림대로')
ZONE_ISAAC_M = (.100, 1.000, .100, 1.000)       # build_usd.py START, recorded only; NOT used without user confirmation
START_POSE_LAYOUT = (.550, .550, 0.)            # drawing / build_usd ROBOT_START (base_footprint, facing +X)
PIXEL_ERR_M = .005                              # drawing read off the picture: 1 px ~ 2.28 mm, +-2 px
FIT_POS_M = .03                                 # per-map layout fit uncertainty (STATUS, +-.03 m)
FIT_YAW_RAD = math.radians(1.)                  # per-map layout fit uncertainty (STATUS, +-1 deg)
HELD_ALLOWED = False                            # L3-50 Q2 + user 2026-12-07: empty hand only (carrying keeps camera-checked path)
PREMISE = ('nothing is placed inside the marked start zone (user 2026-12-07); a low object the lidar cannot see is not '
           'caught by this exemption (L3-50 D3)')


def _num(v): return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _fit_ok(T): return isinstance(T, (list, tuple)) and len(T) == 3 and all(_num(a) for a in T)


def to_layout(T, x, y):
    """map -> layout, T = (tx, ty, yaw) of the layout frame in the map frame."""
    tx, ty, a = T; c, s = math.cos(a), math.sin(a); dx, dy = x - tx, y - ty
    return c * dx + s * dy, -s * dx + c * dy


def to_map(T, x, y):
    tx, ty, a = T; c, s = math.cos(a), math.sin(a)
    return tx + c * x - s * y, ty + s * x + c * y


def shrink_m(dist, pose_unc, yaw_unc):
    return FIT_POS_M + PIXEL_ERR_M + pose_unc + (FIT_YAW_RAD + yaw_unc) * dist


def point_inside(lx, ly, pose_unc, yaw_unc, extra=0., zone=ZONE_LAYOUT_M):
    x0, x1, y0, y1 = zone; cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    m = shrink_m(math.hypot(lx - cx, ly - cy), pose_unc, yaw_unc) + extra
    return x0 + m <= lx <= x1 - m and y0 + m <= ly <= y1 - m


def zone_cells(T, res, pose_unc, yaw_unc, zone=ZONE_LAYOUT_M):
    """Z1/Z2: map cells (i, j) whose four corners are inside the shrunk zone."""
    if not (_fit_ok(T) and _num(res) and res > 0 and _num(pose_unc) and pose_unc >= 0 and _num(yaw_unc) and yaw_unc >= 0): return set()
    x0, x1, y0, y1 = zone
    pts = [to_map(T, x, y) for x in (x0, x1) for y in (y0, y1)]
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]; out = set()
    for i in range(math.floor(min(xs) / res), math.floor(max(xs) / res) + 1):
        for j in range(math.floor(min(ys) / res), math.floor(max(ys) / res) + 1):
            if all(point_inside(*to_layout(T, cx, cy), pose_unc, yaw_unc, zone=zone)
                   for cx, cy in ((i * res, j * res), ((i + 1) * res, j * res), (i * res, (j + 1) * res), ((i + 1) * res, (j + 1) * res))):
                out.add((i, j))
    return out


def outline_inside(poly, pose, T, pose_unc, yaw_unc, zone=ZONE_LAYOUT_M):
    """Z3 (L3-50 D1): every outline vertex at `pose` (+ yaw_unc x vertex radius) inside the shrunk zone."""
    if not (_fit_ok(T) and isinstance(pose, (list, tuple)) and len(pose) == 3 and all(_num(p) for p in pose)): return False
    px, py, a = pose; c, s = math.cos(a), math.sin(a)
    for vx, vy in poly:
        mx, my = px + c * vx - s * vy, py + s * vx + c * vy
        if not point_inside(*to_layout(T, mx, my), pose_unc, yaw_unc, extra=yaw_unc * math.hypot(vx, vy), zone=zone): return False
    return True


class RuleClearLayer:
    """rule_clear cells for one map revision. Not active until activate() passes Z3."""

    def __init__(self, fits, res, pose_unc, yaw_unc, zone=ZONE_LAYOUT_M):
        """fits: {map revision: T (layout frame in the map frame)}. A revision without a fit gives nothing."""
        self.fits = dict(fits); self.res, self.pose_unc, self.yaw_unc, self.zone = res, pose_unc, yaw_unc, zone
        self.active = False; self.activation = None; self.rev = None; self.cells = frozenset()

    def refresh(self, revision):
        """Z5: (re)compute for this revision. Same revision -> unchanged."""
        if revision == self.rev: return
        self.rev = revision; T = self.fits.get(revision)
        self.cells = frozenset(zone_cells(T, self.res, self.pose_unc, self.yaw_unc, self.zone)) if T is not None else frozenset()

    def activate(self, poly, pose, revision, pose_source):
        """Z3 at the first departure. -> (ok, reason). Once refused, stays inactive for the session."""
        if self.activation is not None: return self.active, self.activation['reason']
        self.refresh(revision); T = self.fits.get(revision)
        if T is None: reason = 'no_layout_fit_for_revision'
        elif not isinstance(pose_source, str) or not pose_source: reason = 'pose_source_unknown'
        elif not outline_inside(poly, pose, T, self.pose_unc, self.yaw_unc, self.zone): reason = 'outline_not_inside_shrunk_zone'
        elif not self.cells: reason = 'no_cells'
        else: reason = 'ok'
        self.active = reason == 'ok'
        self.activation = dict(reason=reason, revision=revision, pose=[round(float(p), 5) for p in pose] if pose else None,
                               pose_source=pose_source, cells=len(self.cells), zone=list(self.zone), source=SOURCE)
        return self.active, reason

    def usable(self, ev, held):
        """Z4/Z5 + L3-50 Q2: the rule cells usable now (empty hand only)."""
        if not self.active or (held and not HELD_ALLOWED) or ev.stopped: return set()
        self.refresh(ev.revision)
        out = set(self.cells) - set(ev.blocked) - set(ev.lidar)
        for x in list(ev.placed.values()) + list(ev.reserved.values()): out -= set(x)
        return out

    def digest(self):
        body = json.dumps(dict(active=self.active, rev=self.rev, cells=sorted(self.cells)), default=str)
        return hashlib.sha256(body.encode()).hexdigest()[:16]
