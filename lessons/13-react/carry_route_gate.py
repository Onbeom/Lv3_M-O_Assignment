"""Carry route gate (Lv3 L3-45 Q3, plan 14-C). Pure logic: no ROS, no device, no motion output. operational=False.

While an item is held the robot may only follow a path whose WHOLE swept outline lies in cells the camera already saw as
clear floor (carry_rules_v2.EvidenceMap.carry_cells). keepout / costmap / NavigateToPose never replace this check.
Use: path = planner output (ComputePathToPose) -> CarryGate.authorize(path) -> hand EXACTLY that path to FollowPath
(token.matches(path)) -> CarryGate.tick(...) at the control rate; any StopOperation -> stop the base, no auto resume.

Rules (each has a test in test_carry_route_gate.py):
 G1 outline = E1v2p (body + arm + carried items + pad .01), read from the run2 file and bound by SHA; a different file is
    refused. It is grown by `inflation` = TRACK_TOL_M (.03 = EVIDENCE_POS_MARGIN_M, the cross-track stop of G4)
    + the largest pose uncertainty of the cells used + the current pose uncertainty + outline radius x HEADING_TOL_RAD.
    So a deviation that does not stop the robot still stays inside seen cells. (nominal numbers, not measured)
 G2 path = [(x, y, yaw)], finite, >= 2 poses, first pose at the current pose, spacing <= MAX_SPACING_M / MAX_DYAW_RAD
    (a sparse path hides a chord), motion along the heading only: no sideways motion, no reverse while holding (the
    rear lidar shadow may not be replaced by look evidence while holding, look_around_rules_v1 L4).
 G3 every cell touched by the swept grown outline must be in carry_cells(now, pose_unc); evidence contract, revision,
    latched stops and lidar freshness are the EvidenceMap rules (D1..D4), unchanged.
 G4 tick: pose finite, time strictly increasing, gap <= POSE_GAP_S, jump <= POSE_JUMP_M; distance to the authorised path
    (near the last progress only, so a loop cannot be skipped) > TRACK_TOL_M -> latched stop 'cross_track';
    heading off the path heading by > HEADING_TOL_RAD -> latched stop 'heading'.
    NaN or a missing value is a stop, never "inside".
 G5 tick re-checks the remaining sweep. Missing cells that are ALL lidar obstacles (a wall put there, user decision 3,
    12-05) -> 'blocked' (not latched): the caller stops the base and asks resolve_blocked(planner): a new path that passes
    G1..G3 from the current pose -> follow it, else 'wait' with the base stopped. Anything else missing -> latched stop.

Codex MISSION-SIM-CLAUDE-20261207-01 fixes (12-07):
 R1 the outline is ALWAYS the approved E1v2p file (SHA + geometry check). An `outline=` argument is accepted only when it is
    exactly that array; anything else (smaller, NaN, changed) is refused. There is no test-only outline path; the array is
    read-only after loading. Every token carries the outline SHA.
 R2 actual reverse motion on a forward route stops (latched 'reverse_motion'): (a) progress along the path's TRANSLATION arc
    may not fall more than REVERSE_TOL_M below its maximum, (b) the integrated body-frame forward displacement may not fall
    more than REVERSE_TOL_M below its maximum (catches reversing inside rotation segments). Both are cumulative, so many
    small steps cannot add up. REVERSE_TOL_M is a nominal measurement-noise allowance, not measured.
 R3 a re-route keeps the FIRST authorised goal (x, y, yaw): end within START_TOL_M and GOAL_YAW_TOL_RAD, else 'wait'. The
    goal can only be changed by a new route request (a fresh authorize from the caller), never by resolve_blocked.
    resolve_blocked also needs the gate's own pose stream to look settled (pose_settled_proxy, Codex re-check S2): the
    window starts at or after the FIRST tick of the current blocked episode (a new episode starts a new window; an older
    standstill or an older episode never counts), lasts >= STOP_SETTLE_S within STOP_EPS, its mean drift is <=
    SETTLE_SPEED_MPS / SETTLE_YAW_RATE (so a slow creep inside STOP_EPS is not "settled"), and the current pose is the last
    tick. Codex re-check 2: S2-A the window belongs to the CURRENT blocked episode only (a tick that is no longer blocked
    ends the episode and throws its samples away; resolve_blocked then answers 'not_blocked'), S2-B the window is the last
    STOP_SETTLE_S with the path length of all samples (see SETTLE_*). Unblocked -> the same authorised token simply
    continues (every tick check unchanged); another path needs a new authorize from the caller.
    This is a POSE-BASED PROXY, not evidence that the wheels stopped: tick times are not proven measurement times and
    nothing here sees the commanded / actual wheel speed. Under C6 the real stop evidence (measurement source, stamp,
    generation, continuity, motion after the stop command) must be connected separately.
 existing R3 (Lv3 L3-46 R3) the inflation adds: current yaw uncertainty x outline radius; the observation heading term
    (largest yaw_unc x slant of the cells used, carry_evidence_v3; unknown -> stop); the motion that can happen after the
    last good pose before the base stops, T = POSE_GAP_S + STOP_LATENCY_S: lateral v*T*sin(heading tol + yaw unc + w*T)
    and rotation rmax*w*T; the swept area is also extended v*T beyond the goal. CARRY_V_MAX / CARRY_W_MAX are the carry
    command limits, STOP_LATENCY_S is a nominal placeholder (real latency not measured).
"""
import hashlib
import json
import math
from pathlib import Path

import numpy as np

import carry_evidence_v3 as E3
import carry_rules_v2 as C

REPO = Path(__file__).resolve().parents[2]
ENVELOPE_PATH = REPO / 'artifacts/d5_drop_contract_v1_run2/m3/envelopes_v2p.json'
ENVELOPE_SHA256 = '7915d5310fb0a26549bb24c7ea3712854b653181a04029ee543dfedd7a0a53ba'
TRACK_TOL_M = C.EVIDENCE_POS_MARGIN_M       # Lv3 L3-45 Q3: cross-track stop = .03
HEADING_TOL_RAD = math.radians(3.)
START_TOL_M, START_TOL_RAD = .02, math.radians(2.)
MAX_SPACING_M, MAX_DYAW_RAD = .06, math.radians(30.)
ALIGN_TOL_RAD = math.radians(3.)            # direction of travel vs. heading
SAMPLE_M, SAMPLE_RAD = .0125, math.radians(2.)
POSE_GAP_S, POSE_JUMP_M = .5, .06
PROGRESS_WINDOW_M = .15
BLOCKED_COAST_M = .03                       # motion allowed after the first 'blocked' tick (braking), then a latched stop
RES = C.RES_M
REVERSE_TOL_M = .01                         # R2: nominal pose-noise allowance for "no reverse"
STOP_SETTLE_S, STOP_EPS_M, STOP_EPS_RAD = .2, .005, math.radians(1.)   # R3: pose-settled window before a re-route
SETTLE_SPEED_MPS, SETTLE_YAW_RATE = .005, math.radians(.5)              # S2: motion rate allowed in that window (nominal)
# Codex re-check 2 S2-B: the settle test looks only at the LAST STOP_SETTLE_S of the current blocked episode and adds up
# every sample-to-sample step (path length, not net displacement), so an old standstill cannot dilute a new motion and a
# back-and-forth cannot cancel. Allowed total in that window = rate x STOP_SETTLE_S + measurement noise. Samples must be
# continuous (gap <= SETTLE_MAX_GAP_S). Nominal values, not measured (pose noise at standstill = measurement B9).
SETTLE_NOISE_M, SETTLE_NOISE_RAD = .0005, math.radians(.1)
SETTLE_MAX_GAP_S = .1 + 1e-9
GOAL_YAW_TOL_RAD = START_TOL_RAD            # R3: a re-route must end at the authorised goal heading
CARRY_V_MAX, CARRY_W_MAX = .08, .20         # carry command limits (AGENTS: .08 m/s, .20 rad/s)
STOP_LATENCY_S = .2                         # nominal: stop decision -> base at rest (NOT measured)
YAW_UNC_MAX_RAD = E3.YAW_UNC_MAX_RAD
MIN_OUTLINE_AREA_M2 = .05                   # R1 geometry sanity (E1v2p is about .12 m2)


def wrap(a): return math.atan2(math.sin(a), math.cos(a))


def load_outline(path=ENVELOPE_PATH):
    raw = Path(path).read_bytes()
    if hashlib.sha256(raw).hexdigest() != ENVELOPE_SHA256: raise ValueError('carry outline file is not the approved E1v2p')
    poly = np.array(json.loads(raw)['E1v2p']['poly'], float)
    check_outline_geometry(poly); poly.setflags(write=False)
    return poly


def check_outline_geometry(poly):
    """R1: finite, >= 3 vertices, simple convex polygon of a plausible size that contains the base origin."""
    p = np.asarray(poly, float)
    if p.ndim != 2 or p.shape[1] != 2 or len(p) < 3 or not np.isfinite(p).all(): raise ValueError('outline_invalid')
    e = np.roll(p, -1, axis=0) - p; f = np.roll(e, -1, axis=0); cr = e[:, 0] * f[:, 1] - e[:, 1] * f[:, 0]
    area = .5 * float(np.sum(p[:, 0] * np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) * p[:, 1]))
    if abs(area) < MIN_OUTLINE_AREA_M2 or not ((cr >= -1e-12).all() or (cr <= 1e-12).all()): raise ValueError('outline_invalid')
    sgn = 1. if area > 0 else -1.
    if not all(sgn * (a[0] * b[1] - a[1] * b[0]) > 0 for a, b in zip(p, np.roll(p, -1, axis=0))): raise ValueError('outline_invalid')


def _pose(p):
    if not isinstance(p, (list, tuple)) or len(p) != 3 or not all(C._finite(v) for v in p): raise C.StopOperation('pose_invalid')
    return tuple(float(v) for v in p)


def cell_of(x, y): return (math.floor(x / RES), math.floor(y / RES))


def _axes(poly):
    e = np.roll(poly, -1, axis=0) - poly; n = np.stack([-e[:, 1], e[:, 0]], 1); ln = np.linalg.norm(n, axis=1)
    n = n[ln > 1e-9] / ln[ln > 1e-9, None]
    return np.vstack([[[1., 0.], [0., 1.]], n])


def outline_cells(poly, pose, grow):
    """Map cells whose square touches the placed convex polygon grown by `grow` (separating axes, conservative)."""
    x, y, a = pose; c, s = math.cos(a), math.sin(a)
    P = np.asarray(poly, float) @ np.array([[c, s], [-s, c]]) + [x, y]
    lo = np.floor((P.min(0) - grow) / RES).astype(int); hi = np.floor((P.max(0) + grow) / RES).astype(int)
    I, J = np.meshgrid(np.arange(lo[0], hi[0] + 1), np.arange(lo[1], hi[1] + 1), indexing='ij')
    ctr = (np.stack([I.ravel(), J.ravel()], 1) + .5) * RES
    ax = _axes(P); pp = P @ ax.T; cp = ctr @ ax.T; r = RES / 2 * np.abs(ax).sum(1)
    ok = np.all((cp + r >= pp.min(0) - grow) & (cp - r <= pp.max(0) + grow), axis=1)
    return set(zip(I.ravel()[ok].tolist(), J.ravel()[ok].tolist()))


def path_sha(path): return hashlib.sha256(json.dumps([[round(float(v), 9) for v in p] for p in path]).encode()).hexdigest()


def check_path(path, current):
    """G2. Returns the validated list of poses; raises StopOperation(reason)."""
    if not isinstance(path, (list, tuple)) or len(path) < 2: raise C.StopOperation('path_too_short')
    P = [_pose(p) for p in path]; cur = _pose(current)
    if math.hypot(P[0][0] - cur[0], P[0][1] - cur[1]) > START_TOL_M or abs(wrap(P[0][2] - cur[2])) > START_TOL_RAD:
        raise C.StopOperation('path_not_from_current_pose')
    for p, q in zip(P, P[1:]):
        d = math.hypot(q[0] - p[0], q[1] - p[1]); da = abs(wrap(q[2] - p[2]))
        if d > MAX_SPACING_M + 1e-9 or da > MAX_DYAW_RAD + 1e-9: raise C.StopOperation('path_sparse')
        if d > 1e-6:
            off = abs(wrap(math.atan2(q[1] - p[1], q[0] - p[0]) - (p[2] + wrap(q[2] - p[2]) / 2)))
            if off > math.pi - ALIGN_TOL_RAD - da / 2: raise C.StopOperation('reverse_while_holding')
            if off > ALIGN_TOL_RAD + da / 2: raise C.StopOperation('path_not_along_heading')
    return P


def samples(P):
    """Interpolated poses and the half-step outline motion to add (so the continuous sweep is covered)."""
    for p, q in zip(P, P[1:]):
        d = math.hypot(q[0] - p[0], q[1] - p[1]); da = wrap(q[2] - p[2])
        n = max(1, math.ceil(d / SAMPLE_M), math.ceil(abs(da) / SAMPLE_RAD))
        for i in range(n + 1):
            yield (p[0] + (q[0] - p[0]) * i / n, p[1] + (q[1] - p[1]) * i / n, p[2] + da * i / n), d / (2 * n), abs(da) / (2 * n)


def swept_cells(poly, P, grow):
    rmax = float(np.linalg.norm(poly, axis=1).max()); out = set(); seen = set()
    for pose, hd, ha in samples(P):
        k = tuple(round(v, 6) for v in pose) + (round(hd + rmax * ha, 6),)
        if k in seen: continue
        seen.add(k); out |= outline_cells(poly, pose, grow + hd + rmax * ha)
    return out


def ahead(p, d): return (p[0] + d * math.cos(p[2]), p[1] + d * math.sin(p[2]), p[2])


def stop_travel(rmax, yaw_unc):
    """existing R3: motion possible after the last good pose until the base is at rest (nominal limits)."""
    T = POSE_GAP_S + STOP_LATENCY_S
    return CARRY_V_MAX * T * math.sin(min(math.pi / 2, HEADING_TOL_RAD + yaw_unc + CARRY_W_MAX * T)) + rmax * CARRY_W_MAX * T


class RouteToken:
    """Proof that this exact path passed the gate. FollowPath must get this path and no other."""
    def __init__(self, P, inflation, cells, outline_sha=ENVELOPE_SHA256, yaw_unc=None):
        self.path, self.inflation, self.n_cells, self.sha = tuple(P), inflation, len(cells), path_sha(P)
        self.outline_sha, self.yaw_unc = outline_sha, yaw_unc

    def matches(self, path):
        try: return path_sha(path) == self.sha
        except (TypeError, ValueError): return False


class CarryGate:
    def __init__(self, evidence, outline=None):
        if not isinstance(evidence, E3.EvidenceMapV3): raise ValueError('EvidenceMapV3 required (observation heading term)')
        approved = load_outline()
        if outline is not None:                                                   # R1: only the approved array itself
            try: o = np.asarray(outline, float)
            except (TypeError, ValueError): raise ValueError('outline_not_approved')
            if o.shape != approved.shape or not np.isfinite(o).all() or not np.array_equal(o, approved): raise ValueError('outline_not_approved')
        self.ev = evidence; self.poly = approved; self.outline_sha = ENVELOPE_SHA256
        self.rmax = float(np.linalg.norm(self.poly, axis=1).max())
        self.token = None; self.stopped = None; self.progress = 0.; self.last = None; self.blocked = None; self.goal = None; self._settle = []

    def _halt(self, reason):
        self.stopped = reason; self.token = None
        raise C.StopOperation(reason)

    def _usable(self, now, pose_unc, contract, yaw_unc):
        """carry_cells, the largest observation position uncertainty and the observation heading term of the usable cells
        (EvidenceMap rules D1/D2 raise on their own; unknown heading -> stop)."""
        if not C._finite(now): self._halt('time_invalid')
        if not C._nonneg(yaw_unc) or yaw_unc > YAW_UNC_MAX_RAD: self._halt('yaw_uncertainty_unknown')
        try:
            self.ev.check_contract(contract); cc = self.ev.carry_cells(now, pose_unc)
        except C.StopOperation as e:
            self._halt(e.reason)
        oy = self.ev.obs_heading_term(cc)
        if oy is None: self._halt('observation_heading_unknown')
        return cc, max((u for _, u in self.ev.seen.values()), default=0.), oy

    def planning_inflation(self, now, pose_unc, contract, yaw_unc):
        """The inflation a planner should use now (same terms as authorize)."""
        if self.stopped: raise C.StopOperation(self.stopped)
        _, uo, oy = self._usable(now, pose_unc, contract, yaw_unc); return self.inflation(uo, pose_unc, yaw_unc, oy)

    def inflation(self, obs_unc, pose_unc, yaw_unc, obs_yaw):
        """G1 + existing R3. All terms nominal."""
        return (TRACK_TOL_M + obs_unc + obs_yaw + pose_unc + self.rmax * (HEADING_TOL_RAD + yaw_unc)
                + stop_travel(self.rmax, yaw_unc))

    def _need(self, P, infl):
        """Swept grown outline of the path plus the overshoot beyond its end (existing R3)."""
        over = CARRY_V_MAX * (POSE_GAP_S + STOP_LATENCY_S)
        return swept_cells(self.poly, P, infl) | swept_cells(self.poly, [P[-1], ahead(P[-1], over)], infl)

    def authorize(self, path, current, now, pose_unc, contract, allow_missing=(), yaw_unc=None, _reroute_goal=None):
        """G1..G3. Returns dict(allowed, reason, missing, token). A refusal is not latched (the caller may re-plan while
        stopped); evidence stops are. allow_missing: cells of the item still lying on the floor, ONLY for the pre-pick
        question "is there a way back" -> the result then carries no token (never drivable). yaw_unc: current heading
        uncertainty (rad), required. A call from the caller is a new route request and sets the goal; a re-route
        (resolve_blocked) keeps the first goal."""
        if self.stopped: raise C.StopOperation(self.stopped)
        self.token = None; self.blocked = None
        cc, uo, oy = self._usable(now, pose_unc, contract, yaw_unc)
        try: P = check_path(path, current)
        except C.StopOperation as e: return dict(allowed=False, reason=e.reason, missing=None, token=None)
        infl = self.inflation(uo, pose_unc, yaw_unc, oy); need = self._need(P, infl)
        miss = need - cc - set(allow_missing)
        if miss:
            return dict(allowed=False, reason='outline_not_seen_clear', missing=len(miss), cells=len(need), token=None, missing_cells=miss)
        if allow_missing: return dict(allowed=True, reason='pre_pick_only', missing=0, cells=len(need), token=None)
        self.token = RouteToken(P, infl, need, self.outline_sha, yaw_unc); self.progress = 0.; self.last = (now, _pose(current))
        self.goal = P[-1] if _reroute_goal is None else _reroute_goal
        s = [0.]; st = [0.]
        for p, q in zip(P, P[1:]):
            d = math.hypot(q[0] - p[0], q[1] - p[1]); s.append(s[-1] + d + self.rmax * abs(wrap(q[2] - p[2]))); st.append(st[-1] + d)
        self.arc, self.arc_t = s, st; self.progress_t = 0.; self.fwd = self.fwd_max = 0.
        self.still = (now, self.last[1]); self.blocked_seen = False; self.block_epoch = None; self._settle = []
        self._sweeps = [swept_cells(self.poly, [p, q], infl) for p, q in zip(P, P[1:])]
        self._sweeps[-1] = self._sweeps[-1] | self._need(P[-1:] * 2, infl)
        return dict(allowed=True, reason='ok', missing=0, cells=len(need), token=self.token)

    def _project(self, pose):
        """Closest point of the path near the last progress -> (distance, heading error, arc, segment, translation arc).
        Arc counts rotation too."""
        best = None
        for k, (p, q) in enumerate(zip(self.token.path, self.token.path[1:])):
            if self.arc[k + 1] < self.progress - PROGRESS_WINDOW_M or self.arc[k] > self.progress + PROGRESS_WINDOW_M: continue
            dx, dy = q[0] - p[0], q[1] - p[1]; L2 = dx * dx + dy * dy; da = wrap(q[2] - p[2])
            if L2 > 1e-12: t = ((pose[0] - p[0]) * dx + (pose[1] - p[1]) * dy) / L2
            elif abs(da) > 1e-9: t = wrap(pose[2] - p[2]) / da
            else: t = 0.
            t = min(1., max(0., t))
            d = math.hypot(pose[0] - p[0] - t * dx, pose[1] - p[1] - t * dy); h = abs(wrap(pose[2] - p[2] - t * da))
            s = self.arc[k] + t * (self.arc[k + 1] - self.arc[k]); s_t = self.arc_t[k] + t * (self.arc_t[k + 1] - self.arc_t[k])
            key = (d + self.rmax * h, abs(s - self.progress))
            if best is None or key < best[0]: best = (key, d, h, s, k, s_t)
        return best

    def tick(self, pose, now, pose_unc, contract, yaw_unc=None):
        """-> dict(state='ok'|'blocked'|'arrived', cross_track, heading, remaining). Raises StopOperation (latched)."""
        if self.stopped: raise C.StopOperation(self.stopped)
        if self.token is None: self._halt('no_authorised_path')
        try: pose = _pose(pose)
        except C.StopOperation as e: self._halt(e.reason)
        if not C._finite(now) or now <= self.last[0]: self._halt('time_not_increasing')
        if now - self.last[0] > POSE_GAP_S: self._halt('pose_gap')
        prev = self.last[1]
        if math.hypot(pose[0] - prev[0], pose[1] - prev[1]) > POSE_JUMP_M: self._halt('pose_jump')
        self.last = (now, pose)
        cc, uo, oy = self._usable(now, pose_unc, contract, yaw_unc)
        if self.inflation(uo, pose_unc, yaw_unc, oy) > self.token.inflation + 1e-9: self._halt('uncertainty_grew')
        # R2 (b): body-frame forward displacement, cumulative
        ym = prev[2] + wrap(pose[2] - prev[2]) / 2
        self.fwd += (pose[0] - prev[0]) * math.cos(ym) + (pose[1] - prev[1]) * math.sin(ym); self.fwd_max = max(self.fwd_max, self.fwd)
        if self.fwd_max - self.fwd > REVERSE_TOL_M: self._halt('reverse_motion')
        b = self._project(pose)
        if b is None: self._halt('cross_track')
        _, d, h, s, k, s_t = b
        if not d <= TRACK_TOL_M: self._halt('cross_track')
        if not h <= HEADING_TOL_RAD: self._halt('heading')
        # R2 (a): progress along the translation arc may not fall back
        if s_t < self.progress_t - REVERSE_TOL_M: self._halt('reverse_motion')
        self.progress = max(self.progress, s); self.progress_t = max(self.progress_t, s_t)
        if math.hypot(pose[0] - self.still[1][0], pose[1] - self.still[1][1]) > STOP_EPS_M or abs(wrap(pose[2] - self.still[1][2])) > STOP_EPS_RAD:
            self.still = (now, pose)
        miss = set()
        for c in self._sweeps[k:]: miss |= c - cc
        r = dict(cross_track=d, heading=h, remaining=self.arc[-1] - s)
        if miss:
            if not miss <= set(self.ev.lidar): self._halt('remaining_route_not_seen_clear')
            if self.blocked is None:                                      # a new blocked episode: new settle window (S2)
                self.blocked = pose; self.block_epoch = now; self.still = (now, pose); self._settle = []
            self.blocked_seen = True; self._settle.append((now, pose))
            self._settle = [s for s in self._settle if s[0] >= now - STOP_SETTLE_S - SETTLE_MAX_GAP_S - 1e-9]   # bounded
            if math.hypot(pose[0] - self.blocked[0], pose[1] - self.blocked[1]) > BLOCKED_COAST_M: self._halt('moved_while_blocked')
            return dict(r, state='blocked', missing=len(miss))
        # S2-A: the blocked episode is over -> its settle evidence is gone (the same token continues)
        self.blocked = None; self.blocked_seen = False; self.block_epoch = None; self._settle = []
        return dict(r, state='arrived' if self.arc[-1] - s <= 1e-6 + START_TOL_M / 2 else 'ok')

    def pose_settled_proxy(self, current, now):
        """S2 (pose-based proxy, NOT wheel-stop evidence). True only if: a blocked episode is current (S2-A), `current` is
        the last ticked pose (not older than POSE_GAP_S) and that tick was a blocked tick, the samples of this episode
        cover the last STOP_SETTLE_S without a gap > SETTLE_MAX_GAP_S, and the PATH LENGTH (sum of every step, S2-B) of
        that window is <= rate x STOP_SETTLE_S + noise, for xy and for yaw. A longer window only makes the test stricter."""
        if self.last is None or self.blocked is None or self.block_epoch is None or not self._settle: return False
        if not C._finite(now) or not 0 <= now - self.last[0] <= POSE_GAP_S: return False
        c = _pose(current); l = self.last[1]
        if math.hypot(c[0] - l[0], c[1] - l[1]) > 1e-6 or abs(wrap(c[2] - l[2])) > 1e-6: return False
        t_end = self.last[0]
        if self._settle[-1][0] != t_end: return False                      # the latest tick was not a blocked tick
        start = [k for k, s in enumerate(self._settle) if s[0] <= t_end - STOP_SETTLE_S + 1e-9]
        if not start or self._settle[start[-1]][0] < self.block_epoch: return False
        win = self._settle[start[-1]:]
        if any(b[0] - a[0] > SETTLE_MAX_GAP_S for a, b in zip(win, win[1:])): return False
        dxy = sum(math.hypot(b[1][0] - a[1][0], b[1][1] - a[1][1]) for a, b in zip(win, win[1:]))
        dyaw = sum(abs(wrap(b[1][2] - a[1][2])) for a, b in zip(win, win[1:]))
        return (dxy <= SETTLE_SPEED_MPS * STOP_SETTLE_S + SETTLE_NOISE_M
                and dyaw <= SETTLE_YAW_RATE * STOP_SETTLE_S + SETTLE_NOISE_RAD)

    def resolve_blocked(self, planner, current, now, pose_unc, contract, yaw_unc=None):
        """G5. planner(carry_cells, current, goal, inflation) -> path | None. -> dict(action='reroute'|'wait', ...).
        Only after a 'blocked' tick and a pose-settled window inside that blocked episode (proxy, see R3 above); the new path must end at the FIRST goal (x, y, yaw)."""
        if self.stopped: raise C.StopOperation(self.stopped)
        if self.goal is None or self.token is None: self._halt('no_authorised_path')
        if not self.blocked_seen or self.blocked is None: return dict(action='wait', reason='not_blocked')   # S2-A
        if not self.pose_settled_proxy(current, now): return dict(action='wait', reason='base_not_pose_settled')
        cc, uo, oy = self._usable(now, pose_unc, contract, yaw_unc); goal = self.goal
        path = planner(cc, _pose(current), goal, self.inflation(uo, pose_unc, yaw_unc, oy))
        if not path: return dict(action='wait', reason='no_detour_in_seen_cells')
        try: end = _pose(path[-1])
        except C.StopOperation: return dict(action='wait', reason='detour_invalid')
        if math.hypot(end[0] - goal[0], end[1] - goal[1]) > START_TOL_M or abs(wrap(end[2] - goal[2])) > GOAL_YAW_TOL_RAD:
            return dict(action='wait', reason='detour_other_goal')
        old = (self.block_epoch, self.blocked, self.token, self.progress, self.arc, self.arc_t, self.progress_t, self.fwd, self.fwd_max, self.still, self.blocked_seen, self._sweeps, self.last, list(self._settle))
        a = self.authorize(path, current, now, pose_unc, contract, yaw_unc=yaw_unc, _reroute_goal=goal)
        if a['allowed']: return dict(action='reroute', token=a['token'])
        (self.block_epoch, self.blocked, self.token, self.progress, self.arc, self.arc_t, self.progress_t, self.fwd, self.fwd_max, self.still, self.blocked_seen, self._sweeps, self.last, self._settle) = old
        self.goal = goal
        return dict(action='wait', reason=a['reason'])
