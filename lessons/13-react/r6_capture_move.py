#!/usr/bin/env python3
"""Folded rest pose <-> capture pose (LIM_CAPTURE) by direct OpenCR control-table access (FW_GOAL_SYNC_AUDIT B-plan v2).

Pi only, bringup/executors NOT running, exclusive serial port. Executes ONLY a PC plan (capture_move_plan.py)
given with its SHA-256 and --kind unfold|fold. An unfold plan must reference a verified fold-back plan; a session
ends only after folding back onto the support, then power may be switched off. Mid-way stop: never power/torque
OFF -- snapshot, re-plan from that pose, re-review. Default action 'inspect' opens nothing. 'execute' requires the release manifest, the
operation approval receipt listing 'capture-move', the reviewed SDK fingerprint and a typed operator token.

Never writes: torque (149/199), cmd_vel (150-170), gripper commit (221), gripper profile triggers (305/329).
Order: preflight reads -> sentinel goal freshness (222, no heartbeat) -> |goal-present|<=3 tick (boot hold)
-> profiles written inside a heartbeat window and verified non-zero via sentinel+RD -> per waypoint: one joint,
goal commit (220) inside a heartbeat window, 222 sentinel read-back == target, present/current watch.
Any fault: hold at present (one commit attempt, verified) and stop. Communication error: no further writes.
Limits: current/present watching relies on OpenCR mailbox freshness (F4); a stalled present (no >=2 tick change in
1 s before arrival) is treated as a fault. Drive Mode (EEPROM 10) is not readable here: if profiles were
time-based, 8/3 would mean 8 ms/3 ms; the overspeed hold (>2x ~11 deg/s) and the <=60 tick (~5 deg) waypoint cap are
then the real safety bound for the first waypoint.
No automatic retry. The arm stays torque ON (boot hold) at the last verified goal.
Receipt binding (Lv3 L3-09): before the device is opened the receipt's capture_move block must approve this plan SHA
for --kind, --current-limit-ma <= its max, profile 8/3 and a per-boot budget; reports/capture_move_state.json records the
attempt (atomic, fsync) BEFORE device access and the result after. unfold only with no history or after a fold
folded_on_support; fold only after unfold capture_pose_reached; any stop / missing result locks every kind across
reboots until a NEW reviewed receipt. A new receipt's epoch starts from capture_move.initial_state
(folded | capture_pose | stopped_recovery + start_ticks), which must agree with the previous epoch's last record (F1).
"""
import argparse, hashlib, json, math, sys, time
from pathlib import Path
import capture_limits as CL
import capture_limits_v2 as CL2
from arm_frames import inside as _inside
# C6 (Lv3 L3-14): plans are bound to an envelope by id+SHA. Only the side-capture v2 envelope (B-left) is accepted.
# capture_read3_v1 (read3, front view) is RETRACTED (CAPTURE_POSE_V2.md 0-BG): its plans are refused, file kept byte-identical.
ENVELOPES = {CL2.ENVELOPE_ID_V2: (CL.limits_sha(CL2.LIM_CAPTURE_V2), CL2.LIM_CAPTURE_V2)}
RETRACTED_ENVELOPES = {CL.ENVELOPE_ID: CL.limits_sha()}


def plan_envelope(p):
    if p.get('envelope_id') in RETRACTED_ENVELOPES:
        raise ValueError(f"plan envelope {p.get('envelope_id')} is retracted")
    env = ENVELOPES.get(p.get('envelope_id'))
    if env is None or p.get('envelope_sha256') != env[0]:
        raise ValueError('plan envelope differs from an accepted LIM_CAPTURE')
    return env[1]

ID = 200
GOAL = (200, 204, 208, 212, 216)
PRESENT = (224, 228, 232, 236, 240)
CURRENT = (264, 266, 268, 270)
ACC = (284, 288, 292, 296)
VEL = (308, 312, 316, 320)
READ = {10: 4, 14: 1, 15: 1, 16: 1, 19: 1, 148: 1, 149: 1, 199: 1,
        **{a: 4 for a in GOAL + PRESENT + ACC + VEL}, **{a: 2 for a in CURRENT}}
WRITE = {19: 1, 220: 1, 222: 1, 304: 1, 306: 1, 328: 1, 330: 1, **{a: 4 for a in GOAL + ACC + VEL}}
SENTINEL = tuple(0x7FFFFF00 + i for i in range(5))     # outside every Dynamixel position-mode range
PROFILE_SENTINEL = 0x7FFFFE00
PROFILE_VEL, PROFILE_ACC = 8, 3                        # 8*0.229 rpm ~ 11 deg/s; never 0 (=infinite)
HOLD_TOL, ARRIVE_TOL, STATIONARY_TOL = 3, 12, 12       # ticks (1 tick = 0.088 deg)
WINDOW_S = .35                                         # firmware connection lasts 500 ms after a heartbeat change
MA_PER_UNIT = 2.69
DEFAULT_CURRENT_LIMIT_MA = 900.
PLAN_CURRENT_LIMIT_MA = 540.       # plan's static estimate must stay <= 60 % of the runtime limit
# Lv3 (load under-estimate, 2026-12-04): a 'probe' plan lifts ONE joint <= 20 ticks off the support with a model
# feed-forward bias, dwells, and returns to the support. Its expected current carries the calibration factor (>= 1.33),
# so it may exceed 540 (cap 700); the runtime bound stays expected + 250 and never above the 900 mA limit.
PROBE_CURRENT_LIMIT_MA, PROBE_MAX_LIFT_TICKS, PROBE_BIAS_CAP_MAX = 700., 20, 60
# User decision 2026-12-04 ("operator watch"): the arm is heavier than the model and sticks (654 mA at a 43-tick gap
# did not lift j3). With --operator-watch the user watches and presses Ctrl+C (= hold at present, torque stays ON).
# Then: per-joint expected+250 bound is not used (the 900 mA runtime limit still holds), the bias cap is 900/16 = 56
# ticks, and a 'weak'/'jam' response keeps stepping 4 ticks (current rises toward the 900 mA limit) instead of holding.
OPERATOR_COMP_MAX = 56
K_MA_PER_TICK = 16.                # P-servo stiffness measured at the stage-1 stop (-80 mA / 5 ticks, 654 mA / 41 ticks)
EXCESS_MARGIN_MA = 250.            # C1: hold if |measured| > |expected at adjacent waypoints| + 250 mA (contact/model mismatch)
STALE_TICKS, STALE_S = 2, 1.0      # moving joint must change >=2 ticks within 1 s until it arrives
OVERSPEED_FACTOR = 2.              # >2x expected (~22 deg/s) => hold; per-waypoint <=60 ticks bounds a time-based-mode jump
# Lv3 stage-1 stop (2026-12-04): the servo is P-only, so a loaded joint stops short of its goal (gravity sag). Incremental
# compensation runs ONLY after a stall: +4 ticks toward the plan target per step (cumulative <= 40), each step must be
# followed by >= 50 % of the step; rising current with < 1 tick motion = jam -> hold. Arrival stays plan target +- 12.
COMP_STEP, COMP_MAX, COMP_FOLLOW, COMP_RESP_S = 4, 40, .5, 1.2
COMP_RUN_MAX_STEPS = 120          # whole run: <= 120 extra goal commits (each a normal heartbeat-window + 222-verified commit)
SPEED_WINDOW_S = .04
# Lv3 L3-17 (3)(b): near the folded pose (every joint within 120 ticks of it, unfold OR fold) stationary joints may
# drift only +-6 ticks (model FCL with +-6 sag: sag_geometry_v2_d6). Elsewhere +-12 (>= 10 mm at +-12).
NEAR_FOLD_TICKS, NEAR_FOLD_STATIONARY_TOL = 120, 6
# The +-12 sag-geometry violations also include samples 105..127 (j3 3178, j4 1540: NOT within 120 ticks of the fold), so
# the 6-tick limit applies on the WHOLE path: stationary <= 6, settle to <= 3, moving joint past its target <= 6.
PATH_STATIONARY_TOL, PATH_SETTLE_TOL, OVERSHOOT_TOL = 6, 3, 6
START_TOL_TICKS = 23               # = plans' start_tolerance_ticks (receipt held_goal must lie within it)
SETTLE_TOL, SETTLE_WAIT_S = 6, 1.5  # waypoint boundary: every joint within 6 ticks of its plan position before the next commit
SAG_MIN_MA = 20.                   # current must clearly push toward the target (sign: + current = + ticks)
SUPPORT_ZONE_TICKS = 120           # fold: waypoints within 120 ticks (10.5 deg) of the folded pose on every joint = support zone
PRE_SAG_TOL = 12                   # preflight: boot goal may differ from present by <= 12 ticks only in the sag shape
SUPPORT_MAX_MA = 250.             # on support the joint should carry little load
STATIONARY_TOL_NOTE = 'stationary joints are compared with their PLAN position (bias excluded), tolerance 12'


STOP_NOTICE = ('중간 정지: 팔은 받침을 떠난 상태에서 토크로 버티고 있을 수 있습니다. 전원 OFF·토크 OFF(release)를 하지 마세요. '
               '그 자리에서 snapshot 1회 → PC에서 그 자세 기준 재계획(펼치기 또는 접기) → Lv3 재검토 순서로 복구합니다. '
               '세션 끝에는 접기 계획(--kind fold)으로 받침에 내려놓은 뒤에만 전원을 끕니다.')


class Fault(Exception):
    pass


class StartMismatch(Fault):
    """Preflight start pose differs from the plan (> start tolerance). Nothing was written."""


class CommFault(Fault):
    """Transport/status uncertainty: no further device writes are allowed."""


def tick_to_raw(t):
    return (t - 2048) * math.pi / 2048


class Bus:
    """Allowlisted register access over the reviewed SDK (id 200 only). Logs every write."""
    def __init__(self, port, packet, clock=time.monotonic):
        self.port, self.packet, self.clock = port, packet, clock
        self.writes, self.dead = [], False

    def read(self, a, n):
        if self.dead:
            raise CommFault('bus closed after communication fault')
        if READ.get(a) != n:
            raise ValueError(f'READ not allowlisted {a}/{n}')
        data, comm, err = self.packet.readTxRx(self.port, ID, a, n)
        if comm != 0 or err != 0 or not isinstance(data, (list, tuple)) or len(data) != n:
            self.dead = True
            raise CommFault(f'READ {a} comm={comm} err={err}')
        return int.from_bytes(bytes(data), 'little', signed=a >= 200)

    def write(self, a, n, v):
        if self.dead:
            raise CommFault('bus closed after communication fault')
        if WRITE.get(a) != n or type(v) is not int:
            raise ValueError(f'WRITE not allowlisted {a}/{n}')
        row = dict(t=round(self.clock(), 4), addr=a, value=v); self.writes.append(row)
        comm, err = self.packet.writeTxRx(self.port, ID, a, n, list(v.to_bytes(n, 'little', signed=v < 0)))
        row.update(comm=comm, error=err)
        if comm != 0 or err != 0:
            self.dead = True
            raise CommFault(f'WRITE {a} comm={comm} err={err}')


FP_STEP = 55          # from-present path: <= 55 ticks (~4.8 deg) per waypoint
FP_PRE_Q3_DEG = 80.   # lift j3 to 80 deg (logical) before swinging j4 (plan v2 q3_pre80_q4 order)


def path_from_present(present, target, offsets):
    """User decision 12-04: unfold from ANY present pose. Order j3 -> 80 deg (only if it must lift), j4, j3, j2, j1;
    each joint in <= FP_STEP tick waypoints."""
    pre = int(round((math.radians(FP_PRE_Q3_DEG) + offsets[2]) * 4096 / (2 * math.pi) + 2048))
    cur = list(present[:4]); wps = []
    def go(j, t):
        while cur[j] != t:
            d = t - cur[j]; cur[j] += max(-FP_STEP, min(FP_STEP, d)); wps.append(list(cur))
    if cur[2] > pre:
        go(2, pre)
    for j in (3, 2, 1, 0):
        go(j, target[j])
    return wps


def load_plan(path, expected_sha, offsets, kind=None):
    raw = Path(path).read_bytes()
    if hashlib.sha256(raw).hexdigest() != expected_sha:
        raise ValueError('plan SHA mismatch')
    p = json.loads(raw)
    if p.get('from_present') is True:      # user decision 12-04: start = present at preflight; only the target is fixed
        if p.get('schema') != 'r6_capture_move_plan_v2' or p.get('kind') != 'unfold' or (kind is not None and kind != 'unfold'):
            raise ValueError('from_present plan must be an unfold plan_v2')
        if not isinstance(p.get('fold_plan_sha256'), str) or p.get('excess_current_margin_ma') != EXCESS_MARGIN_MA:
            raise ValueError('from_present plan needs fold_plan_sha256 and the 250 mA margin')
        if offsets is None or len(p['offsets']) != 4 or any(abs(a - b) > 1e-6 for a, b in zip(p['offsets'], offsets)):
            raise ValueError('plan offsets differ from saved calibration (no re-zero allowed)')
        t = p.get('target_ticks')
        if not (isinstance(t, list) and len(t) == 4 and all(type(x) is int for x in t)):
            raise ValueError('from_present plan target missing')
        if not _inside([tick_to_raw(x) - o for x, o in zip(t, offsets)], plan_envelope(p)):
            raise ValueError('plan capture end outside LIM_CAPTURE')
        p.setdefault('start_ticks', None); p.setdefault('waypoints', [])
        return p
    if p.get('schema') != 'r6_capture_move_plan_v2' or p.get('ok') is not True or p.get('kind') not in ('unfold', 'fold', 'probe'):
        raise ValueError('plan not approved by its own FCL/current rule')
    if kind is not None and p['kind'] != kind:
        raise ValueError(f'plan kind {p["kind"]} != requested {kind}')
    probe = p['kind'] == 'probe'
    lim = None if probe else plan_envelope(p)
    cap = PROBE_CURRENT_LIMIT_MA if probe else PLAN_CURRENT_LIMIT_MA
    if type(p.get('max_expected_current_ma')) not in (int, float) or p['max_expected_current_ma'] > cap:
        raise ValueError(f'plan expected static current missing or > {cap:.0f} mA')
    exp = p.get('expected_current_ma')
    if not isinstance(exp, list) or len(exp) != len(p.get('waypoints', [])) + 1 or any(
            not isinstance(r, list) or len(r) != 4 or any(type(v) not in (int, float) or not 0 <= v <= cap for v in r) for r in exp):
        raise ValueError('plan per-waypoint expected current missing/invalid')
    if probe:
        check_probe(p)
    if p.get('excess_current_margin_ma') != EXCESS_MARGIN_MA:
        raise ValueError('plan excess-current margin differs from reviewed 250 mA')
    if p['kind'] == 'unfold' and not isinstance(p.get('fold_plan_sha256'), str):
        raise ValueError('unfold plan must reference its verified fold-back plan')
    if offsets is None or len(p['offsets']) != 4 or any(abs(a - b) > 1e-6 for a, b in zip(p['offsets'], offsets)):
        raise ValueError('plan offsets differ from saved calibration (no re-zero allowed)')
    prev = list(p['start_ticks'])
    for w in p['waypoints']:
        changed = [j for j in range(4) if w[j] != prev[j]]
        if len(changed) != 1 or abs(w[changed[0]] - prev[changed[0]]) > 60:
            raise ValueError('plan waypoint must change exactly one joint by <= ~5 deg')
        prev = list(w)
    if not p['waypoints'] or prev != p['target_ticks']:
        raise ValueError('plan does not end at target')
    if probe:
        return p
    inside = p['target_ticks'] if p['kind'] == 'unfold' else p['start_ticks']
    if not _inside([tick_to_raw(t) - o for t, o in zip(inside, offsets)], lim):
        raise ValueError('plan capture end outside LIM_CAPTURE')
    return p


def check_probe(p):
    """probe: start == target (back on the support), one joint only, <= 20 ticks off the start, per-waypoint
    feed-forward bias on that joint only (|bias| <= bias_cap <= 60, toward the lift), the return leg flagged as support
    (bias 0), dwell >= 0."""
    s, wps, n = p['start_ticks'], p['waypoints'], len(p['waypoints'])
    if p['target_ticks'] != s:
        raise ValueError('probe must end where it started (on the support)')
    moved = {j for w in wps for j in range(4) if w[j] != s[j]}
    if len(moved) != 1:
        raise ValueError('probe moves exactly one joint')
    j = moved.pop()
    if max(abs(w[j] - s[j]) for w in wps) > PROBE_MAX_LIFT_TICKS:
        raise ValueError(f'probe lifts more than {PROBE_MAX_LIFT_TICKS} ticks')
    cap = p.get('bias_cap_ticks')
    if type(cap) is not int or not 0 < cap <= PROBE_BIAS_CAP_MAX:
        raise ValueError('probe bias_cap_ticks missing or > 60')
    ff, sup, dw = p.get('ff_bias_ticks'), p.get('support_leg'), p.get('dwell_s')
    if not (isinstance(ff, list) and isinstance(sup, list) and isinstance(dw, list) and len(ff) == len(sup) == len(dw) == n):
        raise ValueError('probe per-waypoint ff_bias_ticks / support_leg / dwell_s missing')
    lift = 1 if wps[0][j] > s[j] else -1
    for i, (b, sp, d) in enumerate(zip(ff, sup, dw)):
        if len(b) != 4 or any(type(x) is not int for x in b) or any(b[k] for k in range(4) if k != j):
            raise ValueError('probe feed-forward only on the probed joint')
        if abs(b[j]) > cap or (b[j] and b[j] * lift < 0):
            raise ValueError('probe feed-forward bias must point along the lift and stay within the cap')
        if sp is not True and sp is not False or (sp and b[j]):
            raise ValueError('probe support leg must carry no bias')
        if type(d) not in (int, float) or not 0 <= d <= 5:
            raise ValueError('probe dwell must be 0..5 s')
    if not sup[-1]:
        raise ValueError('probe must end on a support leg')


def same_device(device, aliases=('/dev/opencr', '/dev/ttyACM0')):
    """Lv3 [3]e: all names must resolve to one character device; serial_users compares realpaths."""
    import os, stat
    real = os.path.realpath(device)
    if not stat.S_ISCHR(os.stat(real).st_mode):
        raise ValueError('device is not a character device: ' + real)
    seen = {a: os.path.realpath(a) for a in aliases if os.path.exists(a)}
    if any(r != real for r in seen.values()):
        raise ValueError(f'OpenCR aliases resolve to different devices: {seen} vs {real}')
    return real


class Mover:
    def __init__(self, bus, plan, offsets, clock=time.monotonic, sleep=time.sleep, current_limit_ma=DEFAULT_CURRENT_LIMIT_MA, log=None,
                 expect_goal=None, operator_watch=False):
        if not 100 <= current_limit_ma <= 1200:
            raise ValueError('current limit must be 100..1200 mA')
        self.bus, self.plan, self.off, self.clock, self.sleep = bus, plan, offsets, clock, sleep
        self.limit_units = current_limit_ma / MA_PER_UNIT
        self.events = []; self.log = log or (lambda s: None)
        self.commanded = None; self.gripper_goal = None; self.profiles_ok = False
        self.expect_goal = expect_goal    # last goal recorded in the state file (or receipt initial_state.held_goal_ticks)
        self.final_goal = None
        self.folded = list((plan['start_ticks'] or [0, 0, 0, 0]) if plan['kind'] in ('unfold', 'probe') else plan['target_ticks'])
        self.comp_max = plan.get('bias_cap_ticks', COMP_MAX) if plan['kind'] == 'probe' else COMP_MAX
        self.operator_watch = bool(operator_watch)
        if self.operator_watch:
            self.comp_max = min(OPERATOR_COMP_MAX, int(current_limit_ma / K_MA_PER_TICK))

    def ev(self, kind, **kw):
        self.events.append(dict(t=round(self.clock(), 3), kind=kind, **kw)); self.log(kind + ' ' + json.dumps(kw))

    # --- primitives -------------------------------------------------------------------------------
    def present(self):
        return [self.bus.read(a, 4) for a in PRESENT]

    def currents(self):
        return [self.bus.read(a, 2) for a in CURRENT]

    def read_goals(self):
        """Sentinel -> 222 -> read. 222 has no connection gate; a failed servo syncRead leaves the sentinel."""
        for a, s in zip(GOAL, SENTINEL):
            self.bus.write(a, 4, s)
        self.bus.write(222, 1, 1)
        g = [self.bus.read(a, 4) for a in GOAL]
        if any(x == s for x, s in zip(g, SENTINEL)):
            raise Fault('goal read-back not fresh (sentinel unchanged); mailbox holds sentinel, do not trigger 220')
        if any(not 0 <= x <= 4095 for x in g):
            raise Fault('goal outside position-mode tick range: ' + str(g))
        return g

    def window(self):
        hb = self.bus.read(19, 1)
        self.bus.write(19, 1, (hb + 1) % 256)
        t0 = self.clock()
        while self.clock() - t0 < .2:
            if self.bus.read(15, 1) == 1:
                return t0
            self.sleep(.01)
        raise Fault('heartbeat window did not open (connection flag stayed 0)')

    def in_window(self, t0):
        if self.clock() - t0 > WINDOW_S:
            raise Fault('heartbeat window expired before trigger')

    # --- phases -----------------------------------------------------------------------------------
    def preflight(self):
        if self.bus.read(14, 1) != 0:
            raise Fault('firmware debug_mode on (connection always true)')
        if self.bus.read(16, 1) != 1:
            raise Fault('manipulator not connected')
        if self.bus.read(199, 1) != 1:
            raise Fault('arm torque not all ON (AND flag 0 or read failure); release-recovery path is separate')
        if self.bus.read(15, 1) != 0:
            raise Fault('another heartbeat source is active (connection flag 1)')
        p = self.present()
        if self.plan.get('from_present'):
            wps = path_from_present(p, self.plan['target_ticks'], self.off)
            row = [100.] + [PLAN_CURRENT_LIMIT_MA] * 3
            self.plan.update(start_ticks=list(p[:4]), waypoints=wps, expected_current_ma=[row] * (len(wps) + 1))
            self.folded = list(p[:4])
            self.ev('path_from_present', start=p[:4], target=self.plan['target_ticks'], waypoints=len(wps))
        d = [abs(a - b) for a, b in zip(p[:4], self.plan['start_ticks'])]
        if max(d) > self.plan['start_tolerance_ticks']:
            raise StartMismatch(f'start pose differs from plan by {d} ticks; re-plan from a fresh snapshot')
        g = self.read_goals()
        strict = self.expect_goal == 'present'           # fresh boot: firmware set goal = present, no sag tolerance
        if strict:
            self.expect_goal = None
        if (self.expect_goal is not None and g[:4] != list(self.expect_goal)
                and all(abs(a - b) <= PRE_SAG_TOL for a, b in zip(g[:4], p[:4]))):
            # the capture launch (ros2_control) re-commands goal = present on activation; a goal near present is a plain
            # hold (the sag-shape check below still applies, without a recorded goal: <= 12 ticks)
            self.ev('goal_rewritten_at_present', goal=g[:4], recorded=list(self.expect_goal), present=p[:4])
            self.expect_goal = None
        if self.expect_goal is not None and g[:4] != list(self.expect_goal):
            raise Fault(f'held goal {g[:4]} != last recorded goal {self.expect_goal}; something wrote the goal since; writing nothing')
        gap = [abs(a - b) for a, b in zip(g, p)]
        c = self.currents()
        # Sag at start: goal - present must have the P-servo signature (current pushes toward goal, >= 20 mA).
        # Without a recorded goal: <= 12 ticks. With the goal matching the state file/receipt exactly: <= COMP_MAX + SETTLE_TOL,
        # because a previous run legitimately ends with a compensation bias in the held goal.
        tol = HOLD_TOL if strict else (PRE_SAG_TOL if self.expect_goal is None else COMP_MAX + SETTLE_TOL)
        sag_ok = [x <= HOLD_TOL or (x <= tol and (g[j] - p[j]) * c[j] > 0 and abs(c[j]) * MA_PER_UNIT >= SAG_MIN_MA)
                  for j, x in enumerate(gap[:4])]
        if not all(sag_ok) or gap[4] > HOLD_TOL:
            raise Fault(f'boot goal != present {gap} ticks (current {[round(x * MA_PER_UNIT) for x in c]} mA); writing nothing')
        self.commanded, self.gripper_goal = g[:4], g[4]
        # plan position = where the arm IS for a sagging joint (the held goal carries its bias), else the held goal
        self.planned = [p[j] if gap[j] > HOLD_TOL else g[j] for j in range(4)]
        self.bias = [g[j] - self.planned[j] for j in range(4)]; self.comp_steps = 0
        self.ev('preflight_ok', present=p, goal=g, start_delta=d, current_ma=[round(x * MA_PER_UNIT) for x in c],
                sag_at_start=[j + 1 for j, x in enumerate(gap[:4]) if x > HOLD_TOL], bias_at_start=list(self.bias), expected_goal=self.expect_goal)

    def set_profiles(self):
        for a in ACC:
            self.bus.write(a, 4, PROFILE_ACC)
        for a in VEL:
            self.bus.write(a, 4, PROFILE_VEL)
        t0 = self.window()
        self.bus.write(304, 1, 1); self.bus.write(328, 1, 1); self.in_window(t0)
        for a in ACC + VEL:
            self.bus.write(a, 4, PROFILE_SENTINEL)
        self.bus.write(306, 1, 1); self.bus.write(330, 1, 1)
        acc = [self.bus.read(a, 4) for a in ACC]; vel = [self.bus.read(a, 4) for a in VEL]
        if acc != [PROFILE_ACC] * 4 or vel != [PROFILE_VEL] * 4:
            raise Fault(f'profile not applied/verified acc={acc} vel={vel}; no goal will be committed')
        self.profiles_ok = True; self.ev('profiles_ok', acc=acc, vel=vel)

    def commit(self, target):
        if not self.profiles_ok:
            raise Fault('profile not verified; goal commit forbidden')
        for a, v in zip(GOAL[:4], target):
            self.bus.write(a, 4, v)
        t0 = self.window(); self.bus.write(220, 1, 1); self.in_window(t0)
        g = self.read_goals()
        if g[:4] != list(target):
            raise Fault(f'goal commit not reflected: wanted {target} got {g[:4]}')
        if abs(g[4] - self.gripper_goal) > HOLD_TOL:
            raise Fault('gripper goal changed unexpectedly')
        self.commanded = list(target)

    def hold(self, reason):
        """One attempt: commit present as goal and verify. Then stop. (b) records the last 0.5 s of currents."""
        now = self.clock(); recent = [r for r in getattr(self, 'trace', []) if now - r[0] <= .5]
        cur = dict(last_ma=recent[-1][2] if recent else None,
                   max_abs_ma=[max(abs(r[2][j]) for r in recent) for j in range(4)] if recent else None)
        try:
            p = self.present()[:4]
            self.commit(p); self.final_goal = list(p)
            self.ev('held_at_present', reason=reason, present=p, goal_before=getattr(self, 'last_goal', None), **cur)
        except CommFault:
            raise
        except Fault as e:
            self.ev('hold_failed', reason=reason, error=str(e))
        raise Fault(reason)

    def watch(self, joint, bound, expect_dps):
        """One read of present/current with the reviewed limits. Returns (present, currents)."""
        p = self.present(); c = self.currents(); now = self.clock()
        self.trace = (getattr(self, 'trace', []) + [(now, p[:4], [round(x * MA_PER_UNIT) for x in c])])[-40:]
        if any(abs(x) > self.limit_units for x in c):
            self.hold(f'current limit exceeded {[round(x * MA_PER_UNIT) for x in c]} mA')
        if bound and any(abs(x) > b for x, b in zip(c, bound)):
            self.hold(f'current above expected+{EXCESS_MARGIN_MA:.0f} mA {[round(x * MA_PER_UNIT) for x in c]} vs {[round(b * MA_PER_UNIT) for b in bound]}')
        if self._last is None or self._last[2] != joint:
            self._last = (now, p[joint], joint)
        elif now - self._last[0] >= SPEED_WINDOW_S:   # >= 40 ms window so +-1 tick read noise cannot look like speed
            dps = abs(p[joint] - self._last[1]) * 360 / 4096 / (now - self._last[0])
            if dps > OVERSPEED_FACTOR * expect_dps:   # Drive Mode (EEPROM 10) unverified: time-based profile would be far faster
                self.hold(f'joint{joint + 1} speed {dps:.1f} deg/s > {OVERSPEED_FACTOR}x expected {expect_dps:.1f}')
            self._last = (now, p[joint], joint)
        near = self.near_fold(p)
        tol = PATH_STATIONARY_TOL
        off = [k for k in range(4) if k != joint and abs(p[k] - self.planned[k]) > tol]
        if off:
            self.hold(f'stationary joints drifted {off} > {tol} ticks{" (near fold)" if near else ""}: present {p[:4]} plan {self.planned}')
        return p, c, now

    def near_fold(self, p):
        return all(abs(a - b) <= NEAR_FOLD_TICKS for a, b in zip(p[:4], self.folded))

    def in_support_zone(self, target, index=None):
        if self.plan['kind'] == 'probe':
            return bool(index is not None and self.plan['support_leg'][index])
        if self.plan['kind'] != 'fold':
            return False
        return all(abs(a - b) <= SUPPORT_ZONE_TICKS for a, b in zip(target, self.plan['target_ticks']))

    def goal_vector(self):
        return [a + b for a, b in zip(self.planned, self.bias)]

    def compensate(self, k, bound, expect_dps, why, settle_tol=SETTLE_TOL):
        """One 4-tick goal step on joint k toward its plan position, everything else stationary.
        Growing |bias| needs the P-only servo signature (current pushes toward goal, >= 20 mA): load holds the joint back.
        Shrinking |bias| (back toward the reviewed plan path) is always allowed. Response: >= 50 % follow, else hold."""
        p, c, _ = self.watch(k, bound, expect_dps)
        e = p[k] - self.planned[k]; goal_k = self.planned[k] + self.bias[k]; ma = c[k] * MA_PER_UNIT
        step = -COMP_STEP if e > 0 else COMP_STEP
        new = self.bias[k] + step
        grows = abs(new) > abs(self.bias[k])
        if grows and not ((goal_k - p[k]) * c[k] > 0 and abs(ma) >= SAG_MIN_MA):
            self.hold(f'joint{k + 1} present not updating / not sag-shaped: {e} ticks from plan, goal-present {goal_k - p[k]}, '
                      f'current {round(ma)} mA (stale mailbox or blocked)')
        if abs(new) > self.comp_max:
            self.hold(f'joint{k + 1} sag not compensated within {self.comp_max} ticks (e={e})')
        self.comp_steps += 1
        if self.comp_steps > COMP_RUN_MAX_STEPS:
            self.hold(f'compensation steps for this run exceed {COMP_RUN_MAX_STEPS}')
        self.bias[k] = new; goal = self.goal_vector()
        before_p, before_c = p[k], abs(c[k])
        self.commit(goal); self.last_goal = list(goal)
        ts = self.clock(); p2, c2 = p, c
        while self.clock() - ts < COMP_RESP_S:
            self.sleep(.05)
            p2, c2, _ = self.watch(k, bound, expect_dps)
            if abs(p2[k] - self.planned[k]) <= settle_tol:
                break
        follow = (p2[k] - before_p) * (1 if step > 0 else -1)
        ok = follow >= COMP_FOLLOW * COMP_STEP or abs(p2[k] - self.planned[k]) <= settle_tol
        verdict = 'sag' if ok else ('jam' if follow < 1 and abs(c2[k]) > before_c else 'weak')
        self.ev('compensation', why=why, joint=k + 1, bias=self.bias[k], goal=goal, present=p2[:4],
                current_ma=[round(x * MA_PER_UNIT) for x in c2], follow_ticks=follow, verdict=verdict)
        if verdict != 'sag' and self.operator_watch:
            return p2          # operator watch: keep pushing in 4-tick steps; 900 mA limit / bias cap / Ctrl+C stop it
        if verdict == 'jam':
            self.hold(f'joint{k + 1} current rising with < 1 tick motion after a {COMP_STEP}-tick step (jam sign)')
        if verdict == 'weak':
            self.hold(f'joint{k + 1} followed {follow} < {COMP_FOLLOW * COMP_STEP} ticks of a {COMP_STEP}-tick step')
        return p2

    def settle(self, joint, bound, expect_dps, support, travel=0, end=None):
        """Waypoint boundary: wait for the arm to stop, then bring every joint within SETTLE_TOL of its plan position
        (load changes slowly along the path, so the bias tracks it in small steps). No compensation in the fold support zone."""
        t0 = self.clock(); last = None
        while True:
            p, c, _ = self.watch(joint, bound, expect_dps)
            over = p[joint] - (self.planned[joint] if end is None else end)
            if over * travel > 0 and abs(over) > OVERSHOOT_TOL:     # still coasting past the segment end (off the reviewed path)
                self.hold(f'joint{joint + 1} overshoot {over} ticks past the segment end while settling (bias {self.bias[joint]})')
            if last is not None and max(abs(a - b) for a, b in zip(p[:4], last)) < STALE_TICKS:
                break
            if self.clock() - t0 > SETTLE_WAIT_S:
                break
            last = p[:4]; self.sleep(.3)
        # near the fold the stationary limit is 6, so settle tighter (3) to leave margin for load change within a waypoint
        tol = PATH_SETTLE_TOL
        for k in [joint] + [x for x in range(4) if x != joint]:     # the joint that just moved first (it may be up to 12 off)
            n = 0
            while abs(p[k] - self.planned[k]) > tol:
                e = p[k] - self.planned[k]
                shrink = abs(self.bias[k] + (-COMP_STEP if e > 0 else COMP_STEP)) < abs(self.bias[k])
                if (k == joint and support and not shrink and end is not None and end != self.planned[k] and e * travel > 0
                        and (p[k] - end) * travel <= 0):
                    # ran ahead but still on its own segment and no bias to give back: that position IS on the reviewed
                    # path, so it becomes the plan position (the next waypoint continues the same way)
                    self.ev('ahead_on_segment', joint=k + 1, present=p[k], waypoint=self.planned[k], segment_end=end)
                    self.planned[k] = p[k]; break
                if support and abs(self.bias[k] + (-COMP_STEP if e > 0 else COMP_STEP)) > abs(self.bias[k]):
                    break          # fold support zone: only bias-shrinking steps (back to the plan); never push toward the support
                n += 1
                if n > self.comp_max // COMP_STEP + 1:
                    self.hold(f'joint{k + 1} could not settle within {tol} ticks')
                p = self.compensate(k, bound, expect_dps, 'settle', tol)
        return p

    def move(self, target, joint, index=None, seg_end=None):
        """target = PLAN position (unbiased). Goal = plan + per-joint bias (carried: the load changes slowly)."""
        exp = self.plan['expected_current_ma']
        bound = [min(max(a, b) + EXCESS_MARGIN_MA, self.limit_units * MA_PER_UNIT) / MA_PER_UNIT
                 for a, b in zip(exp[index], exp[index + 1])] if index is not None and not self.operator_watch else None
        start = self.planned[joint]
        end = target[joint] if seg_end is None else seg_end   # last on-path position of this same-joint, same-direction run
        support = self.in_support_zone(target, index)
        ff = self.plan.get('ff_bias_ticks') if self.plan['kind'] == 'probe' else None
        if ff is not None:            # Lv3 (a'): model feed-forward per waypoint, recomputed (never carried over)
            self.bias = list(ff[index])
            self.ev('feedforward', i=index, joint=joint + 1, bias=list(self.bias))
        if support and self.bias[joint]:
            self.ev('support_zone_bias_cleared', joint=joint + 1, bias=self.bias[joint]); self.bias[joint] = 0   # Lv3: no bias into the support
        self._last = (self.clock(), self.present()[joint], joint)   # speed reference even if the move ends before the first watch read
        self.planned = list(target)
        p0 = self.present()[joint]
        goal = self.goal_vector(); self.commit(goal); self.last_goal = list(goal)
        span_deg = abs(target[joint] - start) * 360 / 4096
        expect_dps = PROFILE_VEL * .229 * 6
        timeout = 3 * span_deg / expect_dps + 2.
        t0 = self.clock(); changed_t, changed_p = t0, None
        broke = False; c_first = None
        if ff is not None and ff[index][joint]:
            self.ff_response(joint, bound, expect_dps, p0, target[joint])
        while True:
            p, c, now = self.watch(joint, bound, expect_dps)
            if not broke and abs(p[joint] - p0) >= STALE_TICKS:
                broke = True
                self.ev('breakaway', i=index, joint=joint + 1, present=p[:4], ticks_moved=p[joint] - p0,
                        current_ma=[round(x * MA_PER_UNIT) for x in c], t_s=round(now - t0, 3))
            e = p[joint] - target[joint]
            over = p[joint] - end                            # beyond the segment end in the motion direction = off the path
            if over * (target[joint] - start) > 0 and abs(over) > OVERSHOOT_TOL:
                self.hold(f'joint{joint + 1} overshoot {e} ticks past plan target (bias {self.bias[joint]})')
            if abs(e) <= ARRIVE_TOL:                        # short of target: lag stays ON the reviewed path
                p = self.settle(joint, bound, expect_dps, support, travel=target[joint] - start, end=end)
                self.dwell(joint, bound, expect_dps, index)
                return p
            if changed_p is None or abs(p[joint] - changed_p) >= STALE_TICKS:
                changed_t, changed_p = now, p[joint]
            elif now - changed_t > STALE_S:
                ma = c[joint] * MA_PER_UNIT
                if support:
                    if self.on_support_ok(p, e, ma, target[joint] - start):
                        return p
                    self.hold(f'joint{joint + 1} stopped {e} ticks from target in the fold support zone outside the support-arrival rule (no bias there)')
                comp_started = self.clock()
                self.compensate(joint, bound, expect_dps, 'stall')
                comp_elapsed = self.clock() - comp_started
                changed_t, changed_p = self.clock(), None
                # Bus round trips can make a real compensation much longer than
                # COMP_RESP_S. Do not charge that time twice to operator travel.
                extension = comp_elapsed + STALE_S + .25 if self.operator_watch else COMP_RESP_S + 1.
                timeout += extension
                self.ev('compensation_time_accounted', joint=joint + 1, elapsed_s=round(comp_elapsed, 3), extension_s=round(extension, 3))
            if now - t0 > timeout:
                self.hold(f'joint{joint + 1} did not arrive in {timeout:.1f}s')
            self.sleep(.05)

    def ff_response(self, joint, bound, expect_dps, p0, target_j):
        """Lv3 (a'): after a feed-forward commit the joint must follow >= 50 % of the commanded travel within
        COMP_RESP_S; rising current with < 1 tick motion = jam. Same two rules as the 4-tick steps."""
        need = COMP_FOLLOW * abs(target_j - p0); ts = self.clock(); c0 = None; p = None; d = 1 if target_j > p0 else -1
        while self.clock() - ts < COMP_RESP_S:
            p, c, _ = self.watch(joint, bound, expect_dps)
            if c0 is None:
                c0 = abs(c[joint])
            if (p[joint] - target_j) * d > OVERSHOOT_TOL:      # load lighter than the feed-forward assumed
                self.hold(f'joint{joint + 1} overshoot {p[joint] - target_j} ticks past target after feed-forward (load < model x factor)')
            if abs(p[joint] - p0) >= need:
                self.ev('ff_response', joint=joint + 1, follow_ticks=p[joint] - p0, verdict='ok'); return
            self.sleep(.05)
        follow = abs(p[joint] - p0)
        verdict = 'jam' if follow < 1 and abs(c[joint]) > c0 else 'weak'
        self.ev('ff_response', joint=joint + 1, follow_ticks=p[joint] - p0, current_ma=[round(x * MA_PER_UNIT) for x in c], verdict=verdict)
        self.hold(f'joint{joint + 1} feed-forward response {verdict}: followed {follow} < {need:.0f} ticks')

    def dwell(self, joint, bound, expect_dps, index):
        d = (self.plan.get('dwell_s') or [0] * len(self.plan['waypoints']))[index] if self.plan['kind'] == 'probe' else 0
        if not d:
            return
        t0 = self.clock(); rows = []
        while self.clock() - t0 < d:
            p, c, now = self.watch(joint, bound, expect_dps)
            g = self.goal_vector()
            rows.append(([round(x * MA_PER_UNIT) for x in c], [a - b for a, b in zip(g, p[:4])], p[:4]))
            self.sleep(.1)
        cur = [r[0][joint] for r in rows]; err = [r[1][joint] for r in rows]
        self.ev('dwell', i=index, joint=joint + 1, n=len(rows), s=d, current_mean_ma=round(sum(cur) / len(cur)),
                current_max_abs_ma=max(abs(x) for x in cur), goal_minus_present_mean=round(sum(err) / len(err), 1),
                goal_minus_present_max_abs=max(abs(x) for x in err), present_last=rows[-1][2], bias=list(self.bias))

    def on_support_ok(self, p, e, ma, travel):
        """Fold support zone: the arm settles on its support before the plan target. Normal end only if the arm is short
        of the target in the motion (folding) direction, current is small, and every joint is within the unfold-plan
        start tolerance of the recorded folded pose. Then the goal is set to present (no pushing) and the fold ends."""
        folded = self.plan['target_ticks']; tol = self.plan['start_tolerance_ticks']
        if travel == 0 or e * travel >= 0:          # must be SHORT of the target in the folding direction
            return False
        if not all(abs(a - b) <= tol for a, b in zip(p[:4], folded)):
            return False
        if abs(ma) > SUPPORT_MAX_MA:
            return False
        self.commit(p[:4]); self.last_goal = p[:4]
        self.ev('arrived_on_support', present=p[:4], folded=folded, current_ma=round(ma), short_ticks=e)
        self.on_support = True
        return True

    def run(self):
        self.preflight(); self.set_profiles()
        prev = list(self.plan['start_ticks']); self.on_support = False
        for i, w in enumerate(self.plan['waypoints']):
            if self.on_support:
                self.ev('skipped_after_support', i=i); prev = list(w); continue
            j = next(k for k in range(4) if w[k] != prev[k])
            target = list(self.planned); target[j] = w[j]         # unmoved joints keep their plan position (goal keeps any bias)
            seg_end, q, d = w[j], w, w[j] - prev[j]
            for nxt in self.plan['waypoints'][i + 1:]:
                moved = [k for k in range(4) if nxt[k] != q[k]]
                if moved != [j] or (nxt[j] - q[j]) * d <= 0:
                    break
                seg_end, q = nxt[j], nxt
            try:
                p = self.move(target, j, i, seg_end)
            except KeyboardInterrupt:
                self.hold('operator Ctrl+C')
            self.ev('waypoint', i=i, joint=j + 1, target=target, present=p[:4])
            prev = list(w)
        final = [tick_to_raw(t) - o for t, o in zip(self.commanded, self.off)]
        if not self.on_support and self.planned != list(self.plan['target_ticks']):
            self.hold('final plan pose differs from plan target')
        if self.plan['kind'] == 'probe' and any(self.bias):
            self.hold('probe ended with a non-zero bias (support leg must be bias 0)')
        if self.plan['kind'] == 'unfold' and not _inside(final, plan_envelope(self.plan)):
            self.hold('final commanded pose (incl. compensation) outside LIM_CAPTURE')
        t0 = self.clock(); settled = False
        while self.clock() - t0 < 3.:   # final settle so a later run's HOLD_TOL preflight is meaningful
            p = self.present()
            if all(abs(a - b) <= ARRIVE_TOL for a, b in zip(p[:4], self.planned)):
                settled = True; break
            self.sleep(.1)
        g = self.read_goals(); self.final_goal = g[:4]
        self.ev('done', goal=g, final_logical=final, settled_within_hold_tol=settled, bias=self.bias, compensation_steps=self.comp_steps)
        return final


def execute(sdk, device, plan, offsets, users, lock, current_limit_ma, log=print, expect_goal=None, operator_watch=False):
    if users(device):
        raise RuntimeError('serial device already in use')
    port = None; locked = False; bus = None; mover = None; result = dict(status='failed')
    try:
        port = sdk.PortHandler(device)
        if not port.setBaudRate(1000000):
            raise RuntimeError('serial open/baud failed')
        lock(port, True); locked = True
        if users(device):
            raise RuntimeError('competing serial user after open')
        bus = Bus(port, sdk.PacketHandler(2.0))
        mover = Mover(bus, plan, offsets, current_limit_ma=current_limit_ma, log=log, expect_goal=expect_goal,
                      operator_watch=operator_watch)
        final = mover.run()
        result = dict(status=SUCCESS[plan['kind']], final_logical=final)
    except BaseException as e:  # report every failure; never retry
        result = dict(status='stopped', error=repr(e), comm_uncertain=isinstance(e, CommFault), start_mismatch=isinstance(e, StartMismatch))
    finally:
        cleanup = []
        if port is not None:
            if locked:
                try:
                    lock(port, False)
                except Exception as e:
                    cleanup.append('unlock: ' + repr(e))
            try:
                port.closePort()
            except Exception as e:
                cleanup.append('close: ' + repr(e))
    result.update(final_goal=mover.final_goal if mover else None)
    result.update(writes=bus.writes if bus else [], events=mover.events if mover else [], cleanup_errors=cleanup,
                  torque_writes=0, wheel_writes=0, note='arm remains torque ON holding the last verified goal')
    return result


# ---- Lv3 L3-09 (a): receipt binding + persistent state lock (checked BEFORE the device is opened) ----
SUCCESS = {'unfold': 'capture_pose_reached', 'fold': 'folded_on_support', 'probe': 'probe_returned'}
STATE_FILE = 'capture_move_state.json'


def receipt_gate(receipt, kind, plan_sha256, current_limit_ma):
    cm = receipt.get('capture_move')
    if not isinstance(cm, dict):
        raise ValueError('receipt has no capture_move block')
    if (cm.get('plan_sha256') or {}).get(kind) != plan_sha256:
        raise ValueError(f'plan SHA not approved for {kind} in this receipt')
    limit = cm.get('max_current_limit_ma')
    if type(limit) not in (int, float) or not current_limit_ma <= limit:
        raise ValueError(f'--current-limit-ma {current_limit_ma} exceeds receipt limit {limit}')
    if cm.get('profile') != dict(vel=PROFILE_VEL, acc=PROFILE_ACC):
        raise ValueError('receipt profile != tool profile 8/3')
    budget = cm.get('budget_per_boot') or {}
    if type(budget.get(kind)) is not int or budget[kind] < 1:
        raise ValueError(f'no per-boot budget for {kind}')
    return cm


def _atomic_write(path, data):
    import os
    tmp = path.with_name(path.name + '.pending')
    with tmp.open('w') as f:
        f.write(json.dumps(data, indent=1)); f.flush(); os.fsync(f.fileno())
    os.replace(tmp, path)
    dfd = os.open(str(path.parent), os.O_RDONLY)
    try:
        os.fsync(dfd)
    finally:
        os.close(dfd)


def _locked_state(folder):
    import fcntl
    d = Path(folder) / 'reports'; d.mkdir(exist_ok=True)
    lock = (d / '.capture_move_state.lock').open('a+'); fcntl.flock(lock, fcntl.LOCK_EX)
    path = d / STATE_FILE
    data = json.loads(path.read_text()) if path.exists() else {}
    return lock, path, data


INITIAL_STATES = ('folded', 'capture_pose', 'stopped_recovery')


def _initial_state(cm, prev_last, has_prev_epoch):
    """Lv3 L3-10 F1: a new epoch starts from the receipt's initial_state, which must agree with the previous epoch.
    No state file and no initial_state = folded (stage-1 receipt). Returns the validated dict."""
    init = cm.get('initial_state')
    if init is None:
        if has_prev_epoch:
            raise RuntimeError('new receipt after earlier attempts must state capture_move.initial_state')
        return dict(state='folded', start_ticks=None)
    if not isinstance(init, dict) or init.get('state') not in INITIAL_STATES:
        raise ValueError('initial_state.state must be one of ' + str(INITIAL_STATES))
    ticks = init.get('start_ticks')
    if ticks is not None and (not isinstance(ticks, list) or len(ticks) != 4 or any(type(t) is not int for t in ticks)):
        raise ValueError('initial_state.start_ticks must be 4 integers')
    if init['state'] == 'stopped_recovery' and ticks is None:
        raise ValueError('stopped_recovery needs start_ticks of the re-planned recovery plan')
    held = init.get('held_goal_ticks')
    if held is not None and (not isinstance(held, list) or len(held) != 4 or any(type(t) is not int for t in held)):
        raise ValueError('initial_state.held_goal_ticks must be 4 integers')
    fresh = init.get('fresh_boot') is True
    if fresh and held is not None:
        raise ValueError('initial_state: fresh_boot and held_goal_ticks are exclusive')
    if init['state'] == 'stopped_recovery' and held is None and not fresh:
        raise ValueError('stopped_recovery needs held_goal_ticks (the goal the stopped run left) or fresh_boot '
                         '(power was cycled: the boot goal must equal present within 3 ticks)')
    if held is not None and ticks is not None and max(abs(a - b) for a, b in zip(held, ticks)) > START_TOL_TICKS:
        raise ValueError('held_goal_ticks is outside the plan start tolerance')
    # fresh_boot + folded: power was cycled (e.g. at the capture pose) and the arm came down onto its support; the strict
    # boot preflight (goal == present within 3, start within the plan tolerance) checks that before any write.
    ok = {'folded': prev_last is None or fresh or (prev_last['kind'] in ('fold', 'probe') and prev_last.get('result') == SUCCESS[prev_last['kind']]),
          'capture_pose': prev_last is not None and prev_last['kind'] == 'unfold' and prev_last.get('result') == SUCCESS['unfold'],
          'stopped_recovery': prev_last is not None and prev_last.get('result') != SUCCESS[prev_last['kind']]}[init['state']]
    if not ok:
        raise RuntimeError(f"initial_state {init['state']} contradicts the previous epoch's last record {prev_last}")
    return dict(state=init['state'], start_ticks=ticks, held_goal_ticks=held, fresh_boot=fresh)


def begin_attempt(folder, receipt_sha256, cm, kind, plan_sha256, boot_id, start_ticks=None, now=None):
    """Record the attempt durably before any device access. Raises (nothing recorded) when not allowed.
    Lock survives reboots; only a NEW receipt (re-reviewed, new SHA) starts a new epoch, from its initial_state."""
    lock, path, data = _locked_state(folder)
    try:
        if data.get('receipt_sha256') != receipt_sha256:
            prev_hist = data.get('history', []); prev_last = prev_hist[-1] if prev_hist else None
            if prev_last is None:  # an older epoch may itself be empty: look back to the last real record
                for ep in reversed(data.get('previous_epochs', [])):
                    if ep.get('history'):
                        prev_last = ep['history'][-1]; break
            init = _initial_state(cm, prev_last, bool(data.get('receipt_sha256')))
            epochs = data.get('previous_epochs', []) + ([dict(receipt_sha256=data['receipt_sha256'], initial_state=data.get('initial_state'), history=prev_hist)] if data.get('receipt_sha256') else [])
            data = dict(receipt_sha256=receipt_sha256, initial_state=init, history=[], previous_epochs=epochs)
        hist = data['history']; last = hist[-1] if hist else None; init = data.get('initial_state') or dict(state='folded', start_ticks=None)
        if cm.get('free_retry') is True:     # user decision 12-04: record only; no lock after a stop, no order/budget gate
            hist.append(dict(kind=kind, plan_sha256=plan_sha256, boot_id=boot_id, started=now or time.strftime('%Y-%m-%dT%H:%M:%S'), result=None))
            _atomic_write(path, data)
            return len(hist) - 1
        if last is not None:
            if last.get('result') is None:
                raise RuntimeError('previous attempt has no result (interrupted): locked until a new reviewed receipt')
            if last['result'] != SUCCESS[last['kind']]:
                raise RuntimeError(f"previous {last['kind']} ended {last['result']}: locked until a new reviewed receipt")
        else:  # first attempt of this epoch: start from initial_state
            if init.get('start_ticks') is not None and list(start_ticks or []) != init['start_ticks']:
                raise RuntimeError(f"plan start_ticks {start_ticks} != receipt initial_state start_ticks {init['start_ticks']}")
            last = {'folded': dict(kind='fold', result=SUCCESS['fold']), 'capture_pose': dict(kind='unfold', result=SUCCESS['unfold']),
                    'stopped_recovery': None}[init['state']]
        if init['state'] != 'stopped_recovery' or hist:
            if kind in ('unfold', 'probe') and last is not None and not (last['kind'] in ('fold', 'probe') and last['result'] == SUCCESS[last['kind']]):
                raise RuntimeError(f'{kind} needs a folded arm on its support (last fold/probe succeeded or initial_state folded)')
            if kind == 'fold' and not (last is not None and last['kind'] == 'unfold' and last['result'] == SUCCESS['unfold']):
                raise RuntimeError('fold needs the arm at the capture pose (last unfold capture_pose_reached or initial_state capture_pose)')
        used = sum(1 for h in hist if h['kind'] == kind and h['boot_id'] == boot_id)
        if used >= cm['budget_per_boot'][kind]:
            raise RuntimeError(f'per-boot budget for {kind} exhausted ({used}); no automatic retry')
        hist.append(dict(kind=kind, plan_sha256=plan_sha256, boot_id=boot_id, started=now or time.strftime('%Y-%m-%dT%H:%M:%S'), result=None))
        _atomic_write(path, data)
        return len(hist) - 1
    finally:
        lock.close()


def expected_goal(folder, index):
    """Goal the arm must still hold before attempt `index`: the previous attempt's recorded final goal in this epoch, or the
    receipt's initial_state.held_goal_ticks for the epoch's first attempt. None = not recorded (no exact-goal check)."""
    lock, path, data = _locked_state(folder)
    try:
        if index > 0:
            prev = data['history'][index - 1]
            return prev.get('final_goal') if prev.get('result') == SUCCESS.get(prev.get('kind')) else None
        init = data.get('initial_state') or {}
        return 'present' if init.get('fresh_boot') else init.get('held_goal_ticks')
    finally:
        lock.close()


def finish_attempt(folder, index, result):
    lock, path, data = _locked_state(folder)
    try:
        row = data['history'][index]
        row.update(result=result.get('status', 'failed'), final_goal=result.get('final_goal'), start_mismatch=bool(result.get('start_mismatch')),
                   comm_uncertain=bool(result.get('comm_uncertain')), error=result.get('error'))
        _atomic_write(path, data)
    finally:
        lock.close()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('action', choices=['inspect', 'execute'])
    ap.add_argument('--kind', choices=['unfold', 'fold', 'probe'], required=True)
    ap.add_argument('--plan', required=True); ap.add_argument('--plan-sha256', required=True)
    ap.add_argument('--poses', default=str(Path.home() / 'arm_poses.json'))
    ap.add_argument('--device', default='/dev/opencr')
    ap.add_argument('--current-limit-ma', type=float, default=DEFAULT_CURRENT_LIMIT_MA)
    ap.add_argument('--operator-watch', action='store_true',
                    help='user watches and presses Ctrl+C; weak/jam keep pushing up to the 900 mA limit (receipt must allow it)')
    a = ap.parse_args(argv)
    from joint_frames_relay import read_profile
    offsets, poses_sha = read_profile(a.poses)
    plan = load_plan(a.plan, a.plan_sha256, offsets, a.kind)
    summary = dict(kind=plan['kind'], plan_order=plan['chosen_order'], max_expected_current_ma=plan['max_expected_current_ma'],
                   fold_plan_sha256=plan.get('fold_plan_sha256'), waypoints=len(plan['waypoints']), start_ticks=plan['start_ticks'],
                   target_ticks=plan['target_ticks'], poses_sha256=poses_sha, profile=dict(vel=PROFILE_VEL, acc=PROFILE_ACC))
    if a.action == 'inspect':
        print(json.dumps(dict(mode='inspect', device_opened=False, **summary), indent=1)); return 0
    device = same_device(a.device)
    from r6_pose_operator import verify_release, authorize_action, idle_robot, load_reviewed_sdk
    from opencr_readonly import serial_users, exclusive
    folder = Path(__file__).resolve().parent
    verify_release(folder); receipt = authorize_action(folder, 'capture-move')
    cm = receipt_gate(receipt, plan['kind'], a.plan_sha256, a.current_limit_ma)
    if a.operator_watch and cm.get('operator_watch') is not True:
        raise ValueError('receipt does not allow --operator-watch')
    if a.operator_watch:
        print('감시 모드: 팔이 안 따라오면 900 mA까지 4 tick씩 계속 밉니다. 이상하면 즉시 Ctrl+C (그 자리 정지, 토크 유지).')
    receipt_sha = hashlib.sha256((folder / 'operation_approval.json').read_bytes()).hexdigest()
    boot_id = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    idle_robot()
    sdk, _ = load_reviewed_sdk(folder / 'reviewed_sdk_sources.json')
    what = {'unfold': '접힌 자세 → 촬영 자세', 'fold': '촬영 자세 → 접힌 받침 자세', 'probe': '받침에서 j3만 조금 들어 부하 측정 → 받침으로 복귀'}[plan['kind']]
    if input(f'팔 주변(뒤쪽 포함)을 비웠고 bringup·다른 실행기가 없습니다. {what} 이동을 하려면 MOVE: ').strip() != 'MOVE':
        raise SystemExit('operator token missing')
    index = begin_attempt(folder, receipt_sha, cm, plan['kind'], a.plan_sha256, boot_id, start_ticks=plan.get('start_ticks'))  # durable BEFORE device open
    r = dict(status='stopped', error='not completed')
    try:
        r = execute(sdk, device, plan, offsets, serial_users, exclusive, a.current_limit_ma, expect_goal=expected_goal(folder, index),
                    operator_watch=a.operator_watch)
    finally:
        finish_attempt(folder, index, r)
    r.update(summary=summary, boot_id=boot_id, operator_watch=a.operator_watch)
    out = folder / 'reports'; out.mkdir(exist_ok=True)
    path = out / time.strftime('capture_move_%Y%m%dT%H%M%S.json'); path.write_text(json.dumps(r, indent=1))
    print(json.dumps(dict(status=r['status'], error=r.get('error'), report=str(path)), ensure_ascii=False))
    if r['status'] not in ('capture_pose_reached', 'folded_on_support'):
        print(STOP_NOTICE)
        print('상태 잠금: reports/capture_move_state.json에 기록됨. 이후 capture-move는 새 재검토 영수증 전까지 모두 거부됩니다.'
              + (' 시작 자세 불일치(start_mismatch)이므로 영수증 조건상 이번 부팅에 snapshot 1회만 허용됩니다.' if r.get('start_mismatch') else ''))
    return 0 if r['status'] in ('capture_pose_reached', 'folded_on_support') else 2


if __name__ == '__main__':
    sys.exit(main())
