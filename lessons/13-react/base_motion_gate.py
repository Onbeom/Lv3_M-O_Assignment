"""Base motion gate v1 (Lv3 L3-47 K2, P1..P5). Pure logic: no ROS, no device, no output of its own. operational=False.

Every wheel command (/robot_task twist) of the mission must pass approve() and then consume() at the moment it is sent;
the caller writes the approval id next to the output so the judge can recompute it. Stop / hold never need approval
(G-C). Connected ONLY to the --mock --mission simulation (mission_sim_adapter); pc_all / vla_agent / Pi paths are not
connected (C6, separate request).

Rules (each has a test in test_base_motion_gate.py):
 B1 (P1, one form only) EMPTY HAND: the UNWIDENED approved outline (E1v2p, carry_route_gate.load_outline, SHA-bound) is
    grown by the observation / heading / pose terms only and swept along the COMMANDED twist for tick + T
    (T = POSE_GAP_S + STOP_LATENCY_S = .5 + .2 s, nominal). TRACK_TOL, HEADING_TOL and stop_travel of the carry gate are
    NOT added here (the time extension replaces them; there is no path tracking in this mode). Breakdown: terms().
    HELD: the carry gate already sweeps its widened outline (incl. stop_travel) over the authorised path; this gate only
    checks that a valid carry token is live, the arm is in the carry pose, v >= 0 and the limits. It adds no sweep, so T
    is never counted twice.
 B2 every swept cell must be usable: EvidenceMapV3.carry_cells(now, pose_unc) (seen_clear minus camera objects,
    set-aside / reserved items and lidar obstacles; D1/D2 rules unchanged), plus the cells lying FULLY inside the URDF
    base box at the current pose or at any earlier consumed pose of this map revision (the base itself occupied them;
    same 'no new item on a known-clear cell' assumption as seen_clear and as the traversed-cell rule of L3-33 sec.3),
    minus camera objects / placed / reserved / lidar obstacles. The target item is never exempt except in B5.
    K2-a (Lv3 L3-49): the base box is first SHRUNK by body_shrink = pose_unc + yaw_unc x BODY_R (BODY_R = corner radius)
    and only cells fully inside the shrunk box count (straddling cells never). The remembered cells are dropped on map
    revision change, evidence stop (localisation jump, contract change, D1..D4) and stay subject to later object / lidar
    evidence. Under-body gap (one line, nominal): URDF collision box bottom BODY_UNDER_GAP_M = .010 m < smallest
    uncrushed item dimension MIN_ITEM_DIM_M = .037 m (chocoemong 37 mm face), so an uncrushed item cannot sit under the
    base unseen. NOT measured; a crushed item thinner than .010 m is not covered (same premise as seen_clear).
    L3-51 R2: 'cells the base passed are empty' rests on the premise that no item was there in the first place
    (seen_clear, collision 0); an item PUSHED by the base is not detected. The measured under-body height is requested
    as MEASUREMENT_PROCEDURES A3 (power off, ruler); if it is larger than .010 m the measured value replaces it.
 B3 (P2) front blind band per arm pose: FRONT_BLIND maps an arm pose to its E1 rectangle. Only drive_v2 has one. Any
    other arm pose (or an unknown one) -> no empty-hand motion at all (forward, turn or reverse: the outline itself is
    only approved for drive_v2 / carry).
 B4 drive_v2 rules: E1 start_allowed before the first forward motion after a stop or an in-place turn; E2
    memory_cover_ok(frame_dt, v) for every forward command; E4 rotation_decision for every in-place turn (one cell of
    the r .30 disk not usable -> refused, the caller asks LookSession F3 / waits); reverse only inside an F3 plan
    (LookSession.decide 'reverse') and never while holding.
 B5 approved final straight (target margin .02, L3-47 G-B (i)): only straight forward (w = 0) toward a target observed
    in the base frame; the target cells are taken out of B2 and replaced by a base-frame clearance check
    front + v (tick + T) + PERCEPTION_ERR_M + TARGET_MARGIN_M <= distance to the target edge, |lateral| <= corridor.
 B6 (P3) approval id = sha256(v, w, tick number, evidence generation)[:16]. consume() accepts it once, only in the same
    tick, with the same v, w and an unchanged generation. Anything else is refused (no output may be sent).
All numbers are nominal model values, not measured (B5/B6/B9 measurements pending).
 B7 (L3-50, start zone rule, optional) attach_rule(start_zone_rule_v1.RuleClearLayer): in EMPTY-HAND mode only, the layer's
    usable cells join B2/E1/E4/F3 as 'rule_clear' (never written into the camera seen_clear store). Every approval reports
    rule_cells_used (cells of this check that were usable ONLY through the rule), the layer's map revision and source; the
    layer digest is part of the evidence generation, so an approval is bound to the layer state too.
"""
import hashlib
import json
import math

import carry_evidence_v3 as E3
import carry_route_gate as G
import carry_rules_v2 as C
import drive_pose_contract_v2 as D2

GATE_ID = 'base_motion_gate_v1'
OPERATIONAL = False
POSE_GAP_S, STOP_LATENCY_S = G.POSE_GAP_S, G.STOP_LATENCY_S
T_STOP_S = POSE_GAP_S + STOP_LATENCY_S          # .7 s nominal (B5 POSE_GAP / B6 stop latency to be measured)
V_MAX, W_MAX = G.CARRY_V_MAX, G.CARRY_W_MAX      # .08 m/s, .20 rad/s (AGENTS)
V_REVERSE_MAX = .08                              # look_around_rules_v1.V_REVERSE
BODY_BOX = (-.197, .069, -.133, .133)            # URDF r6_nominal_v1 base_link collision box (x0, x1, y0, y1)
BODY_R = max(math.hypot(x, y) for x in BODY_BOX[:2] for y in BODY_BOX[2:])   # .2377 m corner radius
BODY_UNDER_GAP_M = .010                          # URDF base_link collision box bottom above the floor (nominal, not measured)
MIN_ITEM_DIM_M = .037                            # smallest uncrushed item dimension (chocoemong 118x50x37, AGENTS)
OUTLINE_FRONT_X = .135048386                     # E1v2p extent x max (pad incl.)
TARGET_MARGIN_M = .02                            # L3-25 D2 / L3-47 G-B (i): only in the approved final straight
PERCEPTION_ERR_M = .010                          # L3-23 bound (synthetic fixture, NOT real D435; B1 measurement)
TARGET_CORRIDOR_M = .03                          # |lateral| of the target in the final straight (nominal)
SWEEP_DT_S = .05
FRONT_BLIND = {'drive_v2': D2.front_rect_cells}  # P2: arm pose -> E1 rectangle (base frame). Nothing else is computed.
CARRY_POSE = 'carry'
PRUNE_S = 5.


def approval_id(v, w, tick_no, gen):
    body = json.dumps([round(float(v), 6), round(float(w), 6), int(tick_no), str(gen)])
    return hashlib.sha256(body.encode()).hexdigest()[:16]


def _num(v): return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def generation(ev, rule=None):
    """Evidence generation: a digest of the evidence state the approval used (counts, latest stamps, stamp sums of every
    store, scan, stop and revision). Any new observation, invalidation or obstacle changes it (nominal binding, P3)."""
    def agg(d, f):
        vals = [f(v) for v in d.values()]
        return [len(vals), round(max(vals), 6) if vals else None, round(sum(vals), 6)]
    h = dict(seen=agg(ev.seen, lambda e: float(e[0]) + 1e3 * float(e[1])), lidar=agg(ev.lidar, float),
             blocked=agg(ev.blocked, float), placed=sorted((k, len(s)) for k, s in ev.placed.items()),
             reserved=sorted((k, len(s)) for k, s in ev.reserved.items()), scan=list(ev.scan) if ev.scan else None,
             stopped=ev.stopped, rev=ev.revision, trace=len(ev.trace))
    if rule is not None: h['rule'] = rule.digest()              # B7: absent when no layer is attached (old generations unchanged)
    return hashlib.sha256(json.dumps(h, sort_keys=True, default=str).encode()).hexdigest()[:16]


def body_shrink(pose_unc, yaw_unc):
    """K2-a: how much the base box is shrunk on every side before painting (position + heading x corner radius)."""
    if not (_num(pose_unc) and pose_unc >= 0 and _num(yaw_unc) and yaw_unc >= 0): return None
    return pose_unc + yaw_unc * BODY_R


def body_cells(pose, shrink=0.):
    """Map cells lying fully inside the URDF base box shrunk by `shrink` on every side at `pose` (all four corners inside).
    shrink None (unknown uncertainty) -> no cells."""
    if shrink is None or not (_num(shrink) and shrink >= 0): return set()
    x0, x1, y0, y1 = BODY_BOX; x0, x1, y0, y1 = x0 + shrink, x1 - shrink, y0 + shrink, y1 - shrink
    if x0 >= x1 or y0 >= y1: return set()
    px, py, a = pose; c, s = math.cos(a), math.sin(a); R = C.RES_M; out = set()
    xs = [px + c * x - s * y for x in (x0, x1) for y in (y0, y1)]; ys = [py + s * x + c * y for x in (x0, x1) for y in (y0, y1)]
    for i in range(math.floor(min(xs) / R), math.floor(max(xs) / R) + 1):
        for j in range(math.floor(min(ys) / R), math.floor(max(ys) / R) + 1):
            ok = True
            for cx, cy in ((i * R, j * R), ((i + 1) * R, j * R), (i * R, (j + 1) * R), ((i + 1) * R, (j + 1) * R)):
                bx, by = c * (cx - px) + s * (cy - py), -s * (cx - px) + c * (cy - py)
                if not (x0 <= bx <= x1 and y0 <= by <= y1): ok = False; break
            if ok: out.add((i, j))
    return out


def twist_poses(pose, v, w, dur, dt=SWEEP_DT_S):
    """Poses along the commanded twist for `dur` seconds (exact unicycle, sampled)."""
    n = max(1, math.ceil(dur / dt)); x, y, a = pose; out = [tuple(pose)]
    for k in range(1, n + 1):
        t = dur * k / n
        if abs(w) < 1e-9: out.append((x + v * t * math.cos(a), y + v * t * math.sin(a), a))
        else: out.append((x + v / w * (math.sin(a + w * t) - math.sin(a)), y - v / w * (math.cos(a + w * t) - math.cos(a)), G.wrap(a + w * t)))
    return out


class Refused(Exception):
    def __init__(self, reason, **info):
        super().__init__(reason); self.reason, self.info = reason, info


class BaseMotionGate:
    def __init__(self, evidence, carry_gate, tick_s):
        if not isinstance(evidence, E3.EvidenceMapV3): raise ValueError('EvidenceMapV3 required')
        if not isinstance(carry_gate, G.CarryGate) or carry_gate.ev is not evidence: raise ValueError('carry gate on the same evidence required')
        if not (_num(tick_s) and tick_s > 0): raise ValueError('tick_s')
        self.ev, self.cg, self.tick_s = evidence, carry_gate, float(tick_s)
        self.poly = carry_gate.poly; self.outline_sha = carry_gate.outline_sha
        self.rmax = carry_gate.rmax
        self.pending = None; self.used = {}         # approval id -> tick (one-shot)
        self.prev = 'stop'                          # last output: 'stop' | 'forward' | 'turn' | 'reverse'
        self.straight = None                        # (start pose, heading) of the forward straight driven since the last turn/reverse
        self.log = []                               # (tick, id, v, w, mode) of consumed approvals
        self.body_hist = set(); self._rev = evidence.revision   # B2: cells the base box fully covered at consumed poses
        self.rule = None                            # B7 start zone rule layer (L3-50), None = strict contract

    def attach_rule(self, layer):
        if self.rule is not None: raise ValueError('rule layer already attached')
        self.rule = layer

    def gen(self): return generation(self.ev, self.rule)

    # ---- P1 breakdown ----
    def terms(self, pose_unc, yaw_unc, obs_unc, obs_yaw, v, w):
        dur = self.tick_s + T_STOP_S
        g = dict(obs_pos_unc=obs_unc, obs_heading=obs_yaw, pose_unc=pose_unc, heading_x_outline=self.rmax * yaw_unc,
                 heading_x_travel=abs(v) * dur * math.sin(yaw_unc))
        return dict(grow_m=sum(g.values()), grow_terms=g, time_s=dict(tick=self.tick_s, pose_gap=POSE_GAP_S, stop_latency=STOP_LATENCY_S),
                    travel_m=abs(v) * dur, turn_rad=abs(w) * dur,
                    not_added=dict(track_tol=G.TRACK_TOL_M, heading_tol_x_outline=self.rmax * G.HEADING_TOL_RAD,
                                   stop_travel='replaced by the tick+T sweep of the commanded twist'))

    # ---- approval ----
    def approve(self, v, w, *, pose, now, tick_no, held, arm_pose, pose_unc, yaw_unc, contract, frame_dt=None,
                carry_state=None, final=None, reverse=None):
        """-> dict(ok=True, id, gen, mode, terms) or dict(ok=False, reason, ...). Never raises for a refusal; evidence stops
        (EvidenceMap D1/D2) are returned as refusals too (the map itself stays stopped)."""
        self.pending = None
        try:
            return self._approve(v, w, pose, now, tick_no, held, arm_pose, pose_unc, yaw_unc, contract, frame_dt, carry_state, final, reverse)
        except Refused as r:
            return dict(ok=False, reason=r.reason, **r.info)
        except C.StopOperation as e:
            return dict(ok=False, reason='evidence_' + e.reason)

    def _approve(self, v, w, pose, now, tick_no, held, arm_pose, pose_unc, yaw_unc, contract, frame_dt, carry_state, final, reverse):
        if not (_num(v) and _num(w)): raise Refused('twist_invalid')
        if v == 0 and w == 0: raise Refused('stop_needs_no_approval')
        if abs(w) > W_MAX + 1e-9 or v > V_MAX + 1e-9 or v < -V_REVERSE_MAX - 1e-9: raise Refused('limit')
        if not isinstance(tick_no, int) or isinstance(tick_no, bool) or not _num(now): raise Refused('tick_invalid')
        if not (isinstance(pose, (list, tuple)) and len(pose) == 3 and all(_num(p) for p in pose)): raise Refused('pose_invalid')
        if not (_num(pose_unc) and pose_unc >= 0 and _num(yaw_unc) and 0 <= yaw_unc <= E3.YAW_UNC_MAX_RAD): raise Refused('uncertainty_unknown')
        if self.ev.stopped: raise Refused('evidence_' + self.ev.stopped)
        self.ev.check_contract(contract)
        pose = tuple(float(p) for p in pose)
        if held is True:
            mode = self._held(v, arm_pose, carry_state); terms = dict(held='carry gate sweep only (P1: no second T)')
        elif held is False:
            mode, terms = self._empty(v, w, pose, now, arm_pose, pose_unc, yaw_unc, frame_dt, final, reverse)
        else:
            raise Refused('load_state_unknown')
        gen = self.gen(); aid = approval_id(v, w, tick_no, gen)
        self.pending = dict(id=aid, v=float(v), w=float(w), tick=tick_no, gen=gen, mode=mode, pose=pose, shrink=body_shrink(pose_unc, yaw_unc))
        rule = terms.pop('rule', None) if isinstance(terms, dict) else None
        rule = rule or dict(rule_cells_used=0, rule_rev=None, rule_source=None)
        return dict(ok=True, id=aid, gen=gen, mode=mode, tick=tick_no, terms=terms, **rule)

    def _held(self, v, arm_pose, cs):
        if arm_pose != CARRY_POSE: raise Refused('arm_pose_not_carry')
        if v < 0: raise Refused('reverse_while_holding')
        tok = self.cg.token
        if self.cg.stopped or tok is None: raise Refused('no_carry_token')
        if not isinstance(cs, dict) or cs.get('token') is not tok or cs.get('state') not in ('ok', 'arrived'): raise Refused('carry_state_not_ok')
        return 'held'

    def _empty(self, v, w, pose, now, arm_pose, pose_unc, yaw_unc, frame_dt, final, reverse):
        if arm_pose not in FRONT_BLIND: raise Refused('arm_pose_no_front_blind_calc', arm_pose=arm_pose)      # P2
        cc = self.ev.carry_cells(now, pose_unc)
        oy = self.ev.obs_heading_term(cc)
        if oy is None: raise Refused('observation_heading_unknown')
        uo = max((u for _, u in self.ev.seen.values()), default=0.)
        base = cc | self._body_usable(pose, body_shrink(pose_unc, yaw_unc)); ru = self._rule_usable(False)
        usable = base | ru
        t = self.terms(pose_unc, yaw_unc, uo, oy, v, w)
        c, s = math.cos(pose[2]), math.sin(pose[2])
        seen = lambda x, y: G.cell_of(pose[0] + c * x - s * y, pose[1] + s * x + c * y) in usable
        exempt = set()
        if v < 0:
            if not (isinstance(reverse, dict) and reverse.get('action') == 'reverse') or w != 0: raise Refused('reverse_without_f3')
            mode = 'reverse'
        elif v > 0:
            if final is not None: exempt = self._final(v, w, pose, final)
            if self.prev in ('stop', 'turn', 'reverse') and not D2.start_allowed(seen): raise Refused('e1_front_not_seen_clear')
            if not D2.memory_cover_ok(frame_dt, v): raise Refused('e2_memory_cover')
            mode = 'final' if final is not None else 'forward'
        else:
            if D2.rotation_decision(seen) != 'rotate': raise Refused('rotation_disk_not_seen_clear')
            mode = 'turn'
        dur = self.tick_s + T_STOP_S
        need = G.swept_cells(self.poly, twist_poses(pose, v, w, dur), t['grow_m'])
        miss = need - usable - exempt
        if miss:
            why = ('lidar_obstacle' if miss & set(self.ev.lidar) else
                   'object_cells' if any(miss & set(x) for x in [self.ev.blocked, *self.ev.placed.values(), *self.ev.reserved.values()]) else
                   'sweep_not_seen_clear')
            raise Refused(why, missing=len(miss), cells=len(need), where=self._base_xy(pose, miss))
        if ru:                                        # B7 report: cells of this check usable ONLY through the rule
            band = D2.front_rect_cells() if v > 0 else (D2.rot_disk_cells() if v == 0 else [])   # E1 / E4 cells this check read
            e1 = {G.cell_of(pose[0] + c * x - s * y, pose[1] + s * x + c * y) for x, y in band}
            used = ((need | e1) - exempt - base) & ru
            t['rule'] = dict(rule_cells_used=len(used), rule_rev=self.rule.rev, rule_source=self.rule_source())
        return mode, t

    def rule_source(self):
        import start_zone_rule_v1 as SZ
        return SZ.SOURCE

    def _rule_usable(self, held):
        if self.rule is None: return set()
        return self.rule.usable(self.ev, held)

    def _body_usable(self, pose, shrink):
        if self.ev.revision != self._rev or self.ev.stopped: self.body_hist = set(); self._rev = self.ev.revision
        if self.ev.stopped or shrink is None: return set()
        out = (body_cells(pose, shrink) | self.body_hist) - set(self.ev.blocked) - set(self.ev.lidar)
        for x in list(self.ev.placed.values()) + list(self.ev.reserved.values()): out -= x
        return out

    @staticmethod
    def _base_xy(pose, cells, k=8):
        """Report aid: base-frame centres (x forward, y left) of up to k missing cells, nearest first."""
        c, s = math.cos(pose[2]), math.sin(pose[2]); out = []
        for i, j in cells:
            dx, dy = (i + .5) * C.RES_M - pose[0], (j + .5) * C.RES_M - pose[1]
            out.append((round(c * dx + s * dy, 3), round(-s * dx + c * dy, 3)))
        return sorted(out, key=lambda q: math.hypot(*q))[:k]

    def _final(self, v, w, pose, final):
        """B5. final = dict(xy=(x, y) map, radius, cells=set(map cells of the target incl. TARGET_MARGIN)) observed now."""
        try:
            tx, ty = (float(a) for a in final['xy']); r = float(final['radius']); cells = set(final['cells'])
        except (KeyError, TypeError, ValueError):
            raise Refused('final_target_invalid')
        if w != 0 or not (_num(tx) and _num(ty) and _num(r) and r >= 0): raise Refused('final_target_invalid')
        c, s = math.cos(pose[2]), math.sin(pose[2]); dx, dy = tx - pose[0], ty - pose[1]
        ax, lat = c * dx + s * dy, -s * dx + c * dy
        if abs(lat) > TARGET_CORRIDOR_M: raise Refused('final_target_off_corridor')
        gap = ax - r - OUTLINE_FRONT_X
        if v * (self.tick_s + T_STOP_S) + PERCEPTION_ERR_M + TARGET_MARGIN_M > gap: raise Refused('final_target_clearance')
        return cells

    # ---- output ----
    def consume(self, aid, v, w, tick_no):
        """P3: called at the moment of sending. True once per approval, same tick, same v/w, unchanged generation."""
        p = self.pending; self.pending = None
        if p is None or aid != p['id'] or aid in self.used: return False
        if not (_num(v) and _num(w)) or float(v) != p['v'] or float(w) != p['w'] or tick_no != p['tick']: return False
        if self.gen() != p['gen'] or approval_id(v, w, tick_no, p['gen']) != aid: return False
        self.used[aid] = tick_no; self.used = {k: t for k, t in self.used.items() if t >= tick_no - PRUNE_S / self.tick_s}
        self.log.append((tick_no, aid, p['v'], p['w'], p['mode']))
        if self.ev.revision != self._rev or self.ev.stopped: self.body_hist = set(); self._rev = self.ev.revision
        if not self.ev.stopped: self.body_hist |= body_cells(p['pose'], p['shrink'])
        kind = 'turn' if p['v'] == 0 else ('reverse' if p['v'] < 0 else 'forward')
        if kind == 'forward' and p['w'] == 0:                 # a stop / slow-down inside one straight keeps its start
            if self.straight is None or abs(G.wrap(p['pose'][2] - self.straight[1])) > G.START_TOL_RAD: self.straight = (p['pose'], p['pose'][2])
        else:
            self.straight = None                                # turn, arc or reverse ends the driven straight
        self.prev = kind
        return True

    def note_stop(self):
        """A stop / hold was sent (always allowed, G-C). The next forward command needs E1 again."""
        self.pending = None
        if self.prev != 'stop': self.prev = 'stop'

    def reverse_path_valid(self, pose, now, pose_unc, yaw_unc=None):
        """F3 input: the forward straight driven since the last turn ends at `pose`, and every cell of the outline swept
        back along it is usable now. -> (valid, length_m)."""
        if self.straight is None: return False, 0.
        p0, hd = self.straight
        if abs(G.wrap(pose[2] - hd)) > G.START_TOL_RAD: return False, 0.
        L = (pose[0] - p0[0]) * math.cos(hd) + (pose[1] - p0[1]) * math.sin(hd)
        lat = -(pose[0] - p0[0]) * math.sin(hd) + (pose[1] - p0[1]) * math.cos(hd)
        if L < C.RES_M or abs(lat) > G.START_TOL_M: return False, 0.
        try: cc = self.ev.carry_cells(now, pose_unc)
        except C.StopOperation: return False, 0.
        usable = cc | self._body_usable(pose, body_shrink(pose_unc, yaw_unc)) | self._rule_usable(False)   # F3 reverse is empty hand only (B4); yaw unknown -> no body cells
        return (not (G.swept_cells(self.poly, [pose, (p0[0], p0[1], hd)], 0.) - usable)), L
