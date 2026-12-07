"""r6_capture_move against a fake OpenCR that follows the candidate firmware semantics (FW_GOAL_SYNC_AUDIT).
No serial port, SDK or device. Uses the real PC plan artifact (read6 -> read3, q3 first)."""
import copy, hashlib, json, math, unittest
from pathlib import Path
import r6_capture_move as M

REPO = Path(__file__).resolve().parents[2]
PLAN_PATH = REPO / 'artifacts/capture_pose_v2/move_plan_v2/move_plan_unfold_B.json'
FOLD_PATH = REPO / 'artifacts/capture_pose_v2/move_plan_v2/move_plan_fold_B.json'
OFF = [.7563, .0245, .6243, .0276]


class Clock:
    def __init__(self): self.t = 100.
    def __call__(self): return self.t
    def sleep(self, s): self.t += s


class FakeFirmware:
    def __init__(self, clock, start, **faults):
        self.c = clock; self.f = faults
        self.pos = list(start) + [1612]; self.pos = [float(x) for x in self.pos]
        boot_goal = faults.get('boot_goal', [int(x) for x in self.pos])
        self.goal = list(boot_goal); self.acc = [0] * 5; self.vel = [0] * 5
        self.t = {a: 0 for a in M.READ}; self.t.update({16: 1, 148: 1, 149: 1, 199: faults.get('torque', 1), 14: faults.get('debug', 0), 19: 7})
        self.hb_change = -10. if not faults.get('foreign_hb') else 1e9
        self.last = clock(); self.log = []; self.spike = faults.get('spike'); self.frozen = {}

    def conn(self):
        return self.f.get('foreign_hb') or (0 <= self.c() - self.hb_change < .5 and not self.f.get('no_window'))

    def step(self):
        self.c.t += .001; dt = self.c() - self.last; self.last = self.c()
        if self.f.get('blocked'): return  # e.g. resting on the support: goal != present persists
        grav = self.f.get('gravity') if (self.f.get('gravity_always') or any(x == 220 for _, x, _, _ in self.log)) else None
        if grav:      # P-only servo under a signed gravity load: rests where K*(goal-pos) = load
            st = self.f.get('stiction')       # (joint, mA): stuck until the P-servo current exceeds mA once
            for i in range(4):
                if st and i == st[0] and not self.__dict__.get('broke') and 16. * abs(self.goal[i] - self.pos[i]) < st[1]:
                    continue
                if st and i == st[0]:
                    self.broke = True
                v = self.vel[i]; rate = math.inf if v == 0 else v * .229 * 6 * 4096 / 360
                g = self.goal[i] - grav(i, self.pos[:4]) / 16.
                d = g - self.pos[i]
                self.pos[i] = g if abs(d) <= rate * dt else self.pos[i] + math.copysign(rate * dt, d)
                w = self.f.get('wall')
                if w and i == w[0]:
                    self.pos[i] = max(self.pos[i], w[1]) if w[2] < 0 else min(self.pos[i], w[1])
            return
        sag = self.f.get('sag') if (self.f.get('sag_always') or any(x == 220 for _, x, _, _ in self.log)) else None
        wall = self.f.get('wall')
        for i in range(5):
            v = self.vel[i]
            rate = math.inf if v == 0 else v * .229 * 6 * 4096 / 360 * (40 if self.f.get('time_based') else 1)
            g = self.goal[i] + (sag[1] if sag and i == sag[0] else 0)     # P-only servo: settles short by the sag
            d = g - self.pos[i]
            self.pos[i] = g if abs(d) <= rate * dt else self.pos[i] + math.copysign(rate * dt, d)
            if wall and i == wall[0]:
                self.pos[i] = max(self.pos[i], wall[1]) if wall[2] < 0 else min(self.pos[i], wall[1])

    def value(self, a):
        if a == 15: return int(bool(self.conn()))
        if a in M.PRESENT:
            i = M.PRESENT.index(a)
            if self.f.get('stale_present') and any(x == 220 for _, x, _, _ in self.log):
                return self.frozen.setdefault(i, int(round(self.pos[i])))
            return int(round(self.pos[i]))
        if a in M.CURRENT:
            j = M.CURRENT.index(a)
            if self.spike and j == self.spike[0] and abs(self.pos[j] - self.spike[1]) < 40: return 500
            ex = self.f.get('excess')   # (joint, tick_from, tick_to, mA): pushing into a support etc.
            if ex and j == ex[0] and min(ex[1], ex[2]) <= self.pos[j] <= max(ex[1], ex[2]): return int(ex[3] / 2.69)
            grav = self.f.get('gravity') if (self.f.get('gravity_always') or any(x == 220 for _, x, _, _ in self.log)) else None
            st = self.f.get('stiction')
            if grav and st and j == st[0] and not self.__dict__.get('broke'):
                return int(16. * (self.goal[j] - self.pos[j]) / 2.69)
            if grav:
                L = grav(j, self.pos[:4]); return int(max(-abs(L) - 100, min(abs(L) + 100, 16. * (self.goal[j] - self.pos[j]))) / 2.69)
            sag = self.f.get('sag'); wall = self.f.get('wall')
            if sag and j == sag[0]:     # pushes against gravity: sign opposite to the sag offset, grows with goal-present gap
                return int(math.copysign(300, -sag[1]) / 2.69)
            if wall and j == wall[0] and abs(self.pos[j] - wall[1]) < 1:
                return int(math.copysign(min(240, 60 + 4 * abs(self.goal[j] - self.pos[j])), self.goal[j] - self.pos[j]) / 2.69)
            return int(self.f.get('nominal_ma', [100, 300, 450, 200])[j] / 2.69)
        return self.t[a]

    def readTxRx(self, port, ident, a, n):
        assert ident == 200
        self.step()
        if self.f.get('comm_fail_read') == a: return [], -3001, 0
        v = self.value(a)
        return list(int(v).to_bytes(n, 'little', signed=v < 0)), 0, 0  # 1-byte items (e.g. heartbeat 167) are unsigned

    def writeTxRx(self, port, ident, a, n, data):
        self.step(); v = int.from_bytes(bytes(data), 'little', signed=False)
        self.log.append((round(self.c(), 3), a, v, bool(self.conn())))
        if self.f.get('comm_fail_write') == a: return -3001, 0
        if a == 19 and v != self.t[19]: self.hb_change = self.c()
        self.t[a] = v
        if a == 220 and v == 1 and self.conn() and not self.f.get('drop_commit'):
            self.goal[:4] = [self.t[x] for x in M.GOAL[:4]]
        if a == 222 and v == 1 and not self.f.get('stale_goal_read'):
            for x, g in zip(M.GOAL, self.goal): self.t[x] = g
        if a == 304 and self.conn() and not self.f.get('drop_profile'): self.acc[:4] = [self.t[x] for x in M.ACC]
        if a == 328 and self.conn() and not self.f.get('drop_profile'): self.vel[:4] = [self.t[x] for x in M.VEL]
        if a == 306:
            for x, g in zip(M.ACC, self.acc): self.t[x] = g
        if a == 330:
            for x, g in zip(M.VEL, self.vel): self.t[x] = g
        if a in (220, 222, 304, 306, 328, 330): self.t[a] = 0
        return 0, 0


def plan(path=PLAN_PATH):
    raw = path.read_bytes()
    return M.load_plan(path, hashlib.sha256(raw).hexdigest(), OFF)


def run(start=None, path=PLAN_PATH, **faults):
    c = Clock(); p = plan(path); fw = FakeFirmware(c, start or p['start_ticks'], **faults)
    bus = M.Bus(None, fw, clock=c); mv = M.Mover(bus, p, OFF, clock=c, sleep=c.sleep)
    err = None
    try: mv.run()
    except M.Fault as e: err = e
    return fw, bus, mv, err


class PlanTests(unittest.TestCase):
    def test_plan_binding(self):
        p = plan(); self.assertEqual(p['chosen_order'], 'q3_pre80_q4'); self.assertGreater(len(p['waypoints']), 40)
        self.assertLessEqual(p['max_expected_current_ma'], 540)
        f = plan(FOLD_PATH); self.assertEqual(p['fold_plan_sha256'], hashlib.sha256(FOLD_PATH.read_bytes()).hexdigest())
        self.assertEqual(f['start_ticks'], p['target_ticks']); self.assertEqual(f['target_ticks'], p['start_ticks'])
        self.assertEqual(f['waypoints'][:-1], [w for w in p['waypoints'][::-1][1:]])
        with self.assertRaises(ValueError): M.load_plan(PLAN_PATH, hashlib.sha256(PLAN_PATH.read_bytes()).hexdigest(), OFF, 'fold')
        raw = PLAN_PATH.read_bytes(); sha = hashlib.sha256(raw).hexdigest()
        with self.assertRaises(ValueError): M.load_plan(PLAN_PATH, '0' * 64, OFF)
        with self.assertRaises(ValueError): M.load_plan(PLAN_PATH, sha, [OFF[0] + .01, *OFF[1:]])
        with self.assertRaises(ValueError): M.load_plan(PLAN_PATH, sha, None)


class MoveTests(unittest.TestCase):
    def test_c6_retracted_v1_plan_refused(self):
        old = REPO / 'artifacts/capture_limits_v1/move_plan_unfold_read6.json'
        with self.assertRaisesRegex(ValueError, 'retracted'):
            M.load_plan(old, hashlib.sha256(old.read_bytes()).hexdigest(), OFF, 'unfold')
        self.assertEqual(set(M.ENVELOPES), {'capture_side_v2'})

    def test_happy_path_order_and_allowlist(self):
        fw, bus, mv, err = run()
        self.assertIsNone(err, err)
        p = plan()
        self.assertEqual(fw.goal[:4], p['target_ticks'])
        self.assertTrue(all(abs(a - b) <= M.ARRIVE_TOL for a, b in zip(fw.pos[:4], p['target_ticks'])))
        addrs = [w['addr'] for w in bus.writes]
        for forbidden in (149, 199, 221, 305, 329, *range(150, 174)):
            self.assertNotIn(forbidden, addrs)
        self.assertLess(addrs.index(304), addrs.index(220)); self.assertLess(addrs.index(328), addrs.index(220))
        self.assertEqual(addrs.index(222), min(addrs.index(222), addrs.index(19)))  # freshness read before any heartbeat
        for i, (t, a, v, conn) in enumerate(fw.log):  # every gated trigger was inside an open window
            if a in (220, 304, 328): self.assertTrue(conn, (t, a))
        self.assertEqual(fw.goal[4], 1612)  # gripper goal untouched
        # one joint per commit; unmoved joints keep their held goal
        commits = [e['target'] for e in mv.events if e['kind'] == 'waypoint']
        for a, b in zip([p['start_ticks']] + commits, commits):
            self.assertEqual(sum(x != y for x, y in zip(a, b)), 1)
        self.assertIsNotNone(next(e for e in mv.events if e['kind'] == 'done'))

    def test_fold_back_round_trip(self):
        fw, bus, mv, err = run()
        self.assertIsNone(err)
        c = Clock(); f = plan(FOLD_PATH); fw.c = c; fw.last = c()
        mv2 = M.Mover(M.Bus(None, fw, clock=c), f, OFF, clock=c, sleep=c.sleep)
        mv2.run()
        self.assertEqual(fw.goal[:4], f['target_ticks'])
        self.assertTrue(all(abs(a - b) <= M.ARRIVE_TOL for a, b in zip(fw.pos[:4], f['target_ticks'])))

    def test_start_offset_within_tolerance_rebases_without_moving_unplanned_joints(self):
        p = plan(); s = list(p['start_ticks']); s[1] += 15
        fw, bus, mv, err = run(start=s)
        self.assertIsNone(err, err)
        first = next(e for e in mv.events if e['kind'] == 'waypoint')
        self.assertEqual(first['target'][1], s[1])  # q2 held where it was until its own segment

    def test_preflight_refusals_write_nothing_dangerous(self):
        p = plan(); far = list(p['start_ticks']); far[2] += 40
        cases = [dict(start=far), dict(torque=0), dict(debug=1), dict(foreign_hb=True),
                 dict(stale_goal_read=True),
                 # goal above present while the j3 current pushes ticks UP = not sag-shaped (sag would leave present below goal... reversed sign)
                 dict(blocked=True, boot_goal=[int(x) + d for x, d in zip(p['start_ticks'] + [1612], (0, 0, -9, 0, 0))]),
                 dict(blocked=True, boot_goal=[int(x) + d for x, d in zip(p['start_ticks'] + [1612], (0, 0, 13, 0, 0))]),   # > PRE_SAG_TOL
                 dict(blocked=True, boot_goal=[int(x) + d for x, d in zip(p['start_ticks'] + [1612], (0, 4, 0, 0, 0))], nominal_ma=[100, 0, 450, 200])]
        for kw in cases:
            fw, bus, mv, err = run(**kw)
            self.assertIsNotNone(err, kw)
            self.assertFalse(any(w['addr'] in (19, 220, 304, 328) for w in bus.writes), kw)
            self.assertFalse(any(w['addr'] in M.GOAL[:4] and w['value'] < 0x7FFFFF00 for w in bus.writes), kw)

    def test_profile_not_applied_blocks_goal_commit(self):
        for kw in (dict(drop_profile=True), dict(no_window=True)):
            fw, bus, mv, err = run(**kw)
            self.assertIsNotNone(err); self.assertNotIn(220, [w['addr'] for w in bus.writes], kw)

    def test_dropped_commit_detected_no_motion(self):
        fw, bus, mv, err = run(drop_commit=True)
        self.assertIn('not reflected', str(err)); self.assertEqual([int(x) for x in fw.pos[:4]], plan()['start_ticks'])

    def test_current_spike_holds_at_present(self):
        p = plan(); mid = (p['start_ticks'][2] + p['target_ticks'][2]) // 2
        fw, bus, mv, err = run(spike=(2, mid))
        self.assertIn('current limit', str(err))
        held = next(e for e in mv.events if e['kind'] == 'held_at_present')
        self.assertEqual(fw.goal[:4], held['present'])
        self.assertTrue(abs(fw.goal[2] - mid) < 80)

    def test_c1_fold_tail_excess_current_holds(self):
        f = plan(FOLD_PATH); last = f['waypoints'][-2]; end = f['target_ticks']
        j = next(k for k in range(4) if last[k] != end[k])
        fw, bus, mv, err = run(path=FOLD_PATH, start=f['start_ticks'],
                               excess=(j, last[j], end[j], f['expected_current_ma'][-1][j] + 300), nominal_ma=[100, 100, 100, 100])
        self.assertIn('expected+250', str(err))
        self.assertTrue(any(e['kind'] == 'held_at_present' for e in mv.events))
        self.assertNotEqual(fw.goal[:4], end)

    def test_c1_no_false_trigger_on_round_trip_with_model_currents(self):
        for path in (PLAN_PATH, FOLD_PATH):
            p = plan(path)
            fw, bus, mv, err = run(path=path, start=p['start_ticks'], nominal_ma=[100, 300, 450, 195])   # v2 B plans: constant must stay < min(expected)+250 per joint
            self.assertIsNone(err, (path.name, err))

    def test_stale_present_holds(self):
        fw, bus, mv, err = run(stale_present=True)
        self.assertIn('not updating', str(err)); self.assertEqual(sum(w['addr'] == 220 for w in bus.writes), 2)  # move + hold

    def test_sag_compensated_in_4_tick_steps(self):
        fw, bus, mv, err = run(sag=(2, 30))       # j3 settles 30 ticks above its goal (stage-1 stop shape)
        self.assertIsNone(err, err)
        comp = [e for e in mv.events if e['kind'] == 'compensation']
        self.assertTrue(comp); self.assertTrue(all(e['verdict'] == 'sag' and e['joint'] == 3 for e in comp))
        self.assertTrue(all(abs(e['bias']) <= M.COMP_MAX and e['bias'] % 4 == 0 for e in comp))
        self.assertTrue(all(abs(a - b) <= M.ARRIVE_TOL for a, b in zip(fw.pos[:4], plan()['target_ticks'])))

    def test_sag_beyond_cap_holds(self):
        fw, bus, mv, err = run(sag=(2, 60))
        self.assertIn('not compensated within 40', str(err))
        self.assertTrue(any(e['kind'] == 'held_at_present' and e['max_abs_ma'] for e in mv.events))

    def test_jam_rising_current_without_motion_holds(self):
        p = plan(); w = next(w for w in p['waypoints'] if w[2] != p['start_ticks'][2])
        fw, bus, mv, err = run(wall=(2, w[2] + 20, -1), nominal_ma=[100, 300, 450, 200])
        self.assertIn('jam', str(err)); self.assertEqual(sum(e['kind'] == 'compensation' for e in mv.events), 1)

    def test_preflight_accepts_sag_shaped_boot_goal(self):
        p = plan(); s = list(p['start_ticks'])
        fw, bus, mv, err = run(start=s, sag=(2, 5), sag_always=True, boot_goal=[s[0], s[1], s[2] - 5, s[3], 1612])
        ok = next(e for e in mv.events if e['kind'] == 'preflight_ok'); self.assertEqual(ok['sag_at_start'], [3])

    def test_fold_arrives_on_support_short_of_target(self):
        f = plan(FOLD_PATH); last = f['waypoints'][-2]; end = f['target_ticks']
        j = next(k for k in range(4) if last[k] != end[k]); d = 1 if end[j] > last[j] else -1
        fw, bus, mv, err = run(path=FOLD_PATH, start=f['start_ticks'], wall=(j, end[j] - d * 20, d), nominal_ma=[100, 100, 100, 100])
        self.assertIsNone(err, err)
        ev = next(e for e in mv.events if e['kind'] == 'arrived_on_support'); self.assertEqual(fw.goal[:4], ev['present'])
        self.assertFalse(any(e['kind'] == 'compensation' for e in mv.events))

    def test_gravity_model_round_trip_counts_compensation(self):
        """Signed load from the plan's expected currents (minus the 100 mA floor), K = 16 mA/tick as measured at the
        stage-1 stop (-80 mA at 5 ticks). j3 lifts with negative current; j2/j4 flip sign at their current minimum."""
        p = plan(); wps = [p['start_ticks']] + p['waypoints']; exp = p['expected_current_ma']
        def at_min(j):    # gravity torque changes sign where the expected current (|torque| + 100 mA floor) bottoms out
            seg = [n for n in range(1, len(wps)) if wps[n][j] != wps[n - 1][j]]
            return wps[min(seg, key=lambda n: exp[min(n, len(exp) - 1)][j])][j]
        flip = {1: at_min(1), 3: at_min(3)}
        def grav(j, pos):
            k = min(range(len(wps)), key=lambda n: sum(abs(a - b) for a, b in zip(wps[n], pos)))
            mag = max(0., exp[min(k, len(exp) - 1)][j] - 100.)
            sign = {0: 0, 2: -1}.get(j, 1)
            if j in flip and pos[j] > flip[j]: sign = -sign
            return sign * mag
        fw, bus, mv, err = run(gravity=grav, wall=(2, p['start_ticks'][2] + 2, 1))   # folded support under link 4/5 (read6)
        self.assertIsNone(err, err)
        n_unfold = sum(e['kind'] == 'compensation' for e in mv.events)
        self.assertLessEqual(n_unfold, M.COMP_RUN_MAX_STEPS)
        c = Clock(); f = plan(FOLD_PATH); fw.c = c; fw.last = c()
        mv2 = M.Mover(M.Bus(None, fw, clock=c), f, OFF, clock=c, sleep=c.sleep, expect_goal=mv.final_goal)
        mv2.run()
        n_fold = sum(e['kind'] == 'compensation' for e in mv2.events)
        print('gravity sim compensation steps unfold/fold', n_unfold, n_fold, 'max |bias|', max(abs(b) for b in mv.bias + mv2.bias),
              'unfold s', round(c() - 100, 1))
        self.assertLessEqual(n_fold, M.COMP_RUN_MAX_STEPS)

    def test_real_stage1_stop_recovery_with_recorded_goal(self):
        """The stopped arm: held goal [2558,693,3519,2510], j3 sagging below it with a lifting (negative) current."""
        p = plan(); wps = [p['start_ticks']] + p['waypoints']; exp = p['expected_current_ma']
        def grav(j, pos):
            if j != 2: return 0.
            k = min(range(len(wps)), key=lambda n: sum(abs(a - b) for a, b in zip(wps[n], pos)))
            return -max(0., exp[min(k, len(exp) - 1)][2] - 100.)
        held = [2558, 693, 3519, 2510]
        fw, bus, mv, err = run(start=[2558, 693, 3524, 2510], boot_goal=held + [1612], gravity=grav, gravity_always=True)
        # without the recorded goal the >12-tick sag is refused before any write
        self.assertIsNotNone(err); self.assertNotIn(220, [w['addr'] for w in bus.writes])
        c = Clock(); fw2 = FakeFirmware(c, [2558, 693, 3524, 2510], boot_goal=held + [1612], gravity=grav, gravity_always=True)
        for _ in range(3000): fw2.step()
        mv2 = M.Mover(M.Bus(None, fw2, clock=c), p, OFF, clock=c, sleep=c.sleep, expect_goal=held)
        mv2.run()
        ok = next(e for e in mv2.events if e['kind'] == 'preflight_ok'); self.assertEqual(ok['sag_at_start'], [3])
        self.assertEqual(ok['bias_at_start'], [0, 0, ok['goal'][2] - ok['present'][2], 0])   # a copy: later compensation must not rewrite it
        self.assertNotEqual(ok['bias_at_start'], mv2.bias)
        self.assertTrue(all(abs(a - b) <= M.ARRIVE_TOL for a, b in zip(fw2.pos[:4], p['target_ticks'])))
        fw3 = FakeFirmware(Clock(), [2558, 693, 3524, 2510], boot_goal=[2558, 693, 3488, 2510, 1612], blocked=True)
        with self.assertRaises(M.Fault):   # held goal changed since the record and not near present -> refused
            M.Mover(M.Bus(None, fw3, clock=Clock()), p, OFF, expect_goal=held).preflight()

    def test_operator_watch_pushes_through_stiction(self):
        """User decision 12-04: real j3 needed > 654 mA to break away. Load 1.5x the model plus 750 mA stiction:
        normal mode holds ('weak'), operator watch keeps stepping (<= 56 ticks, 900 mA) and reaches B."""
        p = plan(); wps = [p['start_ticks']] + p['waypoints']; exp = p['expected_current_ma']
        def grav(j, pos):
            if j != 2: return 0.
            k = min(range(len(wps)), key=lambda n: sum(abs(a - b) for a, b in zip(wps[n], pos)))
            return -1.5 * max(0., exp[min(k, len(exp) - 1)][2] - 100.)
        fw, bus, mv, err = run(gravity=grav, gravity_always=True, stiction=(2, 850))
        self.assertIsNotNone(err)
        c = Clock(); fw2 = FakeFirmware(c, p['start_ticks'], gravity=grav, gravity_always=True, stiction=(2, 850))
        mv2 = M.Mover(M.Bus(None, fw2, clock=c), p, OFF, clock=c, sleep=c.sleep, operator_watch=True)
        self.assertEqual(mv2.comp_max, 56)
        mv2.run()
        self.assertTrue(all(abs(a - b) <= M.ARRIVE_TOL for a, b in zip(fw2.pos[:4], p['target_ticks'])))
        self.assertLessEqual(max(abs(b) for b in mv2.bias), 56)
        self.assertEqual([w for w in bus.writes if w['addr'] in (199, 149, 221)], [])

    def test_operator_watch_still_holds_at_current_limit(self):
        p = plan(); fw, bus, mv, err = None, None, None, None
        c = Clock(); fw = FakeFirmware(c, p['start_ticks'], gravity=lambda j, pos: -2000. if j == 2 else 0., gravity_always=True, stiction=(2, 5000))
        mv = M.Mover(M.Bus(None, fw, clock=c), p, OFF, clock=c, sleep=c.sleep, operator_watch=True)
        with self.assertRaises(M.Fault) as e: mv.run()
        self.assertRegex(str(e.exception), 'current limit|sag not compensated')

    def test_operator_compensation_bus_time_is_not_a_travel_timeout(self):
        p=plan();wps=[p['start_ticks']]+p['waypoints'];exp=p['expected_current_ma']
        def grav(j,pos):
            if j!=2:return 0.
            k=min(range(len(wps)),key=lambda n:sum(abs(a-b) for a,b in zip(wps[n],pos)))
            return -1.5*max(0.,exp[min(k,len(exp)-1)][2]-100.)
        class SlowCompensation(M.Mover):
            def compensate(self,*args,**kwargs):
                result=super().compensate(*args,**kwargs)
                self.sleep(4.)  # reproduce slow real bus/feedback work
                return result
        c=Clock();fw=FakeFirmware(c,p['start_ticks'],gravity=grav,gravity_always=True,stiction=(2,850))
        mover=SlowCompensation(M.Bus(None,fw,clock=c),p,OFF,clock=c,sleep=c.sleep,operator_watch=True)
        mover.run()
        self.assertTrue(any(e['kind']=='compensation_time_accounted' and e['elapsed_s']>=4. for e in mover.events))
        self.assertTrue(all(abs(a-b)<=M.ARRIVE_TOL for a,b in zip(fw.pos[:4],p['target_ticks'])))
        self.assertLessEqual(max(abs(b) for b in mover.bias),56)

    def test_fold_after_launch_rewrote_goal_near_present(self):
        f = plan(FOLD_PATH); start = list(f['start_ticks'])
        c = Clock(); fw = FakeFirmware(c, start, boot_goal=[start[0], start[1] + 2, start[2] - 3, start[3]] + [1612])
        mv = M.Mover(M.Bus(None, fw, clock=c), f, OFF, clock=c, sleep=c.sleep, expect_goal=[3410, 1882, 3174, 1540])
        mv.preflight()
        self.assertTrue(any(e['kind'] == 'goal_rewritten_at_present' for e in mv.events))
        fw2 = FakeFirmware(Clock(), start, boot_goal=[start[0], start[1], start[2] - 30, start[3], 1612], blocked=True)
        with self.assertRaises(M.Fault):
            M.Mover(M.Bus(None, fw2, clock=Clock()), f, OFF, expect_goal=[3410, 1882, 3174, 1540]).preflight()

    def test_stationary_tolerance_is_6_on_whole_path(self):
        """L3-17 (3): +-12 violations include samples outside the near-fold zone, so 6 ticks applies everywhere."""
        for path in (PLAN_PATH, FOLD_PATH):
            p = plan(path); c = Clock(); fw = FakeFirmware(c, p['start_ticks'])
            mv = M.Mover(M.Bus(None, fw, clock=c), p, OFF, clock=c, sleep=c.sleep); mv.preflight()
            mv.planned = list(p['start_ticks']); mv._last = None
            fw.pos[3] = p['start_ticks'][3] + 6; fw.goal[3] = fw.pos[3]; mv.watch(2, None, 11.)      # 6: allowed
            fw.pos[3] = p['start_ticks'][3] + 7; fw.goal[3] = fw.pos[3]
            with self.assertRaisesRegex(M.Fault, r'> 6 ticks'):
                mv.watch(2, None, 11.)
        self.assertTrue(mv.near_fold(p['target_ticks'])); self.assertFalse(mv.near_fold(p['start_ticks']))

    def test_overshoot_past_target_more_than_6_holds(self):
        p = plan(); c = Clock(); fw = FakeFirmware(c, p['start_ticks'], sag=(2, -20))   # j3 runs 20 ticks past its goal (load helps)
        mv = M.Mover(M.Bus(None, fw, clock=c), p, OFF, clock=c, sleep=c.sleep); mv.preflight(); mv.set_profiles()
        target = list(mv.planned); target[2] -= 40
        with self.assertRaisesRegex(M.Fault, 'overshoot'):
            mv.move(target, 2, 0, seg_end=target[2])            # last waypoint of the j3 run: 20 past the end = off the path
        c2 = Clock(); fw2 = FakeFirmware(c2, p['start_ticks'], sag=(2, -20))
        mv2 = M.Mover(M.Bus(None, fw2, clock=c2), p, OFF, clock=c2, sleep=c2.sleep); mv2.preflight(); mv2.set_profiles()
        mv2.move(target, 2, 0, seg_end=target[2] - 60)          # the run continues 60 more ticks the same way: on the path

    def test_ctrl_c_holds_at_present_no_torque_write(self):
        c = Clock(); p = plan(); fw = FakeFirmware(c, p['start_ticks']); n = [0]
        def sleep(s):
            n[0] += 1; c.sleep(s)
            if n[0] == 40: raise KeyboardInterrupt
        mv = M.Mover(M.Bus(None, fw, clock=c), p, OFF, clock=c, sleep=sleep)
        with self.assertRaisesRegex(M.Fault, 'operator Ctrl\\+C'):
            mv.run()
        held = next(e for e in mv.events if e['kind'] == 'held_at_present')
        self.assertEqual(fw.goal[:4], held['present'])
        self.assertFalse(any(w['addr'] in (199, 149) for w in mv.bus.writes))

    def test_overspeed_time_based_mode_holds_on_first_waypoint(self):
        fw, bus, mv, err = run(time_based=True)
        self.assertIn('speed', str(err))
        p = plan(); self.assertLessEqual(abs(fw.pos[2] - p['start_ticks'][2]), 60)
        self.assertEqual(sum(w['addr'] == 220 for w in bus.writes), 2)

    def test_comm_error_stops_all_writes(self):
        fw, bus, mv, err = run(comm_fail_write=220)
        self.assertIsInstance(err, M.CommFault)
        self.assertEqual(bus.writes[-1]['addr'], 220)
        with self.assertRaises(M.CommFault): bus.write(19, 1, 1)

    def test_bus_allowlist(self):
        bus = M.Bus(None, FakeFirmware(Clock(), plan()['start_ticks']))
        for a, n in ((199, 1), (149, 1), (221, 1), (150, 4), (200, 2)):
            with self.assertRaises(ValueError): bus.write(a, n, 0)


if __name__ == '__main__':
    unittest.main()
