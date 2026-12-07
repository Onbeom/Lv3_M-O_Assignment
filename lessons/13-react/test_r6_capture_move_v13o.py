"""ARM-SMOOTH A v13o (Lv3 re-decision 2026-12-07 after Codex A-R2/A-R3): continuous chain, final goal-present <= 60 on
every joint, end cut on the final goal, fast-arrival monitor; rolling lead 60..240 and the drive-mode probe removed.
Fake OpenCR from test_r6_capture_move. No device, SDK or serial port.
Run from lessons/13-react:  python3 -m unittest test_r6_capture_move_v13o"""
import copy, hashlib, json, math, sys, unittest
from pathlib import Path

V13O = Path(__file__).resolve().parents[2] / 'artifacts/pi_capture_release_v13o'
sys.path.insert(0, str(V13O))
import r6_capture_move as M          # noqa: E402  (the v13o copy)
assert Path(M.__file__).resolve().parent == V13O, M.__file__
import test_r6_capture_move as F     # noqa: E402

UNFOLD_FP = V13O / 'move_plan_unfold_B.json'      # from_present plan (313c2737), the one the user runs
READ6 = [2497, 692, 3545, 2464]


class Fw(F.FakeFirmware):
    """FakeFirmware + battery item, per-joint progress scaling ('slow': (joint, factor)), per-joint time-based servos
    ('tb_joints': joints whose profile is time based = 40x speed), and a record of every applied 220 trigger."""
    def __init__(self, clock, start, **f):
        super().__init__(clock, start, **f)
        self.t[42] = f.get('battery', 1185)
        self.battery_err = f.get('battery_err'); self.samples = []; self.triggers = []

    def step(self):
        before = list(self.pos); t = self.last
        super().step()
        dt = self.c() - t
        s = self.f.get('slow')
        if s:
            j, k = s
            self.pos[j] = before[j] + (self.pos[j] - before[j]) * k
        for j in self.f.get('tb_joints', ()):       # Codex A-R2 counterexample model: only these joints time based
            g = self.goal[j]; d = g - before[j]; rate = self.vel[j] * .229 * 6 * 4096 / 360 * 40
            self.pos[j] = g if abs(d) <= rate * dt else before[j] + math.copysign(rate * dt, d)
        self.samples.append((self.c(), tuple(self.pos[:4])))

    def readTxRx(self, port, ident, a, n):
        self.c.t += self.f.get('latency', 0.)
        if a == 42 and self.battery_err == 'status':
            self.step(); return [], 0, 0x07
        if a == 42 and self.battery_err == 'comm':
            self.step(); return [], -3001, 0
        return super().readTxRx(port, ident, a, n)

    def writeTxRx(self, port, ident, a, n, data):
        self.c.t += self.f.get('latency', 0.)
        if a == 220 and self.conn():
            self.triggers.append(([self.t[x] for x in M.GOAL[:4]], [round(x) for x in self.pos[:4]], list(self.goal[:4])))
        return super().writeTxRx(port, ident, a, n, data)


def rest_inside_runs(fw, mv, min_s=.3, margin=15):
    """Visible stutter: the moving joint rests (>= min_s without moving) strictly inside one of its runs."""
    wps = mv.plan['waypoints']; st = mv.plan['start_ticks']; spans = {}
    for j, a, b in mv.runs():
        s0 = (wps[a - 1] if a else st)[j]; spans.setdefault(j, []).append(sorted((s0, wps[b][j])))
    out = []
    for j, rngs in spans.items():
        t0, v0 = fw.samples[0][0], fw.samples[0][1][j]
        for t, pos in fw.samples[1:] + [(fw.samples[-1][0] + 1e-9, (None,) * 4)]:
            if pos[j] is not None and abs(pos[j] - v0) < .5:
                continue
            if t - t0 >= min_s and any(lo + margin < v0 < hi - margin for lo, hi in rngs):
                out.append((j + 1, round(v0), round(t - t0, 2)))
            t0, v0 = t, pos[j]
    return out


def fp_plan():
    raw = UNFOLD_FP.read_bytes()
    return M.load_plan(UNFOLD_FP, hashlib.sha256(raw).hexdigest(), F.OFF, 'unfold')


def run(profile='12/5', continuous=True, start=READ6, sleep_hook=None, cap=M.GOAL_LEAD_MAX, **faults):
    c = F.Clock(); p = fp_plan(); fw = Fw(c, start, **faults)
    bus = M.Bus(None, fw, clock=c)
    sl = c.sleep if sleep_hook is None else (lambda s: sleep_hook(c, s))
    mv = M.Mover(bus, p, F.OFF, clock=c, sleep=sl, operator_watch=True, profile=profile, continuous=continuous, goal_lead_max=cap)
    err = None
    try:
        mv.run()
    except M.Fault as e:
        err = e
    return fw, bus, mv, err, c() - 100.


def trigger_gaps(fw):
    """max |mailbox goal - present| over ALL FOUR joints at the moment every 220 trigger is applied (Codex 13:18 R1:
    unchanged joints are counted too). Hold commits (goal = a present read just before) are included."""
    return [max(abs(g - p) for g, p in zip(mbox, pos)) for mbox, pos, applied in fw.triggers]


def isolated(start, bias, profile='12/5', **faults):
    """Codex A-R3 setup: a valid mid-path state with a carried bias (e.g. prior load compensation)."""
    c = F.Clock(); fw = Fw(c, start, latency=.026, **faults); b = M.Bus(None, fw, clock=c)
    m = M.Mover(b, fp_plan(), F.OFF, clock=c, sleep=c.sleep, operator_watch=True, profile=profile, continuous=True)
    m.planned = list(start); m.bias = list(bias); m.gripper_goal = 1612; m.folded = [0, 0, 0, 0]; m.profiles_ok = True
    m.plan['expected_current_ma'] = [[100., 540., 540., 540.]] * 2; m._last = None; m.comp_steps = 0
    m.commanded = [a + b_ for a, b_ in zip(start, bias)]; fw.goal[:4] = list(m.commanded)
    fw.vel[:4] = [M.PROFILES[profile][0]] * 4; fw.acc[:4] = [M.PROFILES[profile][1]] * 4
    return c, fw, b, m


class ChainTests(unittest.TestCase):
    def test_happy_chain_12_5_reaches_target_with_cap_on_every_trigger(self):
        fw, bus, mv, err, t = run()
        self.assertIsNone(err, err)
        tgt = mv.plan['target_ticks']
        self.assertEqual(fw.goal[:4], tgt)
        self.assertTrue(all(abs(a - b) <= M.ARRIVE_TOL for a, b in zip(fw.pos[:4], tgt)))
        self.assertEqual(fw.vel[:4], [12] * 4); self.assertEqual(fw.acc[:4], [5] * 4)
        addrs = [w['addr'] for w in bus.writes]
        for forbidden in (149, 199, 221, 305, 329, 42, *range(150, 174)):
            self.assertNotIn(forbidden, addrs)
        for tt, a, v, conn in fw.log:
            if a in (220, 304, 328):
                self.assertTrue(conn, (tt, a))
        self.assertEqual(fw.goal[4], 1612)
        self.assertLessEqual(max(trigger_gaps(fw)), M.GOAL_LEAD_MAX)            # A-R2: every applied commit <= 60
        rolled = [e for e in mv.events if e['kind'] == 'rolled']
        self.assertEqual(len(rolled), len(mv.runs()))
        for e in rolled:
            self.assertLessEqual(e['commit_amount_max'], M.GOAL_LEAD_MAX)
            self.assertLessEqual(e['max_lag_ticks'], M.GOAL_LEAD_MAX + M.LAG_ALPHA)
            self.assertLess(e['fast_ratio_max'], M.FAST_ARRIVE_FRAC)
        self.assertFalse(any(e['kind'] == 'drive_mode_probe' for e in mv.events))
        profs = [e for e in mv.events if e['kind'] == 'profiles_ok']
        self.assertEqual(len(profs), 1)                                         # no 8/3 probe switch any more
        done = next(e for e in mv.events if e['kind'] == 'done')
        self.assertEqual(done['profile'], '12/5'); self.assertTrue(done['continuous'])

    def test_effect_26ms_chain_vs_step(self):
        """Lv3: re-report stops inside runs (count, total s) for the chain vs step mode, 26 ms per packet."""
        out = {}
        fw0, _, mv0, err0, t0 = run(profile='8/3', continuous=False, latency=.026)
        self.assertIsNone(err0, err0)
        r0 = rest_inside_runs(fw0, mv0); out['step 8/3'] = (round(t0, 1), len(r0), round(sum(x[2] for x in r0), 1))
        for prof in ('8/3', '12/5'):
            fw, bus, mv, err, t = run(profile=prof, latency=.026)
            self.assertIsNone(err, (prof, err))
            self.assertLessEqual(max(trigger_gaps(fw)), M.GOAL_LEAD_MAX)
            r = rest_inside_runs(fw, mv)
            r1 = rest_inside_runs(fw, mv, min_s=.1)
            rolled = [e for e in mv.events if e['kind'] == 'rolled']
            out[f'chain {prof}'] = (round(t, 1), len(r), round(sum(x[2] for x in r), 1), len(r1),
                                    sum(e['commits'] for e in rolled),
                                    [min(e['commit_cycle_s'][0] for e in rolled if e['commit_cycle_s']),
                                     max(e['commit_cycle_s'][1] for e in rolled if e['commit_cycle_s'])],
                                    max(e['fast_ratio_max'] for e in rolled))
            self.assertLess(t, t0)
        print('\nA-R2 (a) effect, 26 ms/packet: name -> (s, rests>=.3s inside runs, their total s'
              ' [, rests>=.1s, commits, commit cycle s, max fast ratio])')
        for k, v in out.items():
            print(f'  {k}: {v}')

    def test_mid_run_stop_holds_at_present(self):
        fw, bus, mv, err, _ = run(wall=(2, 3300, -1), latency=.026)
        self.assertIsNotNone(err); self.assertIn('no progress', str(err))
        held = next(e for e in mv.events if e['kind'] == 'held_at_present')
        self.assertEqual(fw.goal[:4], held['present'])

    def test_lag_accumulation_and_slow_hold(self):
        """Chain sensitivity (reported to Lv3), adopted profile 8/3 (Lv3 0-EK): at 26 ms/packet one commit of
        cap - margin per ~.9 s caps throughput, so a servo at >= 40 % of 8/3 keeps pace and is NOT flagged; <= 25 % is
        held. At 0 ms <= 40 % held (60 % too in this model). 12/5 is no longer allowed by the receipt."""
        for lat, k in ((.026, .15), (.026, .25), (0., .4), (0., .6)):
            for j in (2, 1):
                fw, bus, mv, err, _ = run(profile='8/3', slow=(j, k), latency=lat)
                self.assertIsNotNone(err, (lat, j, k))
                self.assertIn('lag accumulating', str(err))
                self.assertEqual(fw.goal[:4], next(e for e in mv.events if e['kind'] == 'held_at_present')['present'])
        for j in (2, 1):                                   # documented limit: 40 % at 26 ms completes on the path
            fw, bus, mv, err, _ = run(profile='8/3', slow=(j, .4), latency=.026)
            self.assertIsNone(err, err)
            self.assertLessEqual(max(trigger_gaps(fw)), M.GOAL_LEAD_MAX)

    def test_slight_slowness_is_tolerated(self):
        fw, bus, mv, err, _ = run(slow=(2, .85))
        self.assertIsNone(err, err)

    def test_slip_back_holds(self):
        fw, bus, mv, err, _ = run(slow=(1, -.5))
        self.assertIsNotNone(err)
        self.assertTrue(any(k in str(err) for k in ('lag', 'no progress', 'cap')), err)

    def test_sag_and_gravity_use_reviewed_compensation(self):
        fw, bus, mv, err, _ = run(sag=(2, 25))
        self.assertIsNone(err, err)
        self.assertTrue(any(e['kind'] == 'compensation' for e in mv.events))

        def grav(j, pos):
            return -450. if j == 2 else 0.
        for kw in (dict(), dict(stiction=(2, 850))):
            fw, bus, mv, err, t = run(gravity=grav, latency=.026, **kw)
            self.assertIsNone(err, (kw, err))
            self.assertTrue(all(abs(a - b) <= M.ARRIVE_TOL for a, b in zip(fw.pos[:4], mv.plan['target_ticks'])))
            self.assertLessEqual(max(trigger_gaps(fw)), M.GOAL_LEAD_MAX)
            self.assertLessEqual(max(abs(b) for b in mv.bias), M.OPERATOR_COMP_MAX)
            comp = rest_inside_runs(fw, mv)
            print(f'\ngravity{" + stiction" if kw else ""}: {t:.1f} s, compensation steps {mv.comp_steps}, '
                  f'rests>=.3s inside runs {len(comp)} totalling {sum(r[2] for r in comp):.1f} s')

    def test_a_r2_time_based_all_joints_holds_within_one_commit(self):
        for lat in (0., .026):
            fw, bus, mv, err, _ = run(time_based=True, latency=lat)
            self.assertIsNotNone(err, lat)
            self.assertTrue('fast arrival' in str(err) or 'speed' in str(err), err)
            moved = max(abs(x[1][2] - READ6[2]) for x in fw.samples)
            self.assertLessEqual(moved, M.GOAL_LEAD_MAX + M.OVERSHOOT_TOL, lat)
            print(f'\ntime-based all, latency {lat}: held after max {moved:.0f} ticks ({str(err)[:80]})')

    def test_a_r2_codex_counterexample_only_joint1_time_based(self):
        """Codex: j1 alone time based (40x). v13n let it run with lead 240 at ~7,500 tick/s. Now every j1 commit is
        <= 60 ticks and the first j1 commit trips the fast-arrival hold (or overspeed)."""
        for lat in (0., .026):
            fw, bus, mv, err, _ = run(latency=lat, tb_joints=(0,))
            self.assertIsNotNone(err, lat)
            self.assertTrue('joint1' in str(err) and ('fast arrival' in str(err) or 'speed' in str(err)), err)
            j1_start = next(e for e in mv.events if e['kind'] == 'preflight_ok')['present'][0]
            jumps = [abs(mbox[0] - pos[0]) for mbox, pos, ap in fw.triggers if mbox[0] != ap[0]]
            self.assertLessEqual(max(jumps), M.GOAL_LEAD_MAX)
            moved = max(abs(x[1][0] - j1_start) for x in fw.samples)
            self.assertLessEqual(moved, M.GOAL_LEAD_MAX + M.OVERSHOOT_TOL)
            fa = [e for e in mv.events if e['kind'] == 'fast_arrival']
            if fa:
                self.assertIs(fa[0]['certifies_drive_mode'], False)
            print(f'\nCodex j1-only time based, latency {lat}: held after j1 moved {moved:.0f} ticks, '
                  f'max j1 commit jump {max(jumps)}; {str(err)[:90]}')

    def test_a_r3_carried_bias_never_past_run_end(self):
        """Codex: rolling state with a carried +56 bias, run end 2600, load released -> v13n sent 2656 and passed the
        end by 19. Now: every sent goal <= 2600, no overshoot, then move() at the end."""
        c, fw, b, m = isolated([1500, 1800, 2500, 1800], [56, 0, 0, 0])
        m.roll(0, 2600, 0)
        target = list(m.planned); target[0] = 2600; m.planned[0] = 1500
        m.move(target, 0, 0, 2600)
        sent = [mbox[0] for mbox, pos, ap in fw.triggers]
        self.assertLessEqual(max(sent), 2600)
        self.assertLessEqual(max(x[1][0] for x in fw.samples), 2600)
        self.assertEqual(fw.goal[0], 2600)
        reset = next(e for e in m.events if e['kind'] == 'moving_joint_bias_reset')
        self.assertEqual(reset['bias'], 56); self.assertTrue(reset['points_past_end'])
        self.assertLessEqual(max(trigger_gaps(fw)), M.GOAL_LEAD_MAX)
        print(f'\nA-R3 carried +56: max sent goal {max(sent)} (end 2600), max position {max(x[1][0] for x in fw.samples):.0f}')

    def test_a_r3_with_load_then_release(self):
        """Sag under load at the end is compensated (goal may pass the end only via move()'s 4-tick steps with the sag
        signature); a load release right after shows as overshoot -> hold within OVERSHOOT_TOL + one packet."""
        state = dict(release=False)

        def grav(j, pos):
            return 0. if state['release'] or j != 0 else 450.     # sign: the arm rests 28 ticks SHORT of the goal
        c, fw, b, m = isolated([1500, 1800, 2500, 1800], [0, 0, 0, 0], gravity=grav, gravity_always=True)
        fw.pos[0] = 1472.                                                        # resting at its sag point (goal 1500)
        m.roll(0, 2600, 0)
        self.assertTrue(all(mb[0] <= 2600 for mb, _, _ in fw.triggers))         # chain: never past the end
        target = list(m.planned); target[0] = 2600; m.planned[0] = 1500
        m.move(target, 0, 0, 2600)
        self.assertGreater(m.bias[0], 0)                                         # compensation regrew the bias
        state['release'] = True
        with self.assertRaises(M.Fault) as cm:
            for _ in range(40):
                m.watch(0, None, 16.5); m.settle(0, None, 16.5, False, travel=1100, end=2600)
        self.assertIn('overshoot', str(cm.exception))
        print(f'\nload release after compensation (bias {m.bias[0]}): held at {fw.goal[0]}, max pos {max(x[1][0] for x in fw.samples):.0f}')

    def test_cap_checked_on_final_vector_before_trigger(self):
        # unchanged joint with goal-present 70 (under-compensated sag) -> no trigger, hold
        c, fw, b, m = isolated([1500, 1800, 2500, 1800], [0, 0, 0, 0])
        fw.pos[2] = 2430.; fw.f['blocked'] = True
        before = len(fw.triggers)
        with self.assertRaises(M.Fault) as cm:
            m.roll(0, 2600, 0)
        self.assertIn('unchanged joints', str(cm.exception))
        self.assertEqual([t[0] for t in fw.triggers[before:]], [[round(x) for x in fw.pos[:4]]])   # only the hold
        # changed joint asked for 70 ticks ahead -> refused right before the trigger
        c, fw, b, m = isolated([1500, 1800, 2500, 1800], [0, 0, 0, 0])
        with self.assertRaises(M.Fault) as cm:
            m.commit([1570, 1800, 2500, 1800])
        self.assertIn('right before the trigger', str(cm.exception))
        self.assertNotIn(1570, [t[0][0] for t in fw.triggers])
        self.assertEqual(fw.goal[0], 1500)
        # compensation commit is capped too (sag 58 + 4 = 62)
        c, fw, b, m = isolated([1500, 1800, 2500, 1800], [0, 0, 0, 0])
        m.bias[0] = 4; fw.pos[0] = 1442.; fw.f['blocked'] = True
        with self.assertRaises(M.Fault) as cm:
            m.commit(m.goal_vector())
        self.assertIn('cap', str(cm.exception))

    def test_a_c1_travel_after_hold_detection(self):
        n = dict(k=0)

        def ctrl_c(c, s):
            n['k'] += 1
            if n['k'] == 15:
                raise KeyboardInterrupt
            c.sleep(s)
        cases = dict(ctrl_c=dict(sleep_hook=ctrl_c), lag=dict(slow=(1, .25), profile='8/3'), current=dict(excess=(1, 1150, 1250, 950)))
        out = {}
        for name, kw in cases.items():
            n['k'] = 0
            fw, bus, mv, err, _ = run(latency=.026, **kw)
            self.assertIsNotNone(err, name)
            held = next(e for e in mv.events if e['kind'] == 'held_at_present')
            td = held['t_detect']
            at = min(fw.samples, key=lambda x: abs(x[0] - td))[1]
            moving = max(range(4), key=lambda k: max(abs(x[1][k] - at[k]) for x in fw.samples if x[0] >= td))
            after = [x[1][moving] for x in fw.samples if x[0] >= td]
            travel = max(abs(v - at[moving]) for v in after)
            out[name] = (moving + 1, round(travel), str(err)[:40])
            self.assertLessEqual(travel, M.GOAL_LEAD_MAX + M.OVERSHOOT_TOL, name)
        print('\nA-C1 26 ms (chain): case -> (joint, max travel after hold decision, reason):', out)

    def test_ctrl_c_mid_chain_holds(self):
        n = dict(k=0)

        def hook(c, s):
            n['k'] += 1
            if n['k'] == 15:
                raise KeyboardInterrupt
            c.sleep(s)
        fw, bus, mv, err, _ = run(sleep_hook=hook)
        self.assertIsNotNone(err); self.assertIn('Ctrl+C', str(err))
        self.assertEqual(fw.goal[:4], next(e for e in mv.events if e['kind'] == 'held_at_present')['present'])

    def test_battery_record_never_gates(self):
        fw, bus, mv, err, _ = run(battery_err='status')
        self.assertIsNone(err, err)
        fw, bus, mv, err, _ = run(battery_err='comm')
        self.assertIsInstance(err, M.CommFault)

    def test_comm_fault_report_separates_unverified_goal(self):
        """Codex: after a CommFault the report must not claim 'holding the last verified goal'."""
        class Sdk:
            def __init__(s, fw): s.fw = fw
            def PortHandler(s, dev): return Port()
            def PacketHandler(s, v): return s.fw

        class Port:
            def setBaudRate(s, b): return True
            def closePort(s): pass
        c = F.Clock(); fw = Fw(c, READ6, comm_fail_read=M.GOAL[0])
        orig = fw.readTxRx; cnt = dict(n=0)

        def rd(port, ident, a, n):         # first goal read-backs (preflight, profile) work; a later one fails
            if a == M.GOAL[0]:
                cnt['n'] += 1
                if cnt['n'] < 3:
                    fw.f['comm_fail_read'] = None; r = orig(port, ident, a, n); fw.f['comm_fail_read'] = M.GOAL[0]; return r
            return orig(port, ident, a, n)
        fw.readTxRx = rd
        r = M.execute(Sdk(fw), '/dev/x', fp_plan(), F.OFF, lambda d: False, lambda p, on: None, 900, log=lambda s: None,
                      operator_watch=True, profile='12/5', continuous=True)
        self.assertTrue(r['comm_uncertain'], r.get('error'))
        self.assertIsNotNone(r['unverified_goal'])
        self.assertNotEqual(r['unverified_goal'], r['last_verified_goal'])
        self.assertNotIn('holding the last verified goal', r['note'])

    def test_profile_and_mode_gates(self):
        p = fp_plan(); c = F.Clock(); bus = M.Bus(None, Fw(c, READ6), clock=c)
        with self.assertRaises(ValueError):
            M.Mover(bus, copy.deepcopy(p), F.OFF, operator_watch=True, profile='16/6')
        with self.assertRaises(ValueError):
            M.Mover(bus, copy.deepcopy(p), F.OFF, operator_watch=False, continuous=True)
        for bad in (61, 240, 19, 60.0):
            with self.assertRaises(ValueError):
                M.Mover(bus, copy.deepcopy(p), F.OFF, operator_watch=True, continuous=True, goal_lead_max=bad)
        fold = F.plan(F.FOLD_PATH)
        with self.assertRaises(ValueError):
            M.Mover(bus, fold, F.OFF, operator_watch=True, continuous=True)
        sha = hashlib.sha256(UNFOLD_FP.read_bytes()).hexdigest()
        base = dict(capture_move=dict(plan_sha256=dict(unfold=sha, fold='x'), max_current_limit_ma=900,
                                      budget_per_boot=dict(unfold=9, fold=9), profile=dict(vel=8, acc=3)))
        M.receipt_gate(base, 'unfold', sha, 900)
        with self.assertRaisesRegex(ValueError, 'continuous_chain'):
            M.receipt_gate(base, 'unfold', sha, 900, '8/3', True)
        new = copy.deepcopy(base); cm = new['capture_move']; del cm['profile']
        cm.update(profiles_allowed=[dict(vel=8, acc=3), dict(vel=12, acc=5)])
        old = copy.deepcopy(new); old['capture_move'].update(continuous=True, drive_mode_probe=True, lead_max_ticks=240)
        with self.assertRaisesRegex(ValueError, 'withdrawn'):                   # the suspended v13n receipt shape
            M.receipt_gate(old, 'unfold', sha, 900, '12/5', True)
        cm.update(continuous_chain=True)
        with self.assertRaisesRegex(ValueError, 'goal_lead_max_ticks'):
            M.receipt_gate(new, 'unfold', sha, 900, '12/5', True)
        cm.update(goal_lead_max_ticks=240)
        with self.assertRaisesRegex(ValueError, 'goal_lead_max_ticks'):
            M.receipt_gate(new, 'unfold', sha, 900, '12/5', True)
        cm.update(goal_lead_max_ticks=60)
        self.assertEqual(M.receipt_gate(new, 'unfold', sha, 900, '12/5', True)['goal_lead_max_ticks'], 60)
        with self.assertRaisesRegex(ValueError, 'unfold only'):
            M.receipt_gate(new, 'fold', 'x', 900, '12/5')


class AdoptedProfile83(unittest.TestCase):
    """Lv3 0-EK: v13o chain uses 8/3 only (12/5 removed from the receipt). Safety checks rerun at 8/3, and the
    actual receipt draft of the release folder accepts 8/3 and refuses 12/5."""

    def test_chain_8_3_happy_and_cap(self):
        fw, bus, mv, err, t = run(profile='8/3', latency=.026)
        self.assertIsNone(err, err)
        self.assertLessEqual(max(trigger_gaps(fw)), M.GOAL_LEAD_MAX)
        self.assertTrue(all(abs(a - b) <= M.ARRIVE_TOL for a, b in zip(fw.pos[:4], mv.plan['target_ticks'])))

    def test_time_based_8_3_holds_within_one_commit(self):
        for lat in (0., .026):
            for tb in (dict(time_based=True), dict(tb_joints=(0,))):
                fw, bus, mv, err, _ = run(profile='8/3', latency=lat, **tb)
                self.assertIsNotNone(err, (lat, tb))
                self.assertIn('fast arrival', str(err))
                j = 0 if 'tb_joints' in tb else 2
                moved = max(abs(x[1][j] - READ6[j]) for x in fw.samples)
                self.assertLessEqual(moved, M.GOAL_LEAD_MAX + M.OVERSHOOT_TOL, (lat, tb))

    def test_lag_sensitivity_8_3(self):
        """Same limit as 12/5 (reported): at 26 ms a servo at >= 40 % of 8/3 is NOT flagged; <= 25 % is held."""
        for lat, k in ((.026, .15), (.026, .25), (0., .4), (0., .6)):
            for j in (2, 1):
                fw, bus, mv, err, _ = run(profile='8/3', slow=(j, k), latency=lat)
                self.assertIsNotNone(err, (lat, j, k)); self.assertIn('lag accumulating', str(err))
        fw, bus, mv, err, _ = run(profile='8/3', slow=(2, .4), latency=.026)
        self.assertIsNone(err, err)

    def test_release_receipt_draft_is_8_3_only(self):
        rel = Path(M.__file__).resolve().parent
        d = json.loads((rel / 'operation_approval.draft.json').read_text()); cm = d['capture_move']
        self.assertEqual(cm['profiles_allowed'], [dict(vel=8, acc=3)])
        self.assertIs(cm['continuous_chain'], True); self.assertEqual(cm['goal_lead_max_ticks'], 60)
        for k in ('continuous', 'drive_mode_probe', 'lead_max_ticks'):
            self.assertNotIn(k, cm)
        un = cm['plan_sha256']['unfold']
        self.assertEqual(M.receipt_gate(d, 'unfold', un, 900, '8/3', True)['goal_lead_max_ticks'], 60)
        M.receipt_gate(d, 'fold', cm['plan_sha256']['fold'], 900, '8/3', False)
        for kind in ('unfold', 'fold'):
            with self.assertRaisesRegex(ValueError, 'does not allow profile 12/5'):
                M.receipt_gate(d, kind, cm['plan_sha256'][kind], 900, '12/5', kind == 'unfold')
        w = (rel / 'unfold_v13o.sh').read_text()
        self.assertIn('PROFILE="${1:-8/3}"', w); self.assertNotIn('8/3|12/5', w)


class CapAtApplication(unittest.TestCase):
    """Codex 13:18 R1 / Lv3 0-EM R1-a..c: the cap is checked on reads taken inside the heartbeat window with a v_sag
    margin; the margin assumption is enforced by the v_sag monitor and by the post-trigger age check."""

    def test_codex_cap_race_unchanged_joint_extra_sag(self):
        c, fw, b, m = isolated([1445, 1800, 2500, 1800], [55, 0, 0, 0], profile='8/3', sag=(0, -55), sag_always=True)
        m.trace = [(c(), list(fw.pos[:4]), [300] * 4)]
        orig = fw.writeTxRx; st = dict(done=False)

        def write(*a):
            if a[2] == M.GOAL[0] and not st['done']:
                fw.f['sag'] = (0, -65); st['done'] = True
            return orig(*a)
        fw.writeTxRx = write
        target = list(m.commanded); target[1] += 20
        with self.assertRaisesRegex(M.Fault, 'margin over the 60-tick cap'):
            m.commit(target, chain_joint=1)
        self.assertFalse(any(mb[1] == target[1] for mb, _, _ in fw.triggers))  # the +20 goal was never triggered
        self.assertTrue(all(max(abs(g - p) for g, p in zip(mb, pos)) <= M.GOAL_LEAD_MAX for mb, pos, _ in fw.triggers))

    def test_codex_cap_race_changed_joint_sag_during_trigger(self):
        c, fw, b, m = isolated([1500, 1800, 2500, 1800], [0, 0, 0, 0], profile='8/3')
        target = list(m.commanded); target[0] += 60                     # a full 60 step is refused (margin > 0)
        with self.assertRaisesRegex(M.Fault, 'margin over the 60-tick cap'):
            m.commit(target, chain_joint=0)
        c, fw, b, m = isolated([1500, 1800, 2500, 1800], [0, 0, 0, 0], profile='8/3')
        orig = fw.writeTxRx; applied = []

        def write(*a):
            if a[2] == 220:
                fw.f.update(sag=(0, -10), sag_always=True)
            out = orig(*a)
            if a[2] == 220:
                applied.append(abs(fw.goal[0] - fw.pos[0]))
            return out
        fw.writeTxRx = write
        target = list(m.commanded); target[0] += 60 - 8                 # cap - margin step as the chain sends it
        try:
            m.commit(target, chain_joint=0)
        except M.Fault:
            pass
        self.assertLessEqual(max(applied), M.GOAL_LEAD_MAX)             # 10-tick sag stays inside the margin+room

    def test_trigger_slower_than_margin_holds(self):
        c, fw, b, m = isolated([1500, 1800, 2500, 1800], [0, 0, 0, 0], profile='8/3')
        orig = fw.writeTxRx

        def slow220(*a):
            if a[2] == 220:
                c.sleep(.1)                                             # 220 write .1 s late (> TRIGGER_EST_S), still in window
            return orig(*a)
        fw.writeTxRx = slow220
        target = list(m.commanded); target[0] += 54                     # passes the in-window check (54 + 6 = 60)
        with self.assertRaisesRegex(M.Fault, 'later than the margin'):
            m.commit(target, chain_joint=0)

    def test_vsag_monitor_holds_on_unchanged_joint_drift(self):
        """R1-b: a joint whose goal is not changing that moves > V_SAG_TPS (here 10 ticks in .25 s across its plan point,
        still inside the 6-tick stationary tolerance) -> hold. Continuous mode only."""
        c, fw, b, m = isolated([1500, 1800, 2500, 1800], [0, 0, 0, 0], profile='8/3')
        seq = iter([[1500, 1795, 2500, 1800], [1500, 1805, 2500, 1800], [1500, 1805, 2500, 1800]])
        m.present = lambda: next(seq) + [1612]                             # the fake servo would pull back to its goal
        m.watch(0, None, 16.5); c.t += .25
        with self.assertRaisesRegex(M.Fault, 'v_sag'):
            m.watch(0, None, 16.5)

    def test_vsag_monitor_tolerates_slow_drift(self):
        c, fw, b, m = isolated([1500, 1800, 2500, 1800], [0, 0, 0, 0], profile='8/3')
        seq = iter([[1500, 1798, 2500, 1800], [1500, 1802, 2500, 1800]])
        m.present = lambda: next(seq) + [1612]
        m.watch(0, None, 16.5); c.t += .5
        m.watch(0, None, 16.5)                                              # (4-2)/.5 = 4 tick/s < 20
        self.assertNotIn('held_at_present', [e['kind'] for e in m.events])

    def test_vsag_monitor_off_in_step_mode(self):
        c, fw, b, m = isolated([1500, 1800, 2500, 1800], [0, 0, 0, 0], profile='8/3')
        m.continuous = False
        seq = iter([[1500, 1795, 2500, 1800], [1500, 1805, 2500, 1800]])
        m.present = lambda: next(seq) + [1612]
        m.watch(0, None, 16.5); c.t += .25
        m.watch(0, None, 16.5)                                              # v13m behaviour unchanged


class StopReportWording(unittest.TestCase):
    """Codex 13:18 R3: a clean-comm read-back failure after a 220 trigger is NOT a verified hold."""

    def _execute(self, after220):
        from unittest.mock import patch
        c = F.Clock(); fw = Fw(c, READ6, latency=.026); orig = fw.writeTxRx

        def hook(*a):
            out = orig(*a)
            if a[2] == 220:
                after220(fw)
            return out
        fw.writeTxRx = hook

        class Port:
            def setBaudRate(self, *a): return True
            def closePort(self): pass

        class SDK:
            PortHandler = staticmethod(lambda d: Port())
            PacketHandler = staticmethod(lambda p: fw)
        B, Mo = M.Bus, M.Mover
        with patch.object(M, 'Bus', lambda *a, **k: B(*a, **k, clock=c)), \
                patch.object(M, 'Mover', lambda *a, **k: Mo(*a, **k, clock=c, sleep=c.sleep)):
            return M.execute(SDK, 'fake', fp_plan(), F.OFF, lambda d: [], lambda *a: None, 900, log=lambda s: None,
                             operator_watch=True, continuous=True, profile='8/3'), fw

    def test_codex_unverified_report(self):
        out, fw = self._execute(lambda fw: fw.f.__setitem__('stale_goal_read', True))
        self.assertEqual(out['status'], 'stopped'); self.assertFalse(out['comm_uncertain'])
        self.assertIsNotNone(out['unverified_goal']); self.assertFalse(out['verified_hold'])
        self.assertTrue(out['motion_unconfirmed']); self.assertIn('NOT confirmed', out['note'])
        self.assertNotIn('verified hold goal', out['note'])

    def test_verified_hold_report(self):
        out, fw = self._execute(lambda fw: None)
        self.assertEqual(out['status'], 'capture_pose_reached')
        self.assertFalse(out['motion_unconfirmed'])


if __name__ == '__main__':
    unittest.main()
