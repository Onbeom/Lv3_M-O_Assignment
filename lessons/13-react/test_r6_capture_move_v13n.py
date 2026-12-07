"""ARM-SMOOTH A (Lv3 2026-12-07): v13n r6_capture_move rolling goal (A1) + profile 12/5 and records (A2).
Fake OpenCR from test_r6_capture_move (firmware semantics of FW_GOAL_SYNC_AUDIT). No device, SDK or serial port.
Run from lessons/13-react:  python3 -m unittest test_r6_capture_move_v13n"""
import copy, hashlib, sys, unittest
from pathlib import Path

V13N = Path(__file__).resolve().parents[2] / 'artifacts/pi_capture_release_v13n'
sys.path.insert(0, str(V13N))
import r6_capture_move as M          # noqa: E402  (the v13n copy)
assert Path(M.__file__).resolve().parent == V13N, M.__file__
import test_r6_capture_move as F     # noqa: E402  (FakeFirmware/Clock/plan; uses the same module object)

UNFOLD_FP = V13N / 'move_plan_unfold_B.json'      # from_present plan (313c2737), the one the user runs
READ6 = [2497, 692, 3545, 2464]                   # real folded present (0-BU snapshot)


class Fw(F.FakeFirmware):
    """FakeFirmware + battery item and per-joint progress scaling ('slow': (joint, factor, after_tick_progress))."""
    def __init__(self, clock, start, **f):
        super().__init__(clock, start, **f)
        self.t[42] = f.get('battery', 1185)
        self.battery_err = f.get('battery_err'); self.samples = []

    def step(self):
        before = list(self.pos)
        super().step()
        self.samples.append((self.c(), tuple(self.pos[:4])))
        s = self.f.get('slow')
        if s:
            j, k = s
            self.pos[j] = before[j] + (self.pos[j] - before[j]) * k

    def readTxRx(self, port, ident, a, n):
        self.c.t += self.f.get('latency', 0.)        # real OpenCR: about one firmware loop (~26 ms) per packet
        if a == 42 and self.battery_err == 'status':
            self.step(); return [], 0, 0x07          # clean status error (item absent)
        if a == 42 and self.battery_err == 'comm':
            self.step(); return [], -3001, 0
        return super().readTxRx(port, ident, a, n)

    def writeTxRx(self, port, ident, a, n, data):
        self.c.t += self.f.get('latency', 0.)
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


def run(profile='12/5', continuous=True, start=READ6, sleep_hook=None, lead_max=M.ROLL_MAX_LEAD, **faults):
    c = F.Clock(); p = fp_plan(); fw = Fw(c, start, **faults)
    bus = M.Bus(None, fw, clock=c)
    sl = c.sleep if sleep_hook is None else (lambda s: sleep_hook(c, s))
    mv = M.Mover(bus, p, F.OFF, clock=c, sleep=sl, operator_watch=True, profile=profile, continuous=continuous, lead_max=lead_max)
    err = None
    try:
        mv.run()
    except M.Fault as e:
        err = e
    return fw, bus, mv, err, c() - 100.




class RollingTests(unittest.TestCase):
    def test_happy_rolling_12_5_reaches_target_faster_and_bounded(self):
        fw, bus, mv, err, t_roll = run()
        self.assertIsNone(err, err)
        tgt = mv.plan['target_ticks']
        self.assertEqual(fw.goal[:4], tgt)
        self.assertTrue(all(abs(a - b) <= M.ARRIVE_TOL for a, b in zip(fw.pos[:4], tgt)))
        self.assertEqual(fw.vel[:4], [12] * 4); self.assertEqual(fw.acc[:4], [5] * 4)
        addrs = [w['addr'] for w in bus.writes]
        for forbidden in (149, 199, 221, 305, 329, 42, *range(150, 174)):
            self.assertNotIn(forbidden, addrs)
        for t, a, v, conn in fw.log:
            if a in (220, 304, 328):
                self.assertTrue(conn, (t, a))
        self.assertEqual(fw.goal[4], 1612)
        # every commit moves one joint, monotonically inside its run, and never leads present by > lead + LAG_ALPHA
        rolled = [e for e in mv.events if e['kind'] == 'rolled']
        segs = [e for e in mv.events if e['kind'] == 'segment']
        self.assertEqual(len(rolled), len(mv.runs())); self.assertEqual(len(segs), len(rolled))
        for e in rolled:
            self.assertLessEqual(e['max_lag_ticks'], e['lead_max'] + M.LAG_ALPHA)
            self.assertLessEqual(e['lead_max'], M.ROLL_MAX_LEAD)
            self.assertGreaterEqual(e['commits'], 1)
        # step mode on the same start for comparison (old per-waypoint settle, 8/3)
        _, _, mv0, err0, t_step = run(profile='8/3', continuous=False)
        self.assertIsNone(err0, err0)
        _, _, mv1, err1, t_roll83 = run(profile='8/3', continuous=True)
        self.assertIsNone(err1, err1)
        self.assertLess(t_roll83, t_step); self.assertLess(t_roll, t_roll83)
        n_wp = len(mv.plan['waypoints'])
        print(f'\nmodel s: step 8/3 {t_step:.1f} | rolling 8/3 {t_roll83:.1f} | rolling 12/5 {t_roll:.1f}; '
              f'waypoints {n_wp} -> runs {len(rolled)}; commits {sum(e["commits"] for e in rolled)}')
        done = next(e for e in mv.events if e['kind'] == 'done')
        self.assertEqual(done['profile'], '12/5'); self.assertTrue(done['continuous'])
        self.assertEqual(done['battery_v'], 11.85); self.assertEqual(len(done['run_max_abs_ma']), 4)
        self.assertTrue(all(isinstance(s['battery_v'], float) and len(s['max_abs_ma']) == 4 for s in segs))

    def test_mid_run_stop_holds_at_present(self):
        # j3 runs DOWN from 3545 toward the 80-deg pre-lift; a wall stops it half way (well before the run end)
        fw, bus, mv, err, _ = run(wall=(2, 3300, -1))
        self.assertIsNotNone(err)
        self.assertIn('no progress', str(err))
        held = next(e for e in mv.events if e['kind'] == 'held_at_present')
        self.assertEqual(fw.goal[:4], held['present'])
        self.assertIn('run_max_abs_ma', held)
        self.assertLessEqual(abs(fw.pos[2] - 3300), 1)

    def test_lag_accumulation_holds(self):
        fw, bus, mv, err, _ = run(slow=(2, .4))       # j3 follows at 40 % of the profile speed, never fully stops
        self.assertIsNotNone(err)
        self.assertIn('lag accumulating', str(err))
        self.assertEqual(fw.goal[:4], next(e for e in mv.events if e['kind'] == 'held_at_present')['present'])

    def test_half_speed_holds_and_mid_long_run_stop(self):
        fw, bus, mv, err, _ = run(slow=(1, .5))       # j2 (longest run, 1194 ticks) at 50 %
        self.assertIsNotNone(err); self.assertIn('lag accumulating', str(err))
        fw, bus, mv, err, _ = run(wall=(1, 1200, 1))  # j2 blocked in the middle of its run
        self.assertIsNotNone(err); self.assertIn('no progress', str(err))
        self.assertEqual(fw.goal[:4], next(e for e in mv.events if e['kind'] == 'held_at_present')['present'])

    def test_bus_latency_26ms_still_rolls(self):
        for prof in ('8/3', '12/5'):
            fw, bus, mv, err, t = run(profile=prof, latency=.026)
            self.assertIsNone(err, (prof, err))
            rolled = [e for e in mv.events if e['kind'] == 'rolled']
            self.assertTrue(all(e['max_lag_ticks'] <= e['lead_max'] + M.LAG_ALPHA <= M.ROLL_MAX_LEAD + M.LAG_ALPHA for e in rolled))
            # no stop inside a run except ONE at the end of the A-R1 drive-mode probe (first run, start + 60 ticks:
            # the probe waits for its 60-tick step, then the chosen profile is written before rolling starts)
            probe = next(e for e in mv.events if e['kind'] == 'drive_mode_probe')
            rests = rest_inside_runs(fw, mv)
            pj = probe['joint']; pend = READ6[pj - 1] + (60 if mv.plan['waypoints'][0][pj - 1] > READ6[pj - 1] else -60)
            self.assertEqual([r for r in rests if not (r[0] == pj and abs(r[1] - pend) <= 3)], [], prof)
            self.assertLessEqual(len(rests), 1, prof)
            fw0, _, mv0, err0, t0 = run(profile='8/3', continuous=False, latency=.026)
            self.assertIsNone(err0, err0)
            r0 = rest_inside_runs(fw0, mv0)
            self.assertGreater(len(r0), 20)          # the metric does see the old per-waypoint stops
            print(f'\n26 ms/packet: step 8/3 {t0:.1f} s, {len(r0)} stops inside runs | rolling {prof} {t:.1f} s, '
                  f'stops {rests} (probe end); commits {sum(e["commits"] for e in rolled)}, '
                  f'lead max {max(e["lead_max"] for e in rolled)}')

    def test_gravity_load_and_stiction_rolling(self):
        """P-only servo with a constant j3 lifting load (-450 mA, K 16 mA/tick = 28 ticks sag) and the real j3
        breakaway (> 850 mA once, 0-BM/0-BR). Rolling reaches B; the sag at each j3 run end goes through the reviewed
        compensation. (A constant load on the stationary j2/j4 would trip the 6-tick drift rule in step mode too.)"""
        def grav(j, pos):
            return -450. if j == 2 else 0.
        for kw in (dict(), dict(stiction=(2, 850))):
            fw, bus, mv, err, t = run(gravity=grav, latency=.026, **kw)   # load acts once the arm leaves the support (first commit)
            self.assertIsNone(err, (kw, err))
            self.assertTrue(all(abs(a - b) <= M.ARRIVE_TOL for a, b in zip(fw.pos[:4], mv.plan['target_ticks'])))
            done = next(e for e in mv.events if e['kind'] == 'done')
            self.assertTrue(all(x <= 900 for x in done['run_max_abs_ma']))
            self.assertLessEqual(max(abs(b) for b in mv.bias), M.OPERATOR_COMP_MAX)
            # rolling itself never stops; rests within the compensation zone (<= 56 + 12 ticks of a run end) are the
            # reviewed 4-tick sag compensation, reported separately (remaining stutter source, unchanged by A1)
            self.assertEqual(rest_inside_runs(fw, mv, margin=M.OPERATOR_COMP_MAX + M.ARRIVE_TOL), [], kw)
            comp = rest_inside_runs(fw, mv)
            print(f'\ngravity{" + stiction" if kw else ""}: {t:.1f} s, compensation steps {mv.comp_steps}, bias {mv.bias}, '
                  f'end-of-run compensation rests {len(comp)} totalling {sum(r[2] for r in comp):.1f} s')

    def test_a_r1_drive_mode_probe(self):
        """Lv3 A-R1: velocity-based -> probe passes (first read right after the trigger far below 70 % of 60), then
        rolling; time-based -> hold inside the first 60-tick step, no rolling commit at all."""
        for lat in (0., .026):
            fw, bus, mv, err, _ = run(latency=lat)
            self.assertIsNone(err, (lat, err))
            ev = next(e for e in mv.events if e['kind'] == 'drive_mode_probe')
            self.assertTrue(ev['velocity_based']); self.assertEqual(ev['step'], 60); self.assertEqual(ev['profile'], '8/3')
            self.assertLess(ev['first_progress'], .7 * 60)
            prof = [e for e in mv.events if e['kind'] == 'profiles_ok']
            self.assertEqual([x['vel'][0] for x in prof], [12, 8, 12])     # chosen -> 8/3 probe -> chosen
            self.assertLess(mv.events.index(ev), next(i for i, e in enumerate(mv.events) if e['kind'] == 'rolled'))
            print(f'\nprobe latency {lat}: first progress {ev["first_progress"]} of 60, samples {ev["samples"][:3]}')
        for lat in (0., .026):
            fw, bus, mv, err, _ = run(time_based=True, latency=lat)
            self.assertIsNotNone(err, lat)
            self.assertTrue('drive mode' in str(err) or 'speed' in str(err), err)
            self.assertFalse(any(e['kind'] == 'rolled' for e in mv.events))
            moved = max(abs(x[1][2] - READ6[2]) for x in fw.samples)
            self.assertLessEqual(moved, 60 + M.OVERSHOOT_TOL, lat)          # never beyond the first 60-tick step
            print(f'time-based latency {lat}: held after max {moved:.0f} ticks ({str(err)[:70]})')

    def test_a_c1_travel_after_hold_detection(self):
        """Lv3 A-C1: with 26 ms/packet, the distance the moving joint travels between the hold decision and the
        goal=present commit taking effect, and that it never leaves its run (rolling goal <= run end)."""
        n = dict(k=0)

        def ctrl_c(c, s):
            n['k'] += 1
            if n['k'] == 15:          # with 26 ms/packet the whole unfold has only ~29 sleeps; 15 = inside a rolling run
                raise KeyboardInterrupt
            c.sleep(s)
        cases = dict(ctrl_c=dict(sleep_hook=ctrl_c), lag=dict(slow=(1, .45)),
                     current=dict(excess=(1, 1150, 1250, 950)))
        out = {}
        for name, kw in cases.items():
            n['k'] = 0
            fw, bus, mv, err, _ = run(latency=.026, **kw)
            self.assertIn({'ctrl_c': 'Ctrl+C', 'lag': 'lag accumulating', 'current': 'current limit'}[name], str(err))
            held = next(e for e in mv.events if e['kind'] == 'held_at_present')
            td = held['t_detect']
            at = min(fw.samples, key=lambda x: abs(x[0] - td))[1]
            moving = max(range(4), key=lambda k: max(abs(x[1][k] - at[k]) for x in fw.samples if x[0] >= td))
            after = [x[1][moving] for x in fw.samples if x[0] >= td]
            travel = max(abs(v - at[moving]) for v in after)
            runs = [r for r in mv.runs() if r[0] == moving]
            wps = mv.plan['waypoints']; st = mv.plan['start_ticks']
            spans = [sorted(((wps[a - 1] if a else st)[moving], wps[b][moving])) for _, a, b in runs]
            inside = all(any(lo - M.OVERSHOOT_TOL <= v <= hi + M.OVERSHOOT_TOL for lo, hi in spans) for v in after)
            self.assertTrue(inside, name)
            out[name] = (moving + 1, round(travel), round(abs(after[-1] - held['present'][moving])))
            self.assertLessEqual(travel, 120, name)
        print('\nA-C1 26 ms: case -> (joint, max travel after hold decision [ticks], final |pos - held present|):', out)

    def test_slight_slowness_is_tolerated(self):
        fw, bus, mv, err, _ = run(slow=(2, .85))
        self.assertIsNone(err, err)

    def test_slip_back_holds_on_lag_bound(self):
        fw, bus, mv, err, _ = run(slow=(1, -.5))      # j2 (not the probed first run) moves AWAY from its goal
        self.assertIsNotNone(err)
        self.assertTrue(any(k in str(err) for k in ('lag', 'no progress')), err)

    def test_sag_at_run_end_uses_reviewed_compensation(self):
        fw, bus, mv, err, _ = run(sag=(2, 25))        # P-servo rests 25 ticks short of every j3 goal
        self.assertIsNone(err, err)
        self.assertTrue(any(e['kind'] == 'compensation' for e in mv.events))
        self.assertTrue(all(abs(a - b) <= M.ARRIVE_TOL for a, b in zip(fw.pos[:4], mv.plan['target_ticks'])))

    def test_time_based_drive_mode_overspeed_holds(self):
        fw, bus, mv, err, _ = run(time_based=True)
        self.assertIsNotNone(err); self.assertIn('speed', str(err))

    def test_ctrl_c_mid_roll_holds(self):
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
        self.assertTrue(all(e['volts'] is None and e['plausible'] is False for e in mv.events if e['kind'] == 'battery'))
        fw, bus, mv, err, _ = run(battery=0)
        self.assertIsNone(err, err)
        self.assertFalse(next(e for e in mv.events if e['kind'] == 'battery')['plausible'])
        fw, bus, mv, err, _ = run(battery_err='comm')   # transport failure is still a CommFault (no further writes)
        self.assertIsInstance(err, M.CommFault)
        self.assertFalse(any(w['addr'] in (19, 220, 304, 328) for w in bus.writes))   # read before profiles/goals

    def test_profile_and_mode_gates(self):
        p = fp_plan(); c = F.Clock(); bus = M.Bus(None, Fw(c, READ6), clock=c)
        with self.assertRaises(ValueError):
            M.Mover(bus, copy.deepcopy(p), F.OFF, operator_watch=True, profile='16/6')
        with self.assertRaises(ValueError):
            M.Mover(bus, copy.deepcopy(p), F.OFF, operator_watch=False, continuous=True)
        fold = F.plan(F.FOLD_PATH)
        with self.assertRaises(ValueError):
            M.Mover(bus, fold, F.OFF, operator_watch=True, profile='12/5')
        with self.assertRaises(ValueError):
            M.Mover(bus, fold, F.OFF, operator_watch=True, continuous=True)
        sha = hashlib.sha256(UNFOLD_FP.read_bytes()).hexdigest()
        base = dict(capture_move=dict(plan_sha256=dict(unfold=sha, fold='x'), max_current_limit_ma=900,
                                      budget_per_boot=dict(unfold=9, fold=9), profile=dict(vel=8, acc=3)))
        M.receipt_gate(base, 'unfold', sha, 900)                         # old receipt: 8/3 step mode still accepted
        with self.assertRaisesRegex(ValueError, 'profile'):
            M.receipt_gate(base, 'unfold', sha, 900, '12/5')
        with self.assertRaisesRegex(ValueError, 'continuous'):
            M.receipt_gate(base, 'unfold', sha, 900, '8/3', True)
        new = copy.deepcopy(base); cm = new['capture_move']; del cm['profile']
        cm.update(profiles_allowed=[dict(vel=8, acc=3), dict(vel=12, acc=5)], continuous=True)
        with self.assertRaisesRegex(ValueError, 'drive_mode_probe'):      # A-R1: continuous needs probe + lead_max
            M.receipt_gate(new, 'unfold', sha, 900, '12/5', True)
        cm.update(drive_mode_probe=True, lead_max_ticks=300)
        with self.assertRaisesRegex(ValueError, 'drive_mode_probe'):
            M.receipt_gate(new, 'unfold', sha, 900, '12/5', True)
        cm.update(lead_max_ticks=60)
        M.receipt_gate(new, 'unfold', sha, 900, '12/5', True)
        with self.assertRaises(ValueError):
            M.Mover(bus, copy.deepcopy(p), F.OFF, operator_watch=True, continuous=True, lead_max=241)
        with self.assertRaisesRegex(ValueError, 'unfold only'):
            M.receipt_gate(new, 'fold', 'x', 900, '12/5')
        with self.assertRaisesRegex(ValueError, 'not in'):
            M.receipt_gate(new, 'unfold', sha, 900, '16/6')

    def test_overspeed_threshold_scales_with_profile(self):
        # 12/5 at nominal speed must not trip the 2x overspeed rule; the expected speed comes from the chosen profile
        fw, bus, mv, err, _ = run()
        self.assertIsNone(err, err)
        self.assertFalse(any('speed' in str(e.get('reason', '')) for e in mv.events))


if __name__ == '__main__':
    unittest.main()
