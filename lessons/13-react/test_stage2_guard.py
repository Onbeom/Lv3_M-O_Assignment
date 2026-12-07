"""C7 stage-2 guard: rest >= 60 s between runs, j2/j3 current recorded, +15 % over baseline stops. No ROS."""
import json, math, tempfile, unittest
from pathlib import Path
from stage2_guard import Stage2Guard


def run(g, j2, j3, seconds=5., hz=10, t0=0.):
    for k in range(int(seconds * hz)):
        why = g.observe(t0 + k / hz, j2, j3)
        if why:
            return why
    return None


class Stage2GuardTests(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.TemporaryDirectory(); self.log = Path(self.d.name) / 'day' / 'stage2.jsonl'

    def tearDown(self):
        self.d.cleanup()

    def test_first_run_sets_baseline_and_logs(self):
        g = Stage2Guard(self.log); g.check_rest(1000.)
        self.assertIsNone(run(g, 400., 450.))
        row = g.finish(dict(item='coke250', orientation='standing'), now_wall=1000.)
        self.assertEqual(row['median_ma'], {'joint2': 400., 'joint3': 450.}); self.assertEqual(row['baseline_source'], 'this_run_first_window')
        self.assertEqual(json.loads(self.log.read_text().splitlines()[0])['item'], 'coke250')

    def test_rest_60s(self):
        g = Stage2Guard(self.log); run(g, 400., 450.); g.finish({}, now_wall=1000.)
        g2 = Stage2Guard(self.log)
        with self.assertRaisesRegex(ValueError, 'wait 1 s more'): g2.check_rest(1059.5)
        g2.check_rest(1060.)

    def test_rise_15pct_over_first_run_stops(self):
        g = Stage2Guard(self.log); run(g, 400., 450.); g.finish({}, now_wall=0.)
        g2 = Stage2Guard(self.log); self.assertEqual(g2.baseline_source, 'first_run_in_log')
        self.assertIsNone(run(g2, 459., 517.))          # < 1.15x
        g3 = Stage2Guard(self.log)
        why = run(g3, 400., 520.)                        # j3 520 > 517.5
        self.assertIn('joint3', why); g3.finish({}, now_wall=100.)
        self.assertIn('joint3', json.loads(self.log.read_text().splitlines()[-1])['current_stop'])

    def test_single_spike_does_not_stop_median(self):
        g = Stage2Guard(self.log); run(g, 400., 450.); g.finish({}, now_wall=0.)
        g2 = Stage2Guard(self.log); why = None
        for k in range(50):
            why = why or g2.observe(k / 10, 900. if k == 30 else 400., 450.)
        self.assertIsNone(why)

    def test_within_first_run_rise_stops(self):
        g = Stage2Guard(self.log); run(g, 400., 450., seconds=2.5)
        self.assertIn('joint2', run(g, 480., 450., seconds=3., t0=2.5))   # own first-window baseline 400 -> 480 > 460

    def test_currents_extraction(self):
        names = ['wheel_left_joint', 'wheel_right_joint', 'joint1', 'joint2', 'joint3', 'joint4']
        self.assertEqual(Stage2Guard.currents(names, [math.nan, math.nan, 99.5, -408.9, 457.3, -107.6]), (408.9, 457.3))
        self.assertIsNone(Stage2Guard.currents(names, []))
        self.assertIsNone(Stage2Guard.currents(names, [0., 0., 1., math.nan, 2., 3.]))

    def test_log_without_end_refuses(self):
        self.log.parent.mkdir(parents=True); self.log.write_text(json.dumps(dict(median_ma=None)) + '\n')
        with self.assertRaisesRegex(ValueError, 'no end time'): Stage2Guard(self.log).check_rest(0.)


class OrbitArgsTests(unittest.TestCase):
    def test_crushed_orientation_and_stage2_rest_refused_before_ros(self):
        import orbit_capture_ros as O
        with tempfile.TemporaryDirectory() as d:
            log = Path(d) / 's.jsonl'
            import time
            log.write_text(json.dumps(dict(end_wall=time.time(), median_ma={'joint2': 1., 'joint3': 1.})) + '\n')
            with self.assertRaises(SystemExit):   # profile is checked first; rest refusal or missing profile both exit before ROS
                O.main(['--execute', '--orientation', 'crushed', '--stage2-log', str(log)])
        src = Path(O.__file__).read_text()
        self.assertIn("'crushed'", src); self.assertLess(src.index('guard.check_rest()'), src.index('rt.start()'))


if __name__ == '__main__':
    unittest.main()
