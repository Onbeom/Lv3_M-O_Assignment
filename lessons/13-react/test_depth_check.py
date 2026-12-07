"""Depth-check pause (user 12-04): |depth - start depth| > .05 m stops the base, shows the camera frame, asks Y/n.
Y continues the SAME lap (progress carried over, new start depth); n ends the run."""
import math, tempfile, unittest
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np
import orbit_capture_model as OM
import orbit_capture_ros as O


class ModelTests(unittest.TestCase):
    def test_resume_progress_validation(self):
        rig = NS(limits=[(-3, 3)] * 4, body_radius=.265)
        o = OM.Orbit(rig, calibration_verified=True, resume_progress=1.0)
        self.assertTrue(o.resumed); self.assertEqual(o.progress, 1.0); self.assertEqual(o.depth_check_m, .05)
        for bad in (-0.1, 7.0, float('nan')):
            with self.assertRaises(ValueError): OM.Orbit(rig, calibration_verified=True, resume_progress=bad)

    def test_pause_rule_in_source(self):
        src = Path(OM.__file__).read_text()
        self.assertIn("if abs(depth_error)>self.depth_check_m:return self.stop('depth_check_pause')", src)
        self.assertLess(src.index("return self.stop('depth_check_pause')"), src.index("self.finished=True"))


class PromptTests(unittest.TestCase):
    def run_prompt(self, answer):
        with tempfile.TemporaryDirectory() as d:
            writer = NS(path=Path(d)); opened = []; stats = {}
            color = NS(encoding='rgb8', height=4, width=4, step=12, data=bytes(48), is_bigendian=0)
            ctrl = NS(depth0=.41, depth_check_m=.05, progress=math.radians(120))
            def ask(msg):
                if isinstance(answer, BaseException): raise answer
                return answer
            r = O.depth_check_prompt(writer, (color, None, {}), ctrl, 0, stats, ask=ask, opener=opened.append)
            return r, stats, opened, (Path(d) / 'depth_check_00.png').exists()

    def test_yes_default_and_no(self):
        for ans, want in (('', 'y'), ('Y', 'y'), ('yes', 'y'), ('n', 'n'), ('x', 'n'), (EOFError(), 'n')):
            r, stats, opened, img = self.run_prompt(ans)
            self.assertEqual(r, want, ans); self.assertEqual(stats['depth_checks'][0]['answer'], want)
            self.assertTrue(img); self.assertEqual(len(opened), 1)


    def test_d2_timeout_means_no(self):
        import threading
        block = threading.Event()
        t = [0.]
        r, why = O.timed_answer('?', 120., lambda: None, ask=lambda m: block.wait(5) and 'y',
                                clock=lambda: t[0], sleep=lambda d: t.__setitem__(0, t[0] + d))
        block.set(); self.assertIsNone(r); self.assertTrue(why.startswith('prompt_timeout_120'))

    def test_d2_guard_runs_while_waiting(self):
        import threading
        block = threading.Event(); calls = []
        def poll():
            calls.append(1); return 'arm current joint3 600 mA > 115% of baseline 450 mA (C7)' if len(calls) >= 3 else None
        t = [0.]
        r, why = O.timed_answer('?', 120., poll, ask=lambda m: block.wait(5) and 'y', clock=lambda: t[0], sleep=lambda d: t.__setitem__(0, t[0] + d))
        block.set(); self.assertIsNone(r); self.assertIn('joint3', why); self.assertEqual(len(calls), 3)

    def test_d2_prompt_records_timeout_as_no(self):
        with tempfile.TemporaryDirectory() as d:
            import threading
            block = threading.Event(); stats = {}; t = [0.]
            color = NS(encoding='rgb8', height=4, width=4, step=12, data=bytes(48), is_bigendian=0)
            ctrl = NS(depth0=.41, depth_check_m=.05, progress=1.)
            r = O.depth_check_prompt(NS(path=Path(d)), (color, None, {}), ctrl, 0, stats, ask=lambda m: block.wait(5) and 'y',
                                     opener=lambda f: None, clock=lambda: t[0], sleep=lambda x: t.__setitem__(0, t[0] + x))
            block.set(); self.assertEqual(r, 'n'); self.assertTrue(stats['depth_checks'][0]['prompt_result'].startswith('prompt_timeout'))


    def test_a_no_second_prompt_after_no(self):
        # L3-16 (a): after a timeout the input thread may still hold stdin, so a 'n' must end the run: the prompt is
        # called in exactly one place and a non-'y' answer breaks out of the segment loop before anything else.
        src = Path(O.__file__).read_text()
        self.assertEqual(src.count('=depth_check_prompt('), 1); self.assertEqual(src.count('depth_check_prompt('), 2)   # def + one call
        call = src.index('ans=depth_check_prompt(writer,')
        nxt = src[call:].splitlines()[1].strip()
        self.assertEqual(nxt, "if ans!='y':stats['reason']='depth_check_operator_stop';break")
        loop = src.rindex('while True:   # segments', 0, call)
        self.assertEqual(src.count('while True:   # segments'), 1); self.assertLess(loop, call)


class D1Tests(unittest.TestCase):
    """Continuation runs every first-start check again; any failure ends the run."""
    def mk(self, invalid=None, clear=True, dev=0., radius_err=None):
        def check_start(direction, base, tw):
            if radius_err: raise ValueError(radius_err)
        rig = NS(START_MATCH_RAD=.01, start_deviation=lambda j: dev, capture_contract=NS(check_start=check_start))
        ctrl = NS(invalid=lambda s: invalid)
        s = NS(joints=[0] * 4, base=(0, 0, 0), camera_origin=np.zeros(3), camera_rotation=np.eye(3), target_camera=np.array([0, 0, .4]))
        return ctrl, rig, s, (lambda x: clear)

    def test_ok(self):
        c, r, s, cl = self.mk(); O.continuation_preflight(c, r, 1, s, cl)

    def test_each_check_refuses(self):
        for kw, msg in ((dict(invalid='sensor_missing_or_stale'), 'sensor'), (dict(clear=False), 'clearance'), (dict(dev=.02), 'arm differs'),
                        (dict(radius_err='initial target radius 0.560 m outside [0.480,0.530]'), 'outside')):
            c, r, s, cl = self.mk(**kw)
            with self.assertRaisesRegex(ValueError, msg): O.continuation_preflight(c, r, 1, s, cl)

    def test_wired_before_new_session(self):
        src = Path(O.__file__).read_text()
        i = src.index('continuation_preflight(nxt,rig,a.direction,s,clear)'); j = src.index('controller=nxt')
        self.assertLess(i, j); self.assertIn('poll=arm_poll', src)


if __name__ == '__main__':
    unittest.main()
