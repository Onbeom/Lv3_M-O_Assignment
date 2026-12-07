"""L3-24 A/C1: preparation failure -> no wheel/arm motion, no LLM replanning. Fake io, no ROS."""
import os
import threading
import time
import unittest
from unittest.mock import patch

import vla_core as V
import vla_agent as A
import drive_pose_contract as D
from arm_frames import PROFILE, motor

OFF4 = [.7563, .0245, .6243, .0276]
OFF3 = OFF4


class FakeIO:
    def __init__(self):
        self.lock = threading.Lock()
        self.latest = {'img': None, 'img_t': 0.0, 'q': {}, 'tw': (0., 0.), 'pick': None, 'pick_seq': 0}
        self.arm_snapshot, self.joint_hist, self.load_state, self.pi_idle_confirmed = None, [], None, False
        self.offsets = None
        self.base, self.arm, self.grip, self.arm_task, self.pick_task = 'base', 'arm', 'grip', 'arm_task', 'pick_task'
        self.sent, self.twists, self.joint_cmds = [], [], []
        self.motion_latency = []

    def send_json(self, pub, d):
        self.sent.append((pub, d))

    def twist(self, vx, wz):
        self.twists.append((vx, wz))

    def stop_base(self):
        pass

    def joints(self, pub, names, values, dt):
        self.joint_cmds.append((pub, values))

    def mark_motion(self, vx, wz):
        pass

    def observe(self, max_age=.7):
        return None

    def why(self):
        return 'fake'


class Policy:
    def predict(self, *a):
        raise AssertionError('policy must not run when not ready')


def moving(io):
    nonzero = [t for t in io.twists if t != (0, 0) and t != (0., 0.)]
    return nonzero, io.joint_cmds, [d for p, d in io.sent if p == 'base']


class FailClosed(unittest.TestCase):
    def setUp(self):
        self.env = patch.dict(os.environ, {}, clear=False)
        self.env.start()
        os.environ.pop('ARM_IK_LIM', None)
        self.t = patch.object(V, 'PREPARE_TIMEOUT_S', .3)
        self.t.start()

    def tearDown(self):
        self.t.stop(); self.env.stop()

    def test_r6_default_vla_not_approved_no_motion(self):
        for fn in (lambda io: V.run_vla(Policy(), io, 'x', execute=True, log=lambda s: None),
                   lambda io: V.run_vla_approach(Policy(), io, 'x', log=lambda s: None)):
            io = FakeIO()
            self.assertEqual(fn(io), 'not_ready:vla_not_approved_r6')
            self.assertEqual(io.sent, []); self.assertEqual(io.twists, []); self.assertEqual(io.joint_cmds, [])

    def test_unknown_mode_is_r6(self):
        os.environ['ARM_IK_LIM'] = 'something'
        io = FakeIO()
        self.assertEqual(V.run_vla(Policy(), io, 'x', execute=True, log=lambda s: None), 'not_ready:vla_not_approved_r6')
        self.assertEqual(io.sent, [])

    def test_r6_approved_but_not_ready_sends_nothing(self):
        for fn in (lambda io: V.run_vla(Policy(), io, 'x', execute=True, log=lambda s: None, r6_vla_approved=True),
                   lambda io: V.run_vla_approach(Policy(), io, 'x', log=lambda s: None, r6_vla_approved=True)):
            io = FakeIO()
            r = fn(io)
            self.assertTrue(r.startswith('not_ready:arm_status_invalid'), r)
            self.assertEqual(io.sent, []); self.assertEqual(io.twists, []); self.assertEqual(io.joint_cmds, [])

    def test_classic_failure_also_stops(self):
        os.environ['ARM_IK_LIM'] = 'classic'
        for fn in (lambda io: V.run_vla(Policy(), io, 'x', execute=True, log=lambda s: None),
                   lambda io: V.run_vla_approach(Policy(), io, 'x', log=lambda s: None)):
            io = FakeIO()
            r = fn(io)
            self.assertEqual(r, 'not_ready:classic_home_unconfirmed')
            self.assertEqual([d['action'] for p, d in io.sent], ['home', 'open'])   # classic keeps its home/open
            self.assertEqual(moving(io), ([], [], []))

    def test_shadow_mode_unchanged_no_prepare(self):
        io = FakeIO()
        with patch.object(V, 'prepare', side_effect=AssertionError('no prepare in shadow')):
            r = V.run_vla(Policy(), io, 'x', execute=False, seconds=.05, log=lambda s: None)
        self.assertIn(r, ('timeout', 'no_sensor'))
        self.assertEqual(io.sent, [])

    def test_agent_loop_not_ready_is_terminal(self):
        class Ex:
            last_metrics, rec = {}, None
            calls = 0
            def holding(self): return False
            def image(self): return None
            def run(self, step, text, value, stop):
                Ex.calls += 1
                return 'not_ready:load_state_unknown_or_loaded'
        plans = []
        def ask(prompt, img, schema=None, think=None):
            plans.append(prompt)
            return {'reason': 'r', 'steps': [{'step': 'vla', 'text': 'pick red block'}, {'step': 'move', 'value': .2}]}
        with patch.object(A, 'ask', ask):
            r = A._agent_loop(Ex(), 'goal', threading.Event(), lambda s: None, max_replans=3)
        self.assertEqual(r, 'not_ready')
        self.assertEqual(len(plans), 1)        # no replanning
        self.assertEqual(Ex.calls, 1)          # following steps not executed

    # ---- R6 home/open (Codex R3: fresh status, contract, unconfirmed task latch) ----
    @staticmethod
    def r6_status(seq, recv, **kw):
        d = dict(status_seq=seq, limits_profile=PROFILE, limits_frame='logical_urdf', joint_state_frame='raw_motor',
                 motion_ready=True, auto_home=False, fault='', offsets=list(OFF3), joints=motor([0., -.5, .1, .2], OFF4),
                 joint_age_s=.05, grip_age_s=.05, gripper=.01, busy=False, pose='home')
        d.update(kw)
        return (d, recv)

    def make(self, respond=None):
        io = FakeIO()
        ex = A.Executor(io, None, True, lambda s: None)
        orig = io.send_json
        def send(pub, d):
            orig(pub, d)
            if respond:
                respond(io, d)
        io.send_json = send
        return io, ex

    def test_r6_home_step_requires_fresh_valid_status_before_sending(self):
        io, ex = self.make()
        stop = threading.Event()
        self.assertEqual(ex.run('home', '', 0, stop), 'not_ready(arm_status_missing)')
        io.arm_snapshot = ({'status_seq': 3}, time.monotonic())                    # minimal fields only
        self.assertTrue(ex.run('home', '', 0, stop).startswith('not_ready(arm_status_invalid'))
        io.arm_snapshot = self.r6_status(3, -100.)                                 # stale receipt
        self.assertTrue(ex.run('home', '', 0, stop).startswith('not_ready(arm_status_invalid'))
        io.arm_snapshot = self.r6_status(3, time.monotonic(), joints=motor(list(D.CENTER_LOGICAL), OFF4))  # drive pose
        self.assertTrue(ex.run('home', '', 0, stop).startswith('not_ready(arm_status_invalid'))
        io.arm_snapshot = self.r6_status(3, time.monotonic(), busy=True)
        self.assertEqual(ex.run('home', '', 0, stop), 'not_ready(arm_busy)')
        self.assertEqual(io.sent, [])
        self.assertIsNone(ex.arm_pending)

    def test_r6_codex_stale_ack_is_not_success(self):
        def respond(io, d):
            if d['action'] == 'home':
                io.arm_snapshot = ({'status_seq': 4, 'arm_task_id': d['arm_task_id'], 'command_accepted': True,
                                    'measurement_after_command': True, 'joints': [0] * 4, 'raw_target': [0] * 4, 'busy': False}, -100.)
        io, ex = self.make(respond)
        io.arm_snapshot = self.r6_status(3, time.monotonic())
        with patch.object(A.Executor.r6_arm_step, '__defaults__', (.3, .2)):
            r = ex.run('home', '', 0, threading.Event())
        self.assertTrue(r.startswith('not_ready(arm_unconfirmed)'), r)
        self.assertIn('arm_stop_unconfirmed', r)
        self.assertEqual([d['action'] for _, d in io.sent], ['home', 'stop'])
        # latch: every further step refused, nothing sent
        n = len(io.sent)
        for step in ('home', 'open', 'move', 'turn', 'place', 'vla'):
            self.assertTrue(ex.run(step, '', 1, threading.Event()).startswith('not_ready(arm_task_unconfirmed'), step)
        self.assertEqual(len(io.sent), n)

    def test_r6_home_arrived_with_fresh_status(self):
        def respond(io, d):
            if d['action'] == 'home':
                st, _ = self.r6_status(4, time.monotonic(), arm_task_id=d['arm_task_id'], command_accepted=True,
                                       measurement_after_command=True)
                st['raw_target'] = list(st['joints'])
                io.arm_snapshot = (st, time.monotonic())
        io, ex = self.make(respond)
        io.arm_snapshot = self.r6_status(3, time.monotonic())
        self.assertEqual(ex.run('home', '', 0, threading.Event()), 'home ok(arrived)')
        self.assertIsNone(ex.arm_pending)

    def test_r6_single_stopped_status_is_not_measured_stop(self):
        """Codex R3-C: one pose='stopped'/busy=False status = hold output + timer, not a measured stop."""
        def respond(io, d):
            if d['action'] == 'stop':
                st, _ = self.r6_status(9, time.monotonic(), arm_task_id=d['arm_task_id'], pose='stopped')
                io.arm_snapshot = (st, time.monotonic())
        io, ex = self.make(respond)
        io.arm_snapshot = self.r6_status(3, time.monotonic())
        with patch.object(A.Executor.r6_arm_step, '__defaults__', (.3, .5)):
            r = ex.run('home', '', 0, threading.Event())
        self.assertEqual(r, 'not_ready(arm_unconfirmed) [arm_hold_output_unmeasured]')
        self.assertIsNotNone(ex.arm_pending)

    def test_r6_timeout_with_measured_stop_clears_latch(self):
        """A stream of fresh, stable 'stopped' statuses for the stop id spanning the settle window clears the latch."""
        feed = {}
        def respond(io, d):
            if d['action'] == 'stop':
                feed['sid'] = d['arm_task_id']
        io, ex = self.make(respond)
        io.arm_snapshot = self.r6_status(3, time.monotonic())
        halt = threading.Event()
        def pi():
            seq = 10
            while not halt.is_set():
                if 'sid' in feed:
                    seq += 1
                    st, _ = self.r6_status(seq, 0, arm_task_id=feed['sid'], pose='stopped')
                    with io.lock:
                        io.arm_snapshot = (st, time.monotonic())
                time.sleep(.04)
        th = threading.Thread(target=pi, daemon=True); th.start()
        try:
            with patch.object(A.Executor.r6_arm_step, '__defaults__', (.3, 1.5)):
                r = ex.run('home', '', 0, threading.Event())
        finally:
            halt.set(); th.join(1)
        self.assertEqual(r, 'not_ready(arm_unconfirmed) [arm_stopped(measured)]')
        self.assertIsNone(ex.arm_pending)

    def test_r6_stop_confirmed_single_status_never_true(self):
        sid = 'agent-stop:x'
        ok = self.r6_status(5, time.monotonic(), arm_task_id=sid, pose='stopped')
        self.assertFalse(A._stop_confirmed(ok, time.monotonic(), sid, 4))
        self.assertFalse(A._stop_confirmed(self.r6_status(5, -100., arm_task_id=sid, pose='stopped'), time.monotonic(), sid, 4))


if __name__ == '__main__':
    unittest.main()
