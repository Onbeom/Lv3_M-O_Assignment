"""Codex VLA-SAFETY re-review (12-06) R3-A/B/C regressions. Real Launcher / GuardedIO / Executor, fake io, no ROS."""
import tempfile
import threading
import time
import types
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

import arm_task_ledger as L
import pc_all as P
import vla_agent as A
from arm_frames import PROFILE, motor
from test_vla_core_fail_closed import FakeIO

OFF4 = [.7563, .0245, .6243, .0276]


def status(seq, **kw):
    d = dict(status_seq=seq, limits_profile=PROFILE, limits_frame='logical_urdf', joint_state_frame='raw_motor',
             motion_ready=True, auto_home=False, fault='', offsets=list(OFF4), joints=motor([0., -.5, .1, .2], OFF4),
             joint_age_s=.05, grip_age_s=.05, gripper=.01, busy=False, pose='home')
    d.update(kw)
    return d


def stream(sid, t0, n, dt=.05, seq0=10, **kw):
    return [(status(seq0 + i + 1, arm_task_id=sid, pose='stopped', **kw), t0 + i * dt) for i in range(n)]


class Evidence(unittest.TestCase):
    def test_states(self):
        sid = 's'
        self.assertEqual(L.stop_evidence([], sid, 5, 0.), 'none')
        self.assertEqual(L.stop_evidence(stream(sid, 1., 1), sid, 5, 0.), 'held_output')        # one status only
        self.assertEqual(L.stop_evidence(stream(sid, 1., 8), sid, 5, 0., 1.36), 'measured_stopped')   # .35 s stable, current
        self.assertEqual(L.stop_evidence(stream(sid, 1., 8), sid, 5, 0.), 'held_output')        # S1: no now -> never clears
        self.assertEqual(L.stop_evidence(stream(sid, 1., 6), sid, 5, 0.), 'held_output')        # .25 s < window
        self.assertEqual(L.stop_evidence(stream(sid, 1., 8, fault='hold unavailable'), sid, 5, 0.), 'rejected')
        self.assertEqual(L.stop_evidence(stream('other', 1., 8), sid, 5, 0.), 'none')
        self.assertEqual(L.stop_evidence(stream(sid, 1., 8), sid, 50, 0.), 'none')             # not newer than send
        self.assertEqual(L.stop_evidence(stream(sid, 1., 8), sid, 5, 5.), 'none')              # received before send

    def test_codex_incomplete_proof_rejected(self):
        """Codex R3-C counterexample: grip_age 100, no joint/grip values."""
        d = {'arm_task_id': 'stop-id', 'status_seq': 8, 'busy': False, 'pose': 'stopped', 'joint_age_s': .1,
             'grip_age_s': 100., 'fault': ''}
        samples = [({**d, 'status_seq': 8 + i}, 1. + i * .05) for i in range(10)]
        self.assertNotEqual(L.stop_evidence(samples, 'stop-id', 7, 0.), 'measured_stopped')
        self.assertFalse(A._stop_confirmed((d, time.monotonic()), time.monotonic(), 'stop-id', 7))

    def test_each_condition_breaks_settling(self):
        sid = 's'
        for bad in (dict(grip_age_s=.5), dict(joint_age_s=.3), dict(busy=True), dict(gripper=float('nan')),
                    dict(joints=[0., 0., 0.]), dict(joints=[0., float('inf'), 0., 0.])):
            s = stream(sid, 1., 8)
            s[3] = (status(s[3][0]['status_seq'], arm_task_id=sid, pose='stopped', **bad), s[3][1])
            # samples 4..7 alone span .15 s < window; 0..2 span .1 s -> not measured
            self.assertNotEqual(L.stop_evidence(s, sid, 5, 0., 1.36), 'measured_stopped', bad)
        s = stream(sid, 1., 8)
        q = list(s[4][0]['joints']); q[1] += .01                       # moving joint
        s[4] = (status(s[4][0]['status_seq'], arm_task_id=sid, pose='stopped', joints=q), s[4][1])
        self.assertNotEqual(L.stop_evidence(s, sid, 5, 0., 1.36), 'measured_stopped')

    def test_codex_s1_counterexamples(self):
        """Codex S1: (1) receipts .1/.5 observed at now=100 (2) receipts 1/20 (19 s gap) must not clear."""
        sid = 's'
        two = [(status(11, arm_task_id=sid, pose='stopped'), .1), (status(12, arm_task_id=sid, pose='stopped'), .5)]
        self.assertNotEqual(L.stop_evidence(two, sid, 5, 0., 100.), 'measured_stopped')
        self.assertNotEqual(L.stop_evidence(two, sid, 5, 0., .51), 'measured_stopped')       # .4 s gap > SAMPLE_MAX_GAP_S
        gap = [(status(11, arm_task_id=sid, pose='stopped'), 1.), (status(12, arm_task_id=sid, pose='stopped'), 20.)]
        self.assertNotEqual(L.stop_evidence(gap, sid, 5, 0., 20.01), 'measured_stopped')
        io = FakeIO(); led = L.ledger_for(io); led.send_task(io, {'action': 'home', 'arm_task_id': 't'}); s2 = led.send_stop(io, 't', 5, 0.)
        for d, t in [(status(11, arm_task_id=s2, pose='stopped'), .1), (status(12, arm_task_id=s2, pose='stopped'), .5)]:
            led.observe((d, t), 100.)
        self.assertEqual(led.pending_id, 't')

    def test_s1_stale_future_regressed_republished(self):
        sid = 's'; s = stream(sid, 1., 8)
        self.assertNotEqual(L.stop_evidence(s, sid, 5, 0., 1.35 + L.RECEIPT_MAX_AGE_S + .01), 'measured_stopped')   # stale now
        self.assertNotEqual(L.stop_evidence(s, sid, 5, 0., 1.30), 'measured_stopped')        # newest receipt in the future
        r = list(s); r[7] = (r[7][0], 1.2)                                                    # receipt goes backwards
        self.assertNotEqual(L.stop_evidence(r, sid, 5, 0., 1.36), 'measured_stopped')
        rep = [(status(11 + i, arm_task_id=sid, pose='stopped', joint_age_s=.01 if i % 2 == 0 else .06), 1. + i * .05) for i in range(8)]
        self.assertNotEqual(L.stop_evidence(rep, sid, 5, 0., 1.36), 'measured_stopped')       # every 2nd status republishes
        new = [(status(11 + i, arm_task_id=sid, pose='stopped', joint_age_s=.01), 1. + i * .05) for i in range(8)]
        self.assertEqual(L.stop_evidence(new, sid, 5, 0., 1.36), 'measured_stopped')           # control: new measurement each
        busy_after = stream(sid, 1., 8) + [(status(19, arm_task_id=sid, pose='stopped', busy=True), 1.40)]
        self.assertNotEqual(L.stop_evidence(busy_after, sid, 5, 0., 1.41), 'measured_stopped')   # stable past, busy now

    def test_ledger_scope_and_clear(self):
        io = FakeIO(); led = L.ledger_for(io)
        self.assertIs(L.ledger_for(io), led)
        self.assertTrue(led.send_task(io, {'action': 'home', 'arm_task_id': 't1'}))
        self.assertFalse(led.send_task(io, {'action': 'open', 'arm_task_id': 't2'}))       # one at a time
        self.assertIsNone(led.send_stop(io, 't0', 3, 0.))                                  # out of scope: not sent
        self.assertEqual([d['action'] for _, d in io.sent], ['home'])
        sid = led.send_stop(io, 't1', 3, 0.)
        self.assertEqual(io.sent[-1][1], {'action': 'stop', 'arm_task_id': sid, 'target_arm_task_id': 't1'})
        self.assertFalse(led.clear_arrived('t1'))                                          # stop sent -> measured only
        evs = [led.observe(snap, snap[1] + .01) for snap in stream(sid, 1., 8, seq0=3)]
        ev = evs[6]                                                   # 7th status completes the .3 s window
        self.assertEqual(evs[:6], ['held_output'] * 6)
        self.assertEqual(ev, 'measured_stopped'); self.assertIsNone(led.pending)
        n = len(io.sent)
        self.assertIsNone(led.send_stop(io, 't1', 20, 2.))                                 # late stop: not sent
        self.assertEqual(len(io.sent), n)


class CrossJob(unittest.TestCase):
    def test_codex_r3a_counterexample(self):
        io = FakeIO(); io.pick_result = lambda *a, **kw: {'state': 'moved'}; io.last_ack_s = None
        old = A.Executor(io, None, True, lambda _: None); old.arm_pending = 'unconfirmed-arm-id'
        new = A.Executor(io, None, True, lambda _: None)
        r = new.run('move', '', .1, threading.Event())
        self.assertEqual(r, 'not_ready(arm_task_unconfirmed: unconfirmed-arm-id)')
        self.assertEqual(io.sent, [])
        with self.assertRaises(AttributeError):
            new.arm_pending = None                         # never cleared without evidence


def make_launcher(**kw):
    opts = dict(execute=True, mock='unit', log_dir=tempfile.mkdtemp(prefix='p3_armledger_'), max_vx=.08, max_wz=.20,
                pi_abort_wait=1.0, confirm_timeout=.3, confirm='always', no_robot=False, no_explain=True,
                stt_device='cpu', stt_model='small', stt_compute_type='int8', bridge_arg=[])
    opts.update(kw)
    l = P.Launcher(NS(**opts)); l.io = P.FakeIO(l, .02); l.pi_ready = True
    l.io.lock = threading.Lock(); l.io.arm_snapshot = None
    return l


class ArmPi:
    """Fake Pi /arm_status: after an arm stop it publishes 'stopped' statuses (stable joints) when enabled."""
    def __init__(self, io):
        self.io, self.sid, self.seq, self.enabled, self.halt = io, None, 100, False, threading.Event()
        orig = io.send_json
        def send(pub, d):
            orig(pub, d)
            if pub == io.arm_task and d.get('action') == 'stop':
                self.sid = d['arm_task_id']
        io.send_json = send
        self.th = threading.Thread(target=self.run, daemon=True); self.th.start()

    def run(self):
        while not self.halt.is_set():
            if self.enabled and self.sid:
                self.seq += 1
                with self.io.lock:
                    self.io.arm_snapshot = (status(self.seq, arm_task_id=self.sid, pose='stopped'), time.monotonic())
            time.sleep(.03)

    def close(self):
        self.halt.set(); self.th.join(1)


def nonstop(io):
    return [x for x in io.sent if x['pub'] in ('base', 'pick_task', 'arm_task')
            and not (x['d'].get('action') == 'stop' or (x['d'].get('action') == 'twist' and not x['d'].get('vx') and not x['d'].get('wz')))]


class LauncherPath(unittest.TestCase):
    def setUp(self):
        self.l = make_launcher(); self.pi = ArmPi(self.l.io)
        self.l.make_executor = lambda job, l: A.Executor(P.GuardedIO(l.io, job, l), None, True, l.log)

    def tearDown(self):
        self.pi.close()
        if self.l.job and self.l.job.thread: self.l.job.thread.join(2)
        self.l.log_f.close()

    def pending_from_job_a(self):
        """Job A's Executor sends an R6 home; Pi never confirms; arrival/stop unconfirmed -> ledger pending."""
        l = self.l
        a = P.Job(1, 'A'); l.job = a
        ex = A.Executor(P.GuardedIO(l.io, a, l), None, True, l.log)
        l.io.arm_snapshot = (status(5), time.monotonic())
        with patch.object(A.Executor.r6_arm_step, '__defaults__', (.2, .2)):
            r = ex.run('home', '', 0, threading.Event())
        self.assertTrue(r.startswith('not_ready(arm_unconfirmed)'), r)
        self.assertIsNotNone(l.arm_ledger.pending_id)
        return a, l.arm_ledger.pending_id

    def run_job(self, gen, goal, loop):
        l = self.l
        with patch.object(P.vla_agent, 'agent_loop', side_effect=loop):
            l.gen = gen; self.assertTrue(l.start_job(goal, gen)); j = l.job; j.thread.join(2)
        return j

    def test_new_jobs_blocked_until_measured_stop(self):
        l = self.l
        _, tid = self.pending_from_job_a()
        before = len(nonstop(l.io))
        called = []
        def loop(ex, *a, **kw):
            called.append(1); ex.io.twist(.05, 0); ex.io.send_json(ex.io.pick_task, {'action': 'move'}); return 'done'
        b = self.run_job(1, 'B', loop)                                   # new job: stop re-sent, no evidence
        self.assertTrue(b.wait_arm); self.assertEqual(b.result, 'arm_unconfirmed')
        c = self.run_job(2, 'C', loop)                                   # third instruction: still blocked
        self.assertEqual(c.result, 'arm_unconfirmed')
        self.assertEqual(called, []); self.assertEqual(len(nonstop(l.io)), before)
        self.assertEqual(l.arm_ledger.pending_id, tid)
        stops = [x['d'] for x in l.io.sent if x['pub'] == 'arm_task' and x['d'].get('action') == 'stop']
        self.assertTrue(stops and all(s.get('target_arm_task_id') == tid for s in stops))
        # direct output through a non-cancelled GuardedIO is also refused while pending
        g = P.GuardedIO(l.io, P.Job(99, 'x'), l)
        g.twist(.05, 0); g.send_json(l.io.pick_task, {'action': 'move'})
        self.assertEqual(len(nonstop(l.io)), before)
        self.pi.enabled = True                                           # Pi now reports a settled hold
        d = self.run_job(3, 'D', loop)
        self.assertEqual(d.result, 'done'); self.assertEqual(called, [1])
        self.assertIsNone(l.arm_ledger.pending_id)
        self.assertTrue(any(x['d'].get('vx') for x in nonstop(l.io)))

    def test_cancelled_job_scoped_stop_passes_unscoped_dropped(self):
        """Codex R3-B: the cancelled job's own GuardedIO drops raw stops, but a stop scoped to the pending id passes."""
        l = self.l
        a, tid = self.pending_from_job_a()
        a.cancelled = True
        g = P.GuardedIO(l.io, a, l)
        n = len(l.io.sent)
        g.send_json(l.io.arm_task, {'action': 'stop', 'arm_task_id': 'cleanup-stop'})     # raw: dropped as before
        self.assertEqual(len(l.io.sent), n)
        sid = g.send_arm_stop(tid)
        self.assertIsNotNone(sid)
        self.assertEqual(l.io.sent[-1]['d'], {'action': 'stop', 'arm_task_id': sid, 'target_arm_task_id': tid})
        self.assertIsNone(g.send_arm_stop('some-older-task'))                            # out of scope
        self.pi.enabled = True
        deadline = time.monotonic() + 2
        while l.arm_ledger.pending_id and time.monotonic() < deadline:
            l.arm_ledger.observe(l.io.arm_snapshot, time.monotonic()); time.sleep(.03)
        self.assertIsNone(l.arm_ledger.pending_id)
        n = len(l.io.sent)
        self.assertIsNone(g.send_arm_stop(tid))                                          # late stop not sent
        self.assertEqual(len(l.io.sent), n)

    def test_emergency_stop_sends_scoped_arm_stop(self):
        l = self.l
        _, tid = self.pending_from_job_a()
        l.emergency_stop('unit')
        last = [x['d'] for x in l.io.sent if x['pub'] == 'arm_task'][-1]
        self.assertEqual((last['action'], last['target_arm_task_id']), ('stop', tid))
        self.assertEqual(l.arm_ledger.pending_id, tid)                   # sending a stop is not evidence

    def test_stop_publish_error_keeps_pending_and_retries(self):
        l = self.l
        _, tid = self.pending_from_job_a()
        sid0 = l.arm_ledger.pending['stop_id']
        orig = l.io.send_json
        def broken(pub, d):
            if pub == l.io.arm_task: raise OSError('publish failed')
            orig(pub, d)
        l.io.send_json = broken
        b = self.run_job(1, 'B', lambda *a, **kw: 'done')
        self.assertEqual(b.result, 'arm_unconfirmed')
        self.assertEqual(l.arm_ledger.pending_id, tid)
        self.assertEqual(l.arm_ledger.pending['stop_id'], sid0)          # failed publish did not replace the id
        l.io.send_json = orig; self.pi.enabled = True
        c = self.run_job(2, 'C', lambda *a, **kw: 'done')
        self.assertEqual(c.result, 'done'); self.assertIsNone(l.arm_ledger.pending_id)

    def test_executor_exception_keeps_pending(self):
        l = self.l
        _, tid = self.pending_from_job_a()
        def loop(ex, *a, **kw): raise RuntimeError('worker crashed')
        with patch.object(P.vla_agent, 'agent_loop', side_effect=loop):
            l.gen = 1; l.start_job('B', 1); l.job.thread.join(2)
        self.assertEqual(l.job.result, 'arm_unconfirmed')                # crash path never reached; still blocked
        self.assertEqual(l.arm_ledger.pending_id, tid)

    def test_codex_r3b_reproduction_shape(self):
        """Codex reproduce_remaining.py R3-B shape (SimpleNamespace launcher without a ledger) still works and the
        raw cancelled stop is still dropped; the scoped path is send_arm_stop."""
        io = FakeIO(); blocked = []
        launcher = types.SimpleNamespace(pub_lock=threading.RLock(), pi_ready=True, pi_pending=None,
                                         on_block=lambda *a: blocked.append(True))
        g = P.GuardedIO(io, types.SimpleNamespace(cancelled=True), launcher)
        g.send_json(io.arm_task, {'action': 'stop', 'arm_task_id': 'cleanup-stop'})
        self.assertEqual(io.sent, []); self.assertTrue(blocked)
        g.arm_ledger.mark_pending('t1')
        sid = g.send_arm_stop('t1')
        self.assertEqual(io.sent, [('arm_task', {'action': 'stop', 'arm_task_id': sid, 'target_arm_task_id': 't1'})])


if __name__ == '__main__':
    unittest.main()
