"""r6_capture_move receipt binding + persistent state lock (Lv3 L3-09 (a)). No device, no SDK."""
import builtins
import hashlib
import importlib.util
import json
import shutil
import sys
import tempfile
import unittest
from pathlib import Path

import r6_capture_move as M

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
PLANS = REPO / 'artifacts/capture_pose_v2/move_plan_v2'
SHA = {k: hashlib.sha256((PLANS / f'move_plan_{k}_B.json').read_bytes()).hexdigest() for k in ('unfold', 'fold')}
TICKS = {k: json.loads((PLANS / f'move_plan_{k}_B.json').read_text())['start_ticks'] for k in ('unfold', 'fold')}


def cm(**kw):
    d = dict(plan_sha256=dict(SHA), budget_per_boot=dict(unfold=1, fold=1), automatic_retry=False,
             max_current_limit_ma=900, profile=dict(vel=8, acc=3))
    d.update(kw); return d


class Gate(unittest.TestCase):
    def test_plan_sha_mismatch(self):
        with self.assertRaises(ValueError):
            M.receipt_gate(dict(capture_move=cm()), 'unfold', SHA['fold'], 900)

    def test_current_limit(self):
        M.receipt_gate(dict(capture_move=cm()), 'unfold', SHA['unfold'], 900)
        with self.assertRaises(ValueError):
            M.receipt_gate(dict(capture_move=cm()), 'unfold', SHA['unfold'], 901)

    def test_profile_and_block(self):
        with self.assertRaises(ValueError):
            M.receipt_gate(dict(capture_move=cm(profile=dict(vel=10, acc=3))), 'unfold', SHA['unfold'], 900)
        with self.assertRaises(ValueError):
            M.receipt_gate({}, 'unfold', SHA['unfold'], 900)


class State(unittest.TestCase):
    def setUp(self):
        self.d = Path(tempfile.mkdtemp()); self.cm = cm()

    def tearDown(self):
        shutil.rmtree(self.d)

    def run_(self, kind, boot, result, receipt='R1', cm_=None, ticks=None):
        i = M.begin_attempt(self.d, receipt, cm_ or self.cm, kind, SHA[kind], boot, start_ticks=ticks or TICKS[kind])
        if result is not None:
            M.finish_attempt(self.d, i, dict(status=result))
        return i

    def state(self):
        return json.loads((self.d / 'reports' / M.STATE_FILE).read_text())

    def test_normal_cycle_and_budget(self):
        self.run_('unfold', 'A', 'capture_pose_reached')
        with self.assertRaises(RuntimeError):      # unfold again before fold
            self.run_('unfold', 'A', 'capture_pose_reached')
        self.run_('fold', 'A', 'folded_on_support')
        with self.assertRaises(RuntimeError):      # per-boot budget unfold 1
            self.run_('unfold', 'A', 'capture_pose_reached')
        self.run_('unfold', 'B', 'capture_pose_reached')   # next boot: cycle continues
        self.run_('fold', 'B', 'folded_on_support')
        self.assertEqual([h['result'] for h in self.state()['history']], ['capture_pose_reached', 'folded_on_support'] * 2)

    def test_fold_first_refused(self):
        with self.assertRaises(RuntimeError):
            self.run_('fold', 'A', 'folded_on_support')
        self.assertFalse((self.d / 'reports' / M.STATE_FILE).exists())

    def test_unfold_hold_locks_across_boots(self):
        self.run_('unfold', 'A', 'stopped')
        for boot in ('A', 'B'):
            for kind in ('fold', 'unfold'):
                with self.assertRaises(RuntimeError):
                    self.run_(kind, boot, None)
        # only a NEW reviewed receipt opens a new epoch (from its initial_state); old history is kept
        with self.assertRaises(RuntimeError):      # new receipt without initial_state after attempts
            self.run_('unfold', 'B', None, receipt='R2')
        rec = cm(initial_state=dict(state='stopped_recovery', start_ticks=TICKS['fold'], held_goal_ticks=TICKS['fold']))
        self.run_('fold', 'B', 'folded_on_support', receipt='R2', cm_=rec)
        st = self.state()
        self.assertEqual(st['receipt_sha256'], 'R2'); self.assertEqual(st['previous_epochs'][0]['history'][0]['result'], 'stopped')
        self.assertEqual(st['initial_state']['state'], 'stopped_recovery')

    # ---- Lv3 L3-10 F1: new epoch starts from the receipt initial_state ----
    def test_stage2_receipt_from_capture_pose_allows_fold(self):
        self.run_('unfold', 'A', 'capture_pose_reached')
        st2 = cm(initial_state=dict(state='capture_pose', start_ticks=TICKS['fold']))
        with self.assertRaises(RuntimeError):      # arm is at the capture pose: unfold refused
            self.run_('unfold', 'A', None, receipt='R2', cm_=st2)
        self.run_('fold', 'A', 'folded_on_support', receipt='R2', cm_=st2)
        self.run_('unfold', 'B', 'capture_pose_reached', receipt='R2', cm_=st2)

    def test_recovery_receipt_needs_matching_start_ticks(self):
        self.run_('unfold', 'A', 'stopped')
        mid = [2570, 1100, 2900, 2800]
        rec = cm(initial_state=dict(state='stopped_recovery', start_ticks=mid, held_goal_ticks=[m + 5 for m in mid]))
        with self.assertRaises(RuntimeError):      # recovery plan must start where the receipt says the arm is
            self.run_('fold', 'A', None, receipt='R2', cm_=rec, ticks=TICKS['fold'])
        self.run_('fold', 'A', 'folded_on_support', receipt='R2', cm_=rec, ticks=mid)
        self.run_('unfold', 'B', 'capture_pose_reached', receipt='R2', cm_=rec)

    def test_initial_state_must_match_previous_epoch(self):
        self.run_('unfold', 'A', 'capture_pose_reached')
        for bad in ('folded', 'stopped_recovery'):
            with self.assertRaises(RuntimeError):
                self.run_('fold', 'A', None, receipt='R2', cm_=cm(initial_state=dict(state=bad, start_ticks=TICKS['fold'], held_goal_ticks=TICKS['fold'])))
        d2 = Path(tempfile.mkdtemp())
        try:
            i = M.begin_attempt(d2, 'R1', cm(), 'unfold', SHA['unfold'], 'A', start_ticks=TICKS['unfold'])
            M.finish_attempt(d2, i, dict(status='stopped'))
            with self.assertRaises(RuntimeError):
                M.begin_attempt(d2, 'R2', cm(initial_state=dict(state='capture_pose')), 'fold', SHA['fold'], 'A', start_ticks=TICKS['fold'])
            with self.assertRaises(ValueError):
                M.begin_attempt(d2, 'R2', cm(initial_state=dict(state='stopped_recovery')), 'fold', SHA['fold'], 'A', start_ticks=TICKS['fold'])
        finally:
            shutil.rmtree(d2)
        self.assertEqual(len(self.state()['history']), 1)   # refusals record nothing

    def test_recovery_needs_held_goal_and_expected_goal_chain(self):
        self.run_('unfold', 'A', 'stopped')
        u = TICKS['unfold']; held = [u[0] + 12, u[1] + 1, u[2] - 16, u[3]]     # the real stage-1 stop shape
        with self.assertRaises(ValueError):       # stopped_recovery without the held goal
            self.run_('unfold', 'B', None, receipt='R2', cm_=cm(initial_state=dict(state='stopped_recovery', start_ticks=u)))
        with self.assertRaises(ValueError):       # held goal outside the plan start tolerance
            self.run_('unfold', 'B', None, receipt='R2', cm_=cm(initial_state=dict(state='stopped_recovery', start_ticks=u,
                                                                                    held_goal_ticks=[u[0], u[1], u[2] - 30, u[3]])))
        rec = cm(initial_state=dict(state='stopped_recovery', start_ticks=u, held_goal_ticks=held))
        i = M.begin_attempt(self.d, 'R2', rec, 'unfold', SHA['unfold'], 'B', start_ticks=u)
        self.assertEqual(M.expected_goal(self.d, i), held)
        M.finish_attempt(self.d, i, dict(status='capture_pose_reached', final_goal=[1, 2, 3, 4]))
        j = M.begin_attempt(self.d, 'R2', rec, 'fold', SHA['fold'], 'B', start_ticks=TICKS['fold'])
        self.assertEqual(M.expected_goal(self.d, j), [1, 2, 3, 4])

    def test_attempt_without_result_locks(self):
        self.run_('unfold', 'A', None)               # process died after recording the attempt
        self.assertIsNone(self.state()['history'][0]['result'])
        for boot in ('A', 'B'):
            with self.assertRaises(RuntimeError):
                self.run_('unfold', boot, None)
            with self.assertRaises(RuntimeError):
                self.run_('fold', boot, None)

    def test_start_mismatch_recorded(self):
        i = M.begin_attempt(self.d, 'R1', self.cm, 'unfold', SHA['unfold'], 'A', start_ticks=TICKS['unfold'])
        M.finish_attempt(self.d, i, dict(status='stopped', start_mismatch=True, error='StartMismatch'))
        self.assertTrue(self.state()['history'][0]['start_mismatch'])
        with self.assertRaises(RuntimeError):
            self.run_('unfold', 'A', None)


class MainOrder(unittest.TestCase):
    """main(): receipt checked before device; attempt durable before execute(); result after."""
    def setUp(self):
        self.d = Path(tempfile.mkdtemp())
        shutil.copy(HERE / 'r6_capture_move.py', self.d / 'r6_capture_move.py')
        (self.d / 'operation_approval.json').write_text(json.dumps(dict(capture_move=cm(), approved_actions=['capture-move'])))
        spec = importlib.util.spec_from_file_location('r6cm_copy', self.d / 'r6_capture_move.py')
        self.m = importlib.util.module_from_spec(spec); spec.loader.exec_module(self.m)
        import r6_pose_operator as op, opencr_readonly as ro
        self.saved = (op.verify_release, op.authorize_action, op.idle_robot, op.load_reviewed_sdk, builtins.input)
        op.verify_release = lambda f: {}; op.authorize_action = lambda f, a: json.loads((Path(f) / 'operation_approval.json').read_text())
        op.idle_robot = lambda: None; op.load_reviewed_sdk = lambda p: (object(), {}); builtins.input = lambda *a: 'MOVE'
        self.m.same_device = lambda d: d; self.seen = []

    def tearDown(self):
        import r6_pose_operator as op
        op.verify_release, op.authorize_action, op.idle_robot, op.load_reviewed_sdk, builtins.input = self.saved
        shutil.rmtree(self.d)

    def args(self, kind, sha=None, ma='900'):
        return ['execute', '--kind', kind, '--plan', str(PLANS / f'move_plan_{kind}_B.json'), '--plan-sha256', sha or SHA[kind],
                '--poses', str(REPO / 'arm_poses.json'), '--current-limit-ma', ma]

    def fake_execute(self, status):
        def ex(*a, **k):
            st = json.loads((self.d / 'reports' / self.m.STATE_FILE).read_text())
            self.seen.append(st['history'][-1]['result'])
            return dict(status=status)
        return ex

    def test_receipt_refused_before_device(self):
        self.m.execute = lambda *a, **k: self.fail('device path reached')
        with self.assertRaises(ValueError):
            self.m.main(self.args('unfold', ma='901'))
        self.assertFalse((self.d / 'reports' / self.m.STATE_FILE).exists())

    def test_attempt_recorded_before_execute_then_result(self):
        self.m.execute = self.fake_execute('capture_pose_reached')
        self.assertEqual(self.m.main(self.args('unfold')), 0)
        self.assertEqual(self.seen, [None])   # attempt on disk, no result, while execute ran
        st = json.loads((self.d / 'reports' / self.m.STATE_FILE).read_text())
        self.assertEqual(st['history'][-1]['result'], 'capture_pose_reached')

    def test_execute_exception_leaves_locked(self):
        def boom(*a, **k):
            raise KeyboardInterrupt
        self.m.execute = boom
        with self.assertRaises(KeyboardInterrupt):
            self.m.main(self.args('unfold'))
        st = json.loads((self.d / 'reports' / self.m.STATE_FILE).read_text())
        self.assertEqual(st['history'][-1]['result'], 'stopped')
        self.m.execute = self.fake_execute('folded_on_support')
        with self.assertRaises(RuntimeError):
            self.m.main(self.args('fold'))


if __name__ == '__main__':
    unittest.main()
