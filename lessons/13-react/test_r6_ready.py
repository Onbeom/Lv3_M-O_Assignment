"""L3-24 A/C1/C4: R6 readiness gate. Pure, no ROS."""
import copy
import unittest

import drive_pose_contract as D
import r6_ready as R
from arm_frames import PROFILE, motor

OFF = [.7563, .0245, .6243, .0276]
NOW = 100.


def raw(dq=(0, 0, 0, 0)):
    return motor([c + d for c, d in zip(D.CENTER_LOGICAL, dq)], OFF)


def status(**kw):
    d = dict(limits_profile=PROFILE, limits_frame='logical_urdf', joint_state_frame='raw_motor', motion_ready=True,
             auto_home=False, fault='', offsets=OFF, joints=raw(), joint_age_s=.1, grip_age_s=.1, gripper=.012,
             status_seq=5, drive_contract_id=D.CONTRACT_ID, drive_contract_sha256=D.contract_sha())
    d.update(kw)
    return d


def good(**over):
    args = dict(arm_snapshot=(status(), NOW - .1), now=NOW, joint_samples=[(NOW - .2, raw()), (NOW - .1, raw())],
                camera_age_s=.2, pi_idle_confirmed=True, load_state=dict(held=False, load_unknown=False))
    args.update(over)
    return args


class Ready(unittest.TestCase):
    def test_all_good_ready(self):
        r = R.check_ready(**good())
        self.assertTrue(r['ok'], r)
        self.assertEqual(r['contract_id'], 'drive_read3_v1')

    def test_each_failure_is_not_ready(self):
        cases = {
            'stale_status': dict(arm_snapshot=(status(), NOW - .6)),
            'missing_status': dict(arm_snapshot=None),
            'profile': dict(arm_snapshot=(status(limits_profile='old'), NOW)),
            'fault': dict(arm_snapshot=(status(fault='x'), NOW)),
            'auto_home': dict(arm_snapshot=(status(auto_home=True), NOW)),
            'not_motion_ready': dict(arm_snapshot=(status(motion_ready=False), NOW)),
            'no_drive_contract': dict(arm_snapshot=(status(drive_contract_id=None), NOW)),
            'wrong_contract_sha': dict(arm_snapshot=(status(drive_contract_sha256='0' * 64), NOW)),
            'joint_age': dict(arm_snapshot=(status(joint_age_s=.6), NOW)),
            'held': dict(load_state=dict(held=True, load_unknown=False)),
            'load_unknown': dict(load_state=dict(held=False, load_unknown=True)),
            'load_none': dict(load_state=None),
            'grip_holding_band': dict(arm_snapshot=(status(gripper=-.004), NOW)),
            'pi_busy': dict(pi_idle_confirmed=False),
            'pi_none': dict(pi_idle_confirmed=None),
            'camera_stale': dict(camera_age_s=.8),
            'camera_none': dict(camera_age_s=None),
            'one_sample': dict(joint_samples=[(NOW - .1, raw())]),
            'samples_stale': dict(joint_samples=[(NOW - .7, raw()), (NOW - .6, raw())]),
            'moving': dict(joint_samples=[(NOW - .2, raw()), (NOW - .1, raw((0, .011, 0, 0)))]),
        }
        for name, over in cases.items():
            r = R.check_ready(**good(**over))
            self.assertFalse(r['ok'], name)

    def test_c4_outside_hold_tol_even_inside_study_range(self):
        for j in range(4):
            dq = [0, 0, 0, 0]; dq[j] = .031
            lg = [c + d for c, d in zip(D.CENTER_LOGICAL, dq)]
            self.assertTrue(D.in_study_range(lg))
            r = R.check_ready(**good(arm_snapshot=(status(joints=raw(dq)), NOW - .1),
                                     joint_samples=[(NOW - .2, raw(dq)), (NOW - .1, raw(dq))]))
            self.assertFalse(r['ok'])
            self.assertEqual(r['reason'], 'arm_status_invalid')             # R1(b): (i) is enforced inside the status check
            self.assertIn('tolerance (i)', r['detail'])

    def test_current_pi_status_without_drive_contract_never_ready(self):
        d = status(); d.pop('drive_contract_id'); d.pop('drive_contract_sha256')
        self.assertEqual(R.check_ready(**good(arm_snapshot=(d, NOW)))['detail'][:20], 'Pi status does not d')

    def test_r1b_validate_for_drive_applies_tolerance_i(self):
        with self.assertRaises(ValueError):
            R.validate_arm_for_drive((status(joints=raw((0, 0, 0, .031))), NOW), NOW)
        self.assertIsInstance(R.validate_arm_for_drive((status(), NOW), NOW), dict)

    def test_r1a_drive_validator_not_used_by_pick_or_arm_paths(self):
        import ast
        from pathlib import Path
        here = Path(R.__file__).resolve().parent
        for name in ('pick_r6_guard.py', 'arm_r6_safety.py', 'arm_frames.py', 'vla_core.py', 'vla_agent.py', 'pc_all.py',
                     'pi_pick_ik.py', 'pi_arm_exec.py', 'approach_r6.py', 'recycle_mission.py', 'recycle_grasp_candidate.py'):
            tree = ast.parse((here / name).read_text())
            used = {n.id for n in ast.walk(tree) if isinstance(n, ast.Name)} | {n.attr for n in ast.walk(tree) if isinstance(n, ast.Attribute)} \
                | {a.name for n in ast.walk(tree) if isinstance(n, (ast.Import, ast.ImportFrom)) for a in n.names}
            self.assertNotIn('validate_arm_for_drive', used, name)
        tree = ast.parse((here / 'r6_ready.py').read_text())
        callers = [f.name for f in ast.walk(tree) if isinstance(f, ast.FunctionDef)
                   for n in ast.walk(f) if isinstance(n, ast.Call) and getattr(n.func, 'id', None) == 'validate_arm_for_drive']
        self.assertEqual(callers, ['check_ready'])

    def test_arm_mode_fail_closed(self):
        self.assertEqual(R.arm_mode({}), 'r6')
        self.assertEqual(R.arm_mode({'ARM_IK_LIM': 'weird'}), 'r6')
        self.assertEqual(R.arm_mode({'ARM_IK_LIM': ''}), 'r6')
        self.assertEqual(R.arm_mode({'ARM_IK_LIM': 'r6'}), 'r6')
        self.assertEqual(R.arm_mode({'ARM_IK_LIM': ' Classic '}), 'classic')

    def test_drive_hold_ok(self):
        self.assertTrue(R.drive_hold_ok(raw(), OFF))
        self.assertFalse(R.drive_hold_ok(raw((0, 0, .031, 0)), OFF))
        self.assertFalse(R.drive_hold_ok(None, OFF))
        self.assertFalse(R.drive_hold_ok(raw(), None))

    def test_gate_does_not_mutate_inputs(self):
        a = good(); b = copy.deepcopy(a)
        R.check_ready(**a)
        self.assertEqual(a, b)


if __name__ == '__main__':
    unittest.main()
