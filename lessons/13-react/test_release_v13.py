"""v13 local release checks (Lv3 L3-07): each automatic check must catch its own violation."""
import json
import shutil
import tempfile
import unittest
from pathlib import Path

import make_release_v13 as R
import unittest as _u
_SKIP = _u.skip("v13c withdrawn (0-BG read3 pose); current sources import capture_limits_v2 so v13c cannot be rebuilt from them. v13c artifacts unchanged; see test_release_v13d.py")


class T(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = Path(tempfile.mkdtemp()); cls.good = cls.tmp / 'v13'
        cls.res = R.build(cls.good)

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp)

    def copy(self, name):
        d = self.tmp / name; shutil.copytree(self.good, d); return d

    @_SKIP
    def test_good_bundle_passes(self):
        self.assertEqual(self.res['failures'], [])
        self.assertTrue(self.res['v12_unchanged'])
        self.assertEqual(self.res['cmd_vel_publishers'], {'pi_exec_cont.py': 1})
        self.assertTrue(self.res['capture_limits_sha256'].startswith('23ee66c7'))
        names = {p.name for p in self.good.iterdir()}
        for n in R.CHANGED + R.NEW + list(R.FLAGGED) + list(R.PLANS) + R.V12_SIDECARS + ['SHA256SUMS', 'CHECKS.json']:
            self.assertIn(n, names)
        for n in R.FORBIDDEN_FILES:
            self.assertNotIn(n, names)
        sums = dict(reversed(l.split('  ')) for l in (self.good / 'SHA256SUMS').read_text().splitlines())
        self.assertEqual(set(sums), names - {'SHA256SUMS', 'CHECKS.json'})
        for n, s in sums.items():
            self.assertEqual(R.sha(self.good / n), s)
        for n in R.CHANGED + R.NEW:  # current sources, byte identical
            self.assertEqual(R.sha(self.good / n), R.sha(R.HERE / n))

    def test_refuses_existing_folder(self):
        with self.assertRaises(SystemExit):
            R.build(self.good)

    def test_twist_probe_and_tests_rejected(self):
        d = self.copy('probe'); (d / 'twist_probe.py').write_text('x=1\n'); (d / 'test_x.py').write_text('x=1\n')
        self.assertTrue(any('forbidden' in f for f in R.check(d)['failures']))

    def test_extra_cmd_vel_publisher_rejected(self):
        d = self.copy('pub')
        (d / 'orbit_protocol.py').write_text((d / 'orbit_protocol.py').read_text() +
                                             "\ndef _x(node):return node.create_publisher(object,'/cmd_vel',10)\n")
        self.assertTrue(any('/cmd_vel' in f for f in R.check(d)['failures']))

    def test_write_allowlist_change_rejected(self):
        d = self.copy('write'); f = d / 'r6_capture_move.py'
        f.write_text(f.read_text().replace('WRITE = {19: 1,', 'WRITE = {199: 1, 19: 1,', 1))
        self.assertTrue(any('WRITE' in x for x in R.check(d)['failures']))

    def test_plan_swap_rejected(self):
        d = self.copy('plan'); f = d / 'move_plan_fold_read6.json'
        data = json.loads(f.read_text()); data['note'] = 'changed'; f.write_text(json.dumps(data))
        self.assertTrue(any('plan' in x for x in R.check(d)['failures']))

    def test_missing_dependency_rejected(self):
        d = self.copy('dep'); (d / 'capture_limits.py').unlink()
        fails = R.check(d)['failures']
        self.assertTrue(any('import' in x for x in fails))

    @_SKIP
    def test_relative_path_check(self):  # Lv3 L3-08 R1
        import os
        cwd = os.getcwd()
        try:
            os.chdir(self.tmp)
            res = R.check('v13')
        finally:
            os.chdir(cwd)
        self.assertEqual(res['failures'], [])
        self.assertTrue(all(v == 'OK' or v.startswith('ROS_ONLY') for v in res['isolated_import'].values()))

    def test_cmd_vel_rule_requires_exactly_one_pi_exec_cont(self):
        d = self.copy('nopub'); f = d / 'pi_exec_cont.py'
        f.write_text(f.read_text().replace("'cmd_topic': '/cmd_vel'", "'cmd_topic': '/wheel_cmd'"))
        self.assertTrue(any('/cmd_vel rule' in x for x in R.check(d)['failures']))

    def install_records(self, d):
        mb, ab = R.records(d, 'test-turn')
        (d / 'manifest.json').write_bytes(mb); (d / 'operation_approval.json').write_bytes(ab)

    @_SKIP
    def test_records_bind_and_pass_real_release_verifier(self):
        from r6_pose_operator import verify_release, authorize_action
        d = self.copy('rec'); self.install_records(d)
        res = R.check(d); self.assertEqual(res['failures'], []); self.assertEqual(res['release_records'], 'bound')
        verify_release(d); a = authorize_action(d, 'capture-move')
        self.assertEqual(a['capture_move']['max_current_limit_ma'], 900)
        self.assertEqual(a['capture_move']['budget_per_boot'], dict(unfold=1, fold=1))
        self.assertTrue(a['capture_move']['plan_sha256']['unfold'].startswith('46ce37a8'))
        authorize_action(d, 'snapshot')  # conditional (L3-09 (b)); condition applied by receipt/procedure
        for act in ('release', 'start-inspect'):
            with self.assertRaises(ValueError):
                authorize_action(d, act)
        (d / 'reports').mkdir(); (d / 'reports' / 'x.json').write_text('{}')  # runtime output allowed
        self.assertEqual(R.check(d)['failures'], [])

    def test_records_detect_tampering(self):
        from r6_pose_operator import verify_release, authorize_action
        d = self.copy('tamper'); self.install_records(d)
        f = d / 'r6.urdf'; f.write_text(f.read_text() + '<!-- x -->')
        self.assertTrue(any('records invalid' in x for x in R.check(d)['failures']))
        with self.assertRaises(ValueError):
            verify_release(d)
        d = self.copy('tamper2'); self.install_records(d)
        m = d / 'manifest.json'; m.write_text(m.read_text().replace('"deploy_allowed": false', '"deploy_allowed": true'))
        self.assertTrue(any('records invalid' in x for x in R.check(d)['failures']))
        with self.assertRaises(ValueError):
            authorize_action(d, 'capture-move')

    def test_unlisted_file_rejected(self):
        d = self.copy('extra'); (d / 'extra.json').write_text('{}')
        self.assertTrue(any('SHA256SUMS' in x for x in R.check(d)['failures']))


if __name__ == '__main__':
    unittest.main()
