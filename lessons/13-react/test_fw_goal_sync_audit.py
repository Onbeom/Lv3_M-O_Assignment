"""File-only tests for fw_goal_sync_audit.py (no device access)."""
import copy, hashlib, json, tempfile, unittest
from pathlib import Path
import fw_goal_sync_audit as A


class T(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.r = A.audit()

    def test_boot_on_is_after_init_and_effective_call(self):
        e = self.r['findings']['F1_boot_arm_torque_on']['evidence']
        boot_conn, boot_on = e['turtlebot3.cpp boot is_connected/set_torque(true)']
        self.assertLess(e['turtlebot3.cpp init call'], boot_conn)
        self.assertEqual(boot_on, boot_conn + 1)

    def test_on_activate_order(self):
        hb1, slp, setj, on, hb2 = self.r['findings']['F2_on_activate_goal_dropped']['evidence'][
            'PC on_activate heartbeat/sleep3s/set_joint_positions/torque ON/2nd heartbeat']
        self.assertTrue(hb1 < slp < setj < on < hb2)

    def test_commit_gate_text(self):
        code = ' '.join(self.r['findings']['F2_on_activate_goal_dropped']['code'])
        self.assertIn('get_connection_state_with_ros2_node() == true', code)
        self.assertIn('joint_goal_position_wr_joint = false', code)

    def test_no_reboot_and_read1_on(self):
        p = self.r['findings']['physical_consistency']
        self.assertTrue(p['opencr_no_reboot_between_reads'])
        first = p['observations'][0]
        self.assertLess(first['millis'][0], 120000)
        self.assertEqual(first['arm'], [1, 1, 1])
        self.assertFalse(self.r['hardware_execution_allowed'])

    def test_tampered_source_rejected(self):
        d = json.loads(A.SRC.read_text())
        bad = copy.deepcopy(d); bad['rows'][1]['text'] += '\n// x'
        with tempfile.TemporaryDirectory() as t:
            p = Path(t) / 's.json'; p.write_text(json.dumps(bad))
            with self.assertRaises(ValueError):
                A.load_sources(p)
            bad2 = copy.deepcopy(d); bad2['head'] = '0' * 40; p.write_text(json.dumps(bad2))
            with self.assertRaises(ValueError):
                A.load_sources(p)


if __name__ == '__main__':
    unittest.main()
