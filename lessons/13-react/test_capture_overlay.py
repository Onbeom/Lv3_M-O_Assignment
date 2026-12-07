"""Isolated capture overlay (artifacts/r6_capture_overlay_v1): URDF transform, real plugin on a fake OpenCR pty,
and the unfold -> capture bringup -> stop -> fold handover chain. PC only; no device, no Pi.
Stored pty results are used unless P3_PTY=1 (then the 4 pty cases are re-run, ~2 min)."""
import hashlib, json, os, struct, subprocess, sys, unittest
from pathlib import Path
import capture_limits as CL
import r6_capture_move as M
import test_r6_capture_move as T

REPO = Path(__file__).resolve().parents[2]
OV = REPO / 'artifacts/r6_capture_overlay_v1'
V3 = REPO / 'artifacts/r6_overlay_candidate_v3'
sys.path.insert(0, str(OV / 'src/p3_capture_bringup/launch'))
import capture_urdf as CU  # noqa: E402
OFF = [.7563, .0245, .6243, .0276]
CASES = {'cap_ok': ('capture', '0.83602,-0.79,0.29759,1.68278'), 'cap_refuse': ('capture', '0.7639,-2.0801,2.2826,0.7087'),
         'orig_neg': ('orig', '0.83602,-0.79,0.29759,1.68278', '26'), 'handover': ('capture', 't:2593,1533,2242,3145'),
         'grip_refuse': ('capture', '0.83602,-0.79,0.29759,1.68278'),  # gripper 0.030 m > 0.019
         'twist': ('capture', '0.83602,-0.79,0.29759,1.68278', '40'), 'drift': ('capture', '0.83602,-0.79,0.29759,1.68278', '24')}
ENV = {'twist': {'P3_ACTION': 'twist'}, 'drift': {'P3_DRIFT': '3,130,12'}, 'grip_refuse': {'P3_GRIPPER_TICK': '744'}}  # L3-04 (iii) conditions
INPUTS = [OV / 'install/p3_capture_hardware/lib/libp3_capture_hardware.so', OV / 'test/fake_opencr_pty.py', OV / 'test/twist_probe.py',
          OV / 'test/run_pty_case.sh', OV / 'install/p3_capture_bringup/share/p3_capture_bringup/launch/capture_robot.launch.py',
          OV / 'install/p3_capture_bringup/share/p3_capture_bringup/launch/capture_urdf.py']


def v3_urdf(mock=False):
    os.environ['AMENT_PREFIX_PATH'] = str(V3 / 'prefix') + ':' + os.environ.get('AMENT_PREFIX_PATH', '')
    import xacro
    return xacro.process_file(str(V3 / 'src/turtlebot3_manipulation_description/urdf/turtlebot3_manipulation.urdf.xacro'), mappings={
        'use_fake_hardware': str(mock).lower(), 'project3_cameras': 'true', 'opencr_port': '/dev/opencr',
        **{'arm_offset_j%d' % (i + 1): repr(o) for i, o in enumerate(OFF)}}).toxml()


def summary(case):
    if os.environ.get('P3_PTY') == '1' and case not in getattr(summary, 'done', set()):
        subprocess.run([str(OV / 'test/run_pty_case.sh'), case, *CASES[case]], env={**os.environ, **ENV.get(case, {})},
                       check=True, capture_output=True, timeout=180)
        summary.done = getattr(summary, 'done', set()) | {case}
    p = OV / ('test/out_%s/summary.json' % case)
    newest = max(x.stat().st_mtime for x in INPUTS if x.exists())
    if p.stat().st_mtime < newest:
        raise AssertionError('%s older than plugin/launch/fake: rerun with P3_PTY=1' % p)
    return json.loads(p.read_text())


class UrdfTransformTests(unittest.TestCase):
    def test_embedded_envelope_matches_capture_limits(self):
        self.assertEqual(CU.LIM_CAPTURE, [tuple(x) for x in CL.LIM_CAPTURE])
        self.assertEqual(CU.LIMITS_SHA256, CL.limits_sha()); self.assertEqual(CU.ENVELOPE_ID, CL.ENVELOPE_ID)
        for q in (list(CL.READ3_LOGICAL), [0., 0., 0., 0.], [.2, -.7, -.2, 1.7], [.3, -.7, -.2, 1.7]):
            self.assertEqual(CU.raw_inside([a + o for a, o in zip(q, OFF)], OFF), CL.capture_inside(q))

    def test_hardware_transform(self):
        src = v3_urdf()
        before = CU.describe(src)
        self.assertLess(before['joint3'][1], .3)   # overlay v3 effective q3 raw upper 0.25 (RESULT.md §7)
        out = CU.transform(src, OFF)
        want = CU.raw_limits(OFF)
        for (name, (a, b)), (wa, wb) in zip(sorted(CU.describe(out).items()), want):
            self.assertAlmostEqual(a, wa, 9); self.assertAlmostEqual(b, wb, 9)
        self.assertIn(CU.CAPTURE_PLUGIN, out); self.assertNotIn(CU.ORIG_PLUGIN, out)
        for k in CU.CAPTURE_PARAMS:
            self.assertEqual(out.count('name="%s"' % k), 1)
        self.assertIn('opencr_usb_port', out)
        with self.assertRaises(ValueError): CU.transform(out, OFF)                    # double application
        with self.assertRaises(ValueError): CU.transform(v3_urdf(mock=True), OFF)     # hardware needs OpenCR plugin
        for bad in ([.7563, .0245, .6243], [float('nan'), *OFF[1:]], [1, 2, 3, 4]):
            with self.assertRaises(ValueError): CU.transform(src, bad)
        self.assertIn('mock_components', CU.transform(v3_urdf(mock=True), OFF, hardware=False))

    def test_port_holders(self):
        m, s = os.openpty()
        try:
            self.assertIn(os.getpid(), CU.holders(os.ttyname(s)))
        finally:
            os.close(s)
        self.assertEqual(CU.holders('/nonexistent_p3'), [])
        os.close(m)


class PtyPluginTests(unittest.TestCase):
    def test_capture_stop_keeps_arm_torque(self):
        d = summary('cap_ok')
        self.assertNotIn(0, d['arm_torque_writes']); self.assertEqual(d['wheel_torque_writes'][-1], 0)
        self.assertEqual(d['end']['torque_joints'], 1); self.assertEqual(d['max_goal_dev_tick'], 0)
        self.assertTrue(any('r6_capture_overlay_v1/install/p3_capture_hardware/lib/libp3_capture_hardware.so' in l for l in d['plugin_lines']))
        self.assertTrue(any('arm_controller' in l and 'active' in l and 'inactive' not in l for l in d['controllers']))
        self.assertTrue(any('arm torque kept ON' in l for l in d['plugin_lines']))

    def test_outside_capture_refuses_without_arm_torque_off(self):
        d = summary('cap_refuse')
        self.assertEqual(d['arm_torque_writes'], []); self.assertEqual(d['goal_writes'], 0)
        self.assertTrue(any('Refuse activation' in l for l in d['plugin_lines']))
        self.assertFalse(any('arm_controller' in l and ' active' in l for l in d['controllers']))

    def test_negative_control_original_plugin_turns_arm_off(self):
        d = summary('orig_neg')
        self.assertIn(0, d['arm_torque_writes']); self.assertEqual(d['end']['torque_joints'], 0)


class EnforceLimitsTests(unittest.TestCase):
    """L3-04 (iii): enforce_command_limits=true must not clip orbit wheel speeds, and a small arm drift outside
    LIM_CAPTURE must only stop arm_controller (hardware active, no arm torque OFF, last goal held)."""
    def test_orbit_wheel_speeds_not_clipped(self):
        d = summary('twist')   # OpenCR cmd_velocity x100: .04 m/s -> 4, .15 rad/s -> 15
        self.assertTrue({(4, 0), (0, 15), (0, -15), (4, 15), (4, -15)} <= {tuple(x) for x in d['wheel_cmds']}, d['wheel_cmds'])
        self.assertTrue(any(l.startswith('diff_drive_controller') and ' active' in l for l in d['controllers']))
        self.assertNotIn(0, d['arm_torque_writes'])

    def test_gripper_outside_refuses_activation(self):
        d = summary('grip_refuse')
        self.assertTrue(any('Refuse activation: gripper_left_joint' in l for l in d['plugin_lines']), d['plugin_lines'])
        self.assertEqual(d['arm_torque_writes'], []); self.assertEqual(d['goal_writes'], 0)

    def test_drift_stops_only_arm_controller(self):
        d = summary('drift')
        self.assertEqual(d['drift'][0]['joint'], 3)
        st = {l.split()[0]: l.split()[-1] for l in d['controllers'] if l.strip() and not l.startswith('[')}
        self.assertNotEqual(st['arm_controller'], 'active')
        for k in ('diff_drive_controller', 'joint_state_broadcaster', 'imu_broadcaster'):
            self.assertEqual(st[k], 'active', st)
        self.assertNotIn(0, d['arm_torque_writes']); self.assertEqual(d['end']['torque_joints'], 1)
        L = [json.loads(x) for x in (OV / 'test/out_drift/fw.jsonl').read_text().splitlines()]
        i = next(k for k, x in enumerate(L) if x.get('event') == 'drift')
        after = {struct.unpack('<4i', bytes(x['data'][:16])) for x in L[i:] if x.get('addr') == 200}
        self.assertEqual(after, {tuple(L[0]['ticks'])})   # keeps re-sending the last good goal, never follows drift


@unittest.skip("C6: capture_read3_v1 plans retracted (r6_capture_move refuses them); handover chain now in test_capture_overlay_v2.py")
class HandoverChainTests(unittest.TestCase):
    """unfold (fake) -> capture bringup on the real plugin (pty) -> Ctrl+C -> fold preflight + fold on that state."""
    def firmware_after_bringup(self, torque=None):
        summary('handover')   # (re)run first, then read its firmware log
        L = [json.loads(x) for x in (OV / 'test/out_handover/fw.jsonl').read_text().splitlines()]
        tb = bytes(L[-1]['table']); c = T.Clock()
        present = list(struct.unpack('<4i', tb[224:240])); goal = list(struct.unpack('<4i', tb[200:216]))
        fw = T.FakeFirmware(c, present); fw.goal[:4] = goal
        fw.t.update({a: tb[a] for a in (14, 16, 148, 149, 199)}); fw.t[19] = tb[19]
        if torque is not None: fw.t[199] = torque
        return c, fw, tb

    def test_unfold_target_equals_bringup_start(self):
        p = T.plan(); _, _, tb = self.firmware_after_bringup()
        self.assertEqual(list(struct.unpack('<4i', tb[224:240])), p['target_ticks'])
        self.assertEqual(tb[15], 0); self.assertEqual(tb[199], 1)

    def test_fold_after_bringup_stop(self):
        c, fw, _ = self.firmware_after_bringup(); f = T.plan(T.FOLD_PATH)
        mv = M.Mover(M.Bus(None, fw, clock=c), f, OFF, clock=c, sleep=c.sleep); mv.run()
        self.assertTrue(all(abs(a - b) <= M.ARRIVE_TOL for a, b in zip(fw.pos[:4], f['target_ticks'])))

    def test_fold_refused_if_bringup_had_dropped_torque(self):
        c, fw, _ = self.firmware_after_bringup(torque=0); f = T.plan(T.FOLD_PATH)
        mv = M.Mover(M.Bus(None, fw, clock=c), f, OFF, clock=c, sleep=c.sleep)
        with self.assertRaises(M.Fault): mv.run()
        self.assertFalse(any(a in (220, 199) for _, a, _, _ in fw.log))


if __name__ == '__main__':
    unittest.main()
