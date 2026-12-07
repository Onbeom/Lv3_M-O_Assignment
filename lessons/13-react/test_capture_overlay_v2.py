"""Isolated capture overlay v2 (LIM_CAPTURE_V2 B-left + arm effort, artifacts/r6_capture_overlay_v2): URDF transform, real plugin on a fake OpenCR pty,
and the unfold -> capture bringup -> stop -> fold handover chain. PC only; no device, no Pi.
Stored pty results are used unless P3_PTY=1 (then the 4 pty cases are re-run, ~2 min)."""
import hashlib, json, os, struct, subprocess, sys, unittest
from pathlib import Path
import capture_limits as CL
import capture_limits_v2 as CL2
import r6_capture_move as M
import test_r6_capture_move as T

REPO = Path(__file__).resolve().parents[2]
OV = REPO / 'artifacts/r6_capture_overlay_v2'
V3 = REPO / 'artifacts/r6_overlay_candidate_v3'
import importlib.util  # load by path: test_capture_overlay.py (v1) also imports a module named capture_urdf
_spec = importlib.util.spec_from_file_location('capture_urdf_v2', OV / 'src/p3_capture_bringup/launch/capture_urdf.py')
CU = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(CU)
OFF = [.7563, .0245, .6243, .0276]
CASES = {'cap_ok': ('capture', '2.0893,-0.24853,1.73412,-0.77992'), 'cap_refuse': ('capture', '0.7639,-2.0801,2.2826,0.7087'),
         'orig_neg': ('orig', '2.0893,-0.24853,1.73412,-0.77992', '26'), 'handover': ('capture', 't:3410,1886,3178,1540'),
         'grip_refuse': ('capture', '2.0893,-0.24853,1.73412,-0.77992'),  # gripper 0.030 m > 0.019
         'twist': ('capture', '2.0893,-0.24853,1.73412,-0.77992', '40'), 'drift': ('capture', '2.0893,-0.24853,1.73412,-0.77992', '24')}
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
        self.assertEqual(CU.LIM_CAPTURE, [tuple(x) for x in CL2.LIM_CAPTURE_V2])
        self.assertEqual(CU.LIMITS_SHA256, CL.limits_sha(CL2.LIM_CAPTURE_V2)); self.assertEqual(CU.ENVELOPE_ID, CL2.ENVELOPE_ID_V2)
        from arm_frames import inside
        for q in (list(CL2.B_LEFT_LOGICAL), list(CL.READ3_LOGICAL), [0., 0., 0., 0.], [1.6, -.27, 1.11, -.81], [1.5, -.27, 1.11, -.81]):
            self.assertEqual(CU.raw_inside([a + o for a, o in zip(q, OFF)], OFF), inside(q, CL2.LIM_CAPTURE_V2))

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
        self.assertTrue(any('r6_capture_overlay_v2/install/p3_capture_hardware/lib/libp3_capture_hardware.so' in l for l in d['plugin_lines']))
        self.assertTrue(any('arm_controller' in l and 'active' in l and 'inactive' not in l for l in d['controllers']))
        self.assertTrue(any('arm torque kept ON' in l for l in d['plugin_lines']))
        self.assertTrue(any('joint order ok' in l for l in d['plugin_lines']), d['plugin_lines'])   # L3-16 (b)

    def test_c7_arm_effort_is_present_current_ma(self):
        d = summary('cap_ok')   # fake table 264..271 = 37,152,170,-40 units; wheels/gripper report 0
        vals = [float(x) for x in d['js_effort'].replace('[', ' ').replace(']', ' ').replace(',', ' ').replace('-', ' -').split() if x.strip('-').replace('.', '').isdigit()]
        for want in (99.53, 408.88, 457.3, -107.6):
            self.assertTrue(any(abs(v - want) < .05 for v in vals), (want, d['js_effort']))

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


class JointOrderSourceTests(unittest.TestCase):
    def test_on_init_checks_arm_joint_names(self):   # L3-16 (b): negative path is source-checked (URDF order fixed by xacro)
        src = (OV / 'src/p3_capture_hardware/src/turtlebot3_manipulation_system.cpp').read_text()
        i = src.index('P3_CAPTURE joint order'); j = src.index('joints_acceleration_[0]')
        self.assertLess(i, j)
        self.assertIn('{"joint1", "joint2", "joint3", "joint4"}', src)
        self.assertIn('return hardware_interface::CallbackReturn::ERROR;', src[i:j])


if __name__ == '__main__':
    unittest.main()
