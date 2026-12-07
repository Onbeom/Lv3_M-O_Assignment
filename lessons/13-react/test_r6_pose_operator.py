import contextlib,hashlib,io,json,tempfile,time,unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
from r6_pose_operator import classify_snapshot,verify_sdk,consume_budget,authorize_action,main
OFF=[.7563,.0245,.6243,.0276]
def reading(bad=False):
    raw=list(OFF)
    if bad:raw[2]+=.7
    return dict(status='read_complete',samples=[dict(raw_joints=raw,gripper_m=0.,wheel_torque=0,arm_torque=0,received_monotonic=time.monotonic()) for _ in range(3)])
class OperatorTests(unittest.TestCase):
    def test_bounds_are_diagnostic_not_pose_or_path_certification(self):
        self.assertTrue(classify_snapshot(reading(),OFF)['bounds_pass']);self.assertFalse(classify_snapshot(reading(True),OFF)['bounds_pass'])
        self.assertFalse(classify_snapshot(reading(),OFF)['pose_or_path_certified'])
    def test_sdk_fingerprint_change_is_not_ignored(self):
        with tempfile.TemporaryDirectory() as t:
            root=Path(t);p=root/'sdk.py';p.write_text('known');record=root/'record.json';record.write_text(json.dumps({str(p):hashlib.sha256(p.read_bytes()).hexdigest()}))
            verify_sdk(record);p.write_text('changed')
            with self.assertRaises(ValueError):verify_sdk(record)
    def test_action_receipt_is_scoped_to_manifest_and_operation(self):
        with tempfile.TemporaryDirectory() as t:
            root=Path(t);m=root/'manifest.json';m.write_text('{}');receipt=root/'operation_approval.json'
            with self.assertRaises(OSError):authorize_action(root,'release')
            receipt.write_text(json.dumps(dict(manifest_sha256=hashlib.sha256(m.read_bytes()).hexdigest(),approved_actions=['snapshot'],review_turn='fixture-only')))
            authorize_action(root,'snapshot')
            with self.assertRaises(ValueError):authorize_action(root,'release')
            m.write_text('{"changed":true}')
            with self.assertRaises(ValueError):authorize_action(root,'snapshot')
    def test_per_boot_budget_limits_reads_and_release(self):
        with tempfile.TemporaryDirectory() as t:
            for _ in range(6):consume_budget(t,'snapshot','bootA')
            with self.assertRaises(RuntimeError):consume_budget(t,'snapshot','bootA')
            consume_budget(t,'release','bootA')
            with self.assertRaises(RuntimeError):consume_budget(t,'release','bootA')
            self.assertEqual(consume_budget(t,'snapshot','bootB')['read'],1)
    def test_start_never_executes_launch_for_outside_pose_and_keeps_motion_disabled(self):
        for bad in (True,False):
            with tempfile.TemporaryDirectory() as t:
                root=Path(t)
                for name in ('turtlebot3_manipulation_description','turtlebot3_manipulation_bringup'):
                    path=root/'install'/name/'local_setup.bash';path.parent.mkdir(parents=True);path.write_text('')
                with contextlib.ExitStack() as stack:
                    for name,value in [('verify_release',{}),('idle_robot',None),('verify_sdk',{}),('read_profile',(OFF,'sha')),('consume_budget',{'read':1}),('authorize_action',{}),('verify_overlay',({'PATH':'fixture'},{'path':'fixture'}))]:stack.enter_context(patch('r6_pose_operator.'+name,return_value=value))
                    stack.enter_context(patch.dict('sys.modules',{'dynamixel_sdk':NS()}));stack.enter_context(patch('r6_pose_operator.run_device_worker',return_value=reading(bad)))
                    stack.enter_context(patch('builtins.input',return_value='HOLD'));launch=stack.enter_context(patch('r6_pose_operator.os.execvpe',side_effect=RuntimeError('EXEC_SENTINEL')))
                    stack.enter_context(patch.dict('os.environ',{'SSH_CONNECTION':'10.2.150.184 1234 10.2.150.169 22'}))
                    with contextlib.redirect_stdout(io.StringIO()):
                        with self.assertRaises(RuntimeError):main(['start-inspect','--overlay',str(root),'--out',str(root/'receipt.json')])
                    if bad:launch.assert_not_called()
                    else:
                        args=launch.call_args.args;self.assertIn('arm_motion_enabled:=false',args[1]);self.assertIn('calibration_confirmed:=false',args[1]);self.assertEqual(args[2]['ROS_STATIC_PEERS'],'10.2.150.184')
                    self.assertTrue((root/'receipt.json').is_file())
if __name__=='__main__':unittest.main()
