import ast,json,math,tempfile
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from joint_frames_relay import RelayGuard
from r6_launch_guard import checked_setup

ROOT=Path(__file__).resolve().parents[2]
LAUNCH=ROOT/'artifacts/r6_overlay_candidate_v3/src/turtlebot3_manipulation_bringup/launch/robot.launch.py'
class LaunchFrameTests(unittest.TestCase):
    def setup_fn(self):
        tree=ast.parse(LAUNCH.read_text());node=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='frame_setup');env={'math':math}
        exec(compile(ast.Module(body=[node],type_ignores=[]),'launch_fixture','exec'),env);return env['frame_setup']
    def test_hardware_requires_explicit_offsets_schema_and_rsp_topic(self):
        fn=self.setup_fn();off=['.7563','.0245','.6243','.0276']
        self.assertEqual(fn('hardware',True,'r6-logical-v2',off,'/joint_states_urdf')[0],[.7563,.0245,.6243,.0276])
        for frame,values,topic in [('UNSET',off,'/joint_states_urdf'),('r6-logical-v2',['UNSET']*4,'/joint_states_urdf'),('r6-logical-v2',off,'/joint_states'),('r6-logical-v2',['100']*4,'/joint_states_urdf')]:
            with self.assertRaises(ValueError):fn('hardware',True,frame,values,topic)
        self.assertEqual(fn('mock',True,'nominal',['UNSET']*4,'UNSET')[0],[0.]*4)
        with self.assertRaises(ValueError):fn('mock',True,'UNSET',['UNSET']*4,'UNSET')
    def test_missing_profile_and_old_installed_support_fail_before_actions(self):
        with tempfile.TemporaryDirectory() as tmp:
            f=Path(tmp)/'poses.json';old=Path(tmp)/'robot.launch.py';old.write_text('pass\n')
            with self.assertRaises(OSError):checked_setup(f,LAUNCH)
            f.write_text(json.dumps(dict(_j1_front=.7563,_offsets=[.0245,.6243,.0276])))
            with self.assertRaises(ValueError):checked_setup(f,old)
            off,sha=checked_setup(f,LAUNCH);self.assertEqual(off[2],.6243);self.assertEqual(len(sha),64)
        tree=ast.parse((ROOT/'lessons/13-react/pi_all.launch.py').read_text());fn=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='generate_launch_description')
        calls=[n.func.id for line in fn.body for n in ast.walk(line) if isinstance(n,ast.Call) and isinstance(n.func,ast.Name)]
        self.assertLess(calls.index('checked_setup'),calls.index('IncludeLaunchDescription'))
    def msg(self,t):return NS(header=NS(stamp=NS(sec=int(t),nanosec=int((t-int(t))*1e9))),name=['joint1','joint2','joint3','joint4'],position=[.7563,.0245,.6243,.0276],velocity=[],effort=[])
    def test_changed_profile_and_reverse_stale_input_latch(self):
        for fault in ('profile','reverse','stale'):
            with tempfile.TemporaryDirectory() as tmp:
                f=Path(tmp)/'poses.json';f.write_text(json.dumps(dict(_j1_front=.7563,_offsets=[.0245,.6243,.0276])))
                g=RelayGuard(f);self.assertEqual(g.update(self.msg(1),1.).position,[0.]*4)
                if fault=='profile':f.write_text(json.dumps(dict(_j1_front=.8,_offsets=[.0245,.6243,.0276])))
                stamp=1. if fault=='reverse' else 1.1;now=2. if fault=='stale' else 1.1
                with self.assertRaises(ValueError):g.update(self.msg(stamp),now)
                with self.assertRaises(ValueError):g.update(self.msg(2.),2.)
    def test_only_rsp_remapped_and_original_feedback_unchanged(self):
        tree=ast.parse(LAUNCH.read_text());nodes=[n for n in ast.walk(tree) if isinstance(n,ast.Call) and isinstance(n.func,ast.Name) and n.func.id=='Node']
        remapped=[n for n in nodes if any(k.arg=='remappings' for k in n.keywords)]
        self.assertEqual(len(remapped),1);self.assertEqual(next(k.value.value for k in remapped[0].keywords if k.arg=='package'),'robot_state_publisher')
if __name__=='__main__':unittest.main()
