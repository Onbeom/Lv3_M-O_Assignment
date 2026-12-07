"""Actual R6 executor AST under a fake Node. No ROS import, scheduling or motor output."""
import ast
import json
from pathlib import Path
from types import SimpleNamespace as NS
import tempfile
import unittest
import copy
from unittest.mock import patch

class Publisher:
    def __init__(self):self.sent=[]
    def publish(self,message):self.sent.append(message)
class Node:
    overrides={};now=10.
    def __init__(self,name):self.params={};self.pub={};self.logs=[]
    def declare_parameter(self,key,value):self.params[key]=self.overrides.get(key,value)
    def get_parameter(self,key):return NS(value=self.params[key])
    def create_publisher(self,typ,topic,qos):self.pub[topic]=Publisher();return self.pub[topic]
    def create_subscription(self,*args):return None
    def create_timer(self,*args):return None
    def get_clock(self):return NS(now=lambda:NS(nanoseconds=int(self.now*1e9)))
    def get_logger(self):return NS(info=lambda text:self.logs.append(text),warning=lambda text:self.logs.append(text))


def load(path):
    source=Path(__file__).with_name('pi_arm_exec.py');tree=ast.parse(source.read_text())
    roots=('rclpy','builtin_interfaces','std_msgs','sensor_msgs','trajectory_msgs')
    tree.body=[n for n in tree.body if not (isinstance(n,ast.Import) and any(a.name.split('.')[0] in roots for a in n.names)) and not (isinstance(n,ast.ImportFrom) and n.module.split('.')[0] in roots)]
    env={'__name__':'arm_fixture','Node':Node,'Duration':lambda **k:NS(**k),'String':lambda **k:NS(**k),
         'JointState':object,'JointTrajectory':lambda **k:NS(**k),'JointTrajectoryPoint':lambda **k:NS(**k)}
    exec(compile(tree,str(source),'exec'),env);env['POSES_FILE']=str(path);env['time']=NS(monotonic=lambda:Node.now)
    return env

class R6ExecutorTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.file=Path(self.tmp.name)/'poses.json';Node.now=10.;Node.overrides={}
        self.saved=dict(_j1_front=.1,_offsets=[.2,0.,-.1],home=[0.,0.,0.,0.],ready=[0.,0.,0.,0.],reach=[0.,0.,0.,0.]);self.file.write_text(json.dumps(self.saved))
        self.env=load(self.file)
    def tearDown(self):self.tmp.cleanup()
    def node(self,enabled=True,saved=True):
        Node.overrides={'motion_enabled':enabled,'calibration_confirmed':enabled}
        if not saved:self.file.unlink()
        n=self.env['PiArmExec']();self.observe(n)
        if n.off is not None:
            import hashlib
            from orbit_capture_contract import VERIFIED
            data=dict(schema='r6_orbit_capture_v3',frame_profile='r6-logical-v2',offsets=n.off,
                capture_pose_logical=[-o for o in n.off],joint1_logical_range=[-2.7,2.7],capture_gripper_m=0.,**dict.fromkeys(VERIFIED,True))
            path=Path(self.tmp.name)/'fixture_capture.json';path.write_text(json.dumps(data))
            n.params.update(orbit_profile_file=str(path),orbit_profile_sha256=hashlib.sha256(path.read_bytes()).hexdigest())
        return n
    def observe(self,n,q=(0.,0.,0.,0.),grip=0.):n.on_js(NS(name=['joint1','joint2','joint3','joint4','gripper_left_joint'],position=[*q,grip]))
    def send(self,n,action,**fields):n.on_task(NS(data=json.dumps(dict(action=action,**fields))))
    def arm(self,n):return n.arm_pub.sent
    def test_startup_has_no_arm_or_gripper_output(self):
        n=self.node();self.assertEqual(self.arm(n),[]);self.assertEqual(n.grip_pub.sent,[]);n.startup_home();self.assertEqual(self.arm(n),[])
        Node.overrides={'auto_home':True,'motion_enabled':True,'calibration_confirmed':True};n=self.env['PiArmExec']();self.observe(n);n.startup_home();self.send(n,'home');self.assertEqual(self.arm(n),[])
    def test_default_motion_is_disabled(self):
        n=self.node(False);self.send(n,'home');self.send(n,'open');self.assertEqual(self.arm(n),[]);self.assertEqual(n.grip_pub.sent,[])
    def test_fresh_arm_cannot_authorize_stale_or_missing_gripper(self):
        for missing in (False,True):
            n=self.node();Node.now+=1.
            n.on_js(NS(name=['joint1','joint2','joint3','joint4'],position=[0.]*4))
            if missing:n.grip_received=None;n.gripper=None
            for action in ('open','close','grip'):self.send(n,action,value=.005)
            self.assertEqual(n.grip_pub.sent,[])
    def test_failed_profile_save_preserves_disk_and_active_state(self):
        for action,fields in [('set_front',{}),('set_zero',{}),('clear_zero',{}),('save',{'name':'new_pose'})]:
            n=self.node();self.observe(n,[.5,.3,-.1,.1]);before=self.file.read_bytes()
            saved=copy.deepcopy(n.saved);active=copy.deepcopy(n.profile)
            with patch.dict(self.env,save_file=lambda data:(_ for _ in ()).throw(OSError('disk failure'))):self.send(n,action,**fields)
            self.assertEqual(self.file.read_bytes(),before);self.assertEqual(n.saved,saved)
            self.assertEqual(n.profile,active);self.assertFalse(n.profile_changed)
            self.assertIn('disk failure',n.fault)
    def test_successful_profile_save_revokes_approval_until_reviewed_restart(self):
        for action,fields in [('set_front',{}),('set_zero',{}),('clear_zero',{}),('save',{'name':'new_pose'})]:
            n=self.node();self.observe(n,[.5,.3,-.1,.1]);self.send(n,action,**fields)
            self.assertEqual(json.loads(self.file.read_text()),n.saved);self.assertTrue(n.profile_changed)
            self.send(n,'joints',value=[0.,0.,0.,0.]);self.send(n,'open')
            self.assertEqual(self.arm(n),[]);self.assertEqual(n.grip_pub.sent,[])
            n.pub_status();status=json.loads(n.status_pub.sent[-1].data)
            self.assertTrue(status['calibration_invalidated']);self.assertFalse(status['motion_ready'])
            self.send(n,'stop');self.assertEqual(len(self.arm(n)),1)
            self.file.write_text(json.dumps(self.saved))
    def test_outside_current_cannot_recover_but_stop_holds_exactly(self):
        n=self.node();q=[.75,-.97,1.348,.333];self.observe(n,q)
        self.send(n,'joints',value=[-.1,-.2,0.,.1]);self.assertEqual(self.arm(n),[])
        self.send(n,'stop');self.assertEqual(self.arm(n)[-1].points[0].positions,q);self.assertEqual(n.grip_pub.sent[-1].points[0].positions,[0.])
    def test_no_offsets_does_not_fall_back_to_zero(self):
        n=self.node(saved=False);self.send(n,'joints',value=[0.,0.,0.,0.]);self.assertIsNone(n.off);self.assertEqual(self.arm(n),[])
        self.send(n,'stop');self.assertEqual(len(self.arm(n)),1)
    def test_invalid_targets_and_fake_stop_label_do_not_bypass(self):
        n=self.node()
        for value in ([0,0,0],[0,0,float('nan'),0],['0',0,0,0],[True,0,0,0],[0,0,1.,0]):self.send(n,'joints',value=value,label='stopped',hold=True)
        self.assertEqual(self.arm(n),[])
    def test_stale_state_blocks_new_motion_and_does_not_fake_hold(self):
        n=self.node();Node.now+=1.;self.send(n,'home');self.assertEqual(self.arm(n),[]);self.send(n,'stop');self.assertEqual(self.arm(n),[]);self.assertIn('do not claim stopped',n.fault)
    def test_logical_conversion_and_ready_yaw(self):
        n=self.node();self.send(n,'joints',value=[0.,0.,0.,0.]);self.assertEqual(self.arm(n)[-1].points[0].positions,[.1,.2,0.,-.1])
        self.observe(n,[.5,0,0,0]);self.send(n,'ready');self.assertEqual(self.arm(n)[-1].points[0].positions[0],.5)
    def test_invalid_saved_home_has_no_fallback(self):
        self.saved['home']=[0,-1,.7,.3];self.file.write_text(json.dumps(self.saved));n=self.node();self.assertNotIn('home',n.poses);self.send(n,'home');self.assertEqual(self.arm(n),[])
    def test_gripper_and_jog_input_reject_without_clamping(self):
        n=self.node()
        for value in (.02,-.02,'0.01',float('inf')):self.send(n,'grip',value=value)
        self.send(n,'jog',joint=True,value=5);self.send(n,'left',value=46);self.assertEqual(self.arm(n),[]);self.assertEqual(n.grip_pub.sent,[])
    def test_current_outside_cannot_be_saved_as_safe_pose(self):
        n=self.node();before=self.file.read_bytes();self.observe(n,[0,0,.4,0]);self.send(n,'save',name='new_pose');self.assertEqual(self.file.read_bytes(),before)
    def test_status_exposes_gate_and_raw_problem(self):
        n=self.node();self.observe(n,[0,0,.4,0]);n.pub_status();status=json.loads(n.status_pub.sent[-1].data)
        self.assertFalse(status['motion_ready']);self.assertFalse(status['current_within_limits']);self.assertEqual(status['limits_profile'],'r6-logical-v2')
    def test_invalid_profile_speed_no_output(self):
        n=self.node();n.params['profile_vel']=0;self.send(n,'home');self.assertEqual(self.arm(n),[])
    def test_malformed_joint_state_does_not_refresh(self):
        n=self.node();stamp=n.joint_received;Node.now+=1;n.on_js(NS(name=['joint1']*5,position=[0]*5));self.assertEqual(n.joint_received,stamp);self.send(n,'home');self.assertEqual(self.arm(n),[])
    def test_launcher_disables_startup_and_motion(self):
        source=Path(__file__).with_name('pi_all.launch.py').read_text();tree=ast.parse(source)
        calls=[n for n in ast.walk(tree) if isinstance(n,ast.Call) and isinstance(n.func,ast.Name) and n.func.id=='script' and n.args and isinstance(n.args[0],ast.Constant) and n.args[0].value=='pi_arm_exec.py']
        values=[x.value for x in calls[0].args if isinstance(x,ast.Constant)]
        self.assertIn('auto_home:=false',values)
        declarations={n.args[0].value:next((k.value.value for k in n.keywords if k.arg=='default_value' and isinstance(k.value,ast.Constant)),None) for n in ast.walk(tree) if isinstance(n,ast.Call) and isinstance(n.func,ast.Name) and n.func.id=='DeclareLaunchArgument' and n.args}
        self.assertEqual(declarations['arm_motion_enabled'],'false');self.assertEqual(declarations['calibration_confirmed'],'false')
        lists=[x for x in calls[0].args if isinstance(x,ast.List)]
        forwarded={x.elts[0].value:x.elts[1].args[0].value for x in lists}
        self.assertEqual(forwarded,{'motion_enabled:=':'arm_motion_enabled','calibration_confirmed:=':'calibration_confirmed','orbit_profile_file:="':'orbit_profile_file','orbit_profile_sha256:="':'orbit_profile_sha256'})

if __name__=='__main__':unittest.main()
