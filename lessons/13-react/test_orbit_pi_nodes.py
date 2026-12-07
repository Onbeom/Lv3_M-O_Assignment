import ast
import json
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
import test_pi_arm_r6 as arm_fixture
Node=arm_fixture.Node

S='0123456789abcdef'
def pkt(action,seq,**kw):return dict(action=action,session=S,seq=seq,lease_s=.3,**kw)
def base_node():
    class BaseNode(Node):
        def create_publisher(self,*args):return arm_fixture.Publisher()
        def get_logger(self):return NS(info=lambda *a,**k:None,warning=lambda *a,**k:None,error=lambda *a,**k:None)
    tree=ast.parse(Path(__file__).with_name('pi_exec_cont.py').read_text())
    roots=('rclpy','std_msgs','sensor_msgs','geometry_msgs')
    tree.body=[n for n in tree.body if not (isinstance(n,ast.Import) and any(a.name.split('.')[0] in roots for a in n.names)) and not (isinstance(n,ast.ImportFrom) and n.module.split('.')[0] in roots)]
    env={'__name__':'base_fixture','Node':BaseNode,'String':lambda **k:NS(**k),'LaserScan':object,'qos_profile_sensor_data':None,
         'TwistStamped':lambda:NS(header=NS(stamp=None,frame_id=None),twist=NS(linear=NS(x=0.),angular=NS(z=0.)))}
    exec(compile(tree,'pi_exec_cont.py','exec'),env);env['time']=NS(monotonic=lambda:Node.now)
    n=env['PiExecCont']();n.get_clock=lambda:NS(now=lambda:NS(nanoseconds=int(Node.now*1e9),to_msg=lambda:None))
    n.orbit_scan_received=Node.now;n.scan_ns=int(Node.now*1e9)
    return n
class PiOrbitTests(unittest.TestCase):
    def setUp(self):self.fixture=arm_fixture.R6ExecutorTests();self.fixture.setUp()
    def tearDown(self):self.fixture.tearDown()
    def send(self,n,d):n.on_task(NS(data=json.dumps(d)))
    def test_base_probe_zero_output_expiration_zeroes_both_and_replay_blocks(self):
        n=base_node();self.send(n,pkt('orbit_probe',0));self.assertEqual(n.pub.sent,[])
        self.send(n,pkt('orbit_twist',1,vx=.04,wz=.15));n.loop();self.assertGreater(n.wz,0)
        Node.now+=.31;n.loop();self.assertEqual((n.vx,n.wz),(0.,0.));self.assertIsNone(n.orbit.session)
        self.send(n,pkt('orbit_probe',2));self.assertIsNone(n.orbit.session)
    def test_base_stale_scan_rotation_only_blocks_and_external_overwrites(self):
        n=base_node();self.send(n,pkt('orbit_probe',0));Node.now+=.31
        self.send(n,pkt('orbit_twist',1,vx=0.,wz=.1));self.assertEqual(n.mode,'idle');self.assertEqual(n.wz,0)
        Node.now=10.;n=base_node();self.send(n,pkt('orbit_probe',0));self.send(n,pkt('orbit_twist',1,vx=.02,wz=.1))
        self.send(n,dict(action='left',value=10,then='stop'));self.assertEqual(n.mode,'turn');self.assertIsNone(n.orbit.session)
        self.send(n,pkt('orbit_twist',2,vx=.02,wz=.1));self.assertEqual(n.mode,'turn')
    def test_arm_probe_does_not_move_and_measured_settling_required(self):
        n=self.fixture.node();self.send(n,pkt('orbit_probe',0));self.assertEqual(n.arm_pub.sent,[])
        self.send(n,pkt('orbit_joints',1,value=[-.1,-.2,0.,.1]));n.orbit_tick()
        self.assertNotEqual(n.orbit_ack['phase'],'reached')
        for seq in range(2,9):
            Node.now+=.05;self.fixture.observe(n);self.send(n,pkt('orbit_keepalive',seq));n.orbit_tick()
        self.assertEqual(n.orbit_ack['phase'],'reached');self.assertEqual(n.orbit_ack['target_seq'],1)
    def test_operator_pose_ignores_saved_pose_and_keeps_present_non_yaw(self):
        import hashlib
        from test_capture_contract_v5 import v5_profile,B
        from arm_frames import motor
        n=self.fixture.node();q=list(B);q[1]+=.02;q[2]+=.02
        raw=motor(q,n.off);self.fixture.observe(n,raw)
        p=v5_profile(offsets=n.off,scene_check_mode='operator_observed',target_measurement_verified=True)
        path=Path(self.fixture.tmp.name)/'operator_capture.json';path.write_text(json.dumps(p))
        n.params.update(orbit_profile_file=str(path),orbit_profile_sha256=hashlib.sha256(path.read_bytes()).hexdigest())
        self.send(n,pkt('orbit_probe',0));self.assertEqual(n.arm_pub.sent,[])
        value=list(B);value[0]=q[0]+.01
        self.send(n,pkt('orbit_joints',1,value=value))
        self.assertEqual(n.orbit_ack['phase'],'accepted',n.orbit_ack)
        self.assertEqual(n.arm_pub.sent[-1].points[0].positions[1:],raw[1:])
    def test_arm_expired_packet_still_holds_and_latches(self):
        n=self.fixture.node();self.send(n,pkt('orbit_probe',0));self.send(n,pkt('orbit_joints',1,value=[-.1,-.2,0.,.1]));before=len(n.arm_pub.sent)
        Node.now+=.31;self.fixture.observe(n);self.send(n,pkt('orbit_keepalive',2))
        self.assertEqual(len(n.arm_pub.sent),before+1);self.assertIsNone(n.orbit.session)
        self.assertEqual(n.orbit_ack['phase'],'held_output')
    def test_arm_stale_feedback_is_not_claimed_stopped_or_reached(self):
        n=self.fixture.node();self.send(n,pkt('orbit_probe',0));Node.now+=.6;n.orbit_tick()
        self.assertEqual(n.orbit_ack['phase'],'hold_unavailable');self.assertEqual(n.arm_pub.sent,[])
if __name__=='__main__':unittest.main()
