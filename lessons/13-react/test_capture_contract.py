import copy,hashlib,json,tempfile,unittest
from pathlib import Path
from orbit_capture_contract import CaptureContract,VERIFIED
import test_pi_arm_r6 as arm_fixture
from types import SimpleNamespace as NS


def certificate():return dict(schema='r6_orbit_capture_v3',frame_profile='r6-logical-v2',offsets=[0.]*4,capture_pose_logical=[0.]*4,joint1_logical_range=[-1.7,1.7],capture_gripper_m=0.,**dict.fromkeys(VERIFIED,True))
class ContractTests(unittest.TestCase):
    def test_named_pick_poses_not_needed_but_capture_pose_and_range_are(self):
        c=CaptureContract(certificate());self.assertEqual(c.validate([1.,0,0,0],[0.]*4,0.),[1.,0.,0.,0.])
        for raw,grip in [([1.8,0,0,0],0.),([0,.02,0,0],0.),([0,0,0,0],.002)]:
            with self.assertRaises(ValueError):c.validate(raw,[0.]*4,grip)
        for field in ('capture_pose_logical','joint1_logical_range','capture_gripper_m'):
            d=certificate();d.pop(field)
            with self.assertRaises(ValueError):CaptureContract(d)
    def test_unverified_changed_offsets_and_invalid_pose_fail(self):
        for field in VERIFIED:
            d=certificate();d[field]=False
            with self.assertRaises(ValueError):CaptureContract(d)
        c=CaptureContract(certificate())
        with self.assertRaises(ValueError):c.validate([0.]*4,[.1,0,0,0],0.)
        d=certificate();d['capture_pose_logical']=[0,0,.3,0]
        with self.assertRaises(ValueError):CaptureContract(d)
class PiCaptureAdmissionTests(unittest.TestCase):
    def setUp(self):self.f=arm_fixture.R6ExecutorTests();self.f.setUp()
    def tearDown(self):self.f.tearDown()
    def test_capture_ready_without_ready_reach_and_pick_stays_blocked(self):
        self.f.saved={k:v for k,v in self.f.saved.items() if k.startswith('_')};self.f.file.write_text(json.dumps(self.f.saved));n=self.f.node()
        n.pub_status();s=json.loads(n.status_pub.sent[-1].data);self.assertTrue(s['orbit_ready']);self.assertFalse(s['motion_ready'])
        self.f.send(n,'orbit_probe',session='1234567890abcdef',seq=0);self.assertEqual(n.orbit_ack['phase'],'probe');self.assertEqual(n.arm_pub.sent,[])
    def test_actual_pi_path_rejects_non_yaw_and_changed_certificate(self):
        n=self.f.node();self.f.send(n,'orbit_probe',session='1234567890abcdef',seq=0)
        self.f.send(n,'orbit_joints',session='1234567890abcdef',seq=1,value=[-.1,-.195,0,.1])
        self.assertIsNone(n.orbit.session);self.assertNotEqual(n.orbit_ack['phase'],'accepted')
        n=self.f.node();path=Path(n.params['orbit_profile_file']);path.write_text(path.read_text()+' ')
        self.f.send(n,'orbit_probe',session='fedcba0987654321',seq=0);self.assertEqual(n.orbit_ack['phase'],'rejected')
if __name__=='__main__':unittest.main()
