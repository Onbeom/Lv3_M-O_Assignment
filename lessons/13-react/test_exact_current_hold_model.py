import unittest
from exact_current_hold_model import HoldMock,PROOFS,ACKS

class HoldMockTest(unittest.TestCase):
    def model(self):return HoldMock({k:True for k in PROOFS},'mock-boot')
    def samples(self):return [dict(joint_ticks=[2547,692,3536,2510],gripper_tick=1612,wheel_torque=0,arm_torque=0) for _ in range(3)]
    def stage(self,m):
        m.prepare(self.samples(),'mock-boot',.01)
        for a in ACKS:m.acknowledge(a,True)
        m.confirm_goal_pipeline(m.target,m.grip,True,.01)
    def test_exact_ticks_no_float_roundtrip_and_no_wheel_event(self):
        m=self.model();self.stage(m);m.preview_arm_enable(m.target,m.grip,.01);m.acknowledge_arm_enable(True);m.observe(m.target,m.grip,0,1,.01)
        self.assertEqual(m.target,[2547,692,3536,2510]);self.assertFalse(m.hardware_execution_allowed)
        self.assertNotIn('WOULD_ENABLE_WHEELS',[x[0] for x in m.trace])
    def test_missing_evidence_prevents_staging(self):
        m=HoldMock({},'mock-boot')
        with self.assertRaises(ValueError):m.prepare(self.samples(),'mock-boot',.01)
        self.assertFalse(m.trace[:-1]);self.assertFalse(m.on_may_have_happened)
    def test_stale_prevents_prepare(self):
        with self.assertRaises(ValueError):self.model().prepare(self.samples(),'mock-boot',.3)
    def test_uncertain_staging_cannot_enable(self):
        m=self.model();m.prepare(self.samples(),'mock-boot',.01)
        with self.assertRaises(ValueError):m.acknowledge('arm_commit',False)
        self.assertFalse(m.on_may_have_happened)
    def test_changed_pose_prevents_on(self):
        m=self.model();self.stage(m)
        with self.assertRaises(ValueError):m.preview_arm_enable([2548,692,3536,2510],m.grip,.01)
        self.assertFalse(m.on_may_have_happened)
    def test_uncertain_on_does_not_claim_off(self):
        m=self.model();self.stage(m);m.preview_arm_enable(m.target,m.grip,.01)
        with self.assertRaises(ValueError):m.acknowledge_arm_enable(False)
        self.assertEqual(m.state,'UNKNOWN_REQUIRES_REVIEWED_STOP')
    def test_dropout_after_on_latches_unknown(self):
        m=self.model();self.stage(m);m.preview_arm_enable(m.target,m.grip,.01);m.acknowledge_arm_enable(True)
        with self.assertRaises(ValueError):m.observe(m.target,m.grip,0,1,1.)
        self.assertEqual(m.state,'UNKNOWN_REQUIRES_REVIEWED_STOP')
    def test_close_after_on_never_claims_off(self):
        m=self.model();self.stage(m);m.preview_arm_enable(m.target,m.grip,.01);m.close();self.assertEqual(m.state,'UNKNOWN_REQUIRES_REVIEWED_STOP')
    def test_mailbox_ack_alone_does_not_prove_commit(self):
        m=self.model();m.prepare(self.samples(),'mock-boot',.01)
        for a in ACKS:m.acknowledge(a,True)
        with self.assertRaises(ValueError):m.confirm_goal_pipeline(m.target,m.grip,False,.01)
        self.assertFalse(m.on_may_have_happened)
    def test_changed_gripper_blocks_on(self):
        m=self.model();self.stage(m)
        with self.assertRaises(ValueError):m.preview_arm_enable(m.target,m.grip+1,.01)
        self.assertFalse(m.on_may_have_happened)
    def test_noninteger_feedback_blocks_on(self):
        m=self.model();self.stage(m)
        with self.assertRaises(ValueError):m.preview_arm_enable([float(x) for x in m.target],m.grip,.01)
        self.assertFalse(m.on_may_have_happened)
    def test_wheel_torque_on_latches_fault(self):
        m=self.model();self.stage(m);m.preview_arm_enable(m.target,m.grip,.01);m.acknowledge_arm_enable(True)
        with self.assertRaises(ValueError):m.observe(m.target,m.grip,1,1,.01)
        self.assertEqual(m.state,'UNKNOWN_REQUIRES_REVIEWED_STOP')

if __name__=='__main__':unittest.main()
