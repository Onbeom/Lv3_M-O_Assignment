from pathlib import Path
import unittest
from arm_pose_audit import audit,source_defaults

class PoseAuditTests(unittest.TestCase):
    def defaults(self):return {'home':[0.,-1.,.7,.3],'ready':[0.,-.2,.2,.9],'reach':[0.,.3,.2,1.]} # historical classic fixture
    def saved(self):return dict(_j1_front=.7563,_offsets=[.0245,.6243,.0276])
    def test_historical_offsets_default_targets_are_unsafe(self):
        r=audit(self.saved(),self.defaults());self.assertFalse(r['may_execute'])
        self.assertIn('home_outside_R6_margin',r['issues']);self.assertIn('home_not_explicitly_saved',r['issues'])
        self.assertAlmostEqual(r['poses'][0]['conditional_raw'][2],1.3243)
        self.assertIsNone(r['poses'][1]['conditional_raw'][0])
    def test_missing_offsets_do_not_fall_back_to_zero(self):
        r=audit({},self.defaults());self.assertIn('missing_or_invalid_saved_offsets',r['issues']);self.assertIsNone(r['poses'][0]['conditional_raw'])
    def test_bad_saved_pose_fails_instead_of_clamping(self):
        for bad in ([0,0,0],['0',0,0,0],[True,0,0,0],[0,float('nan'),0,0]):
            s=self.saved();s['home']=bad
            with self.assertRaises(ValueError):audit(s,self.defaults())
    def test_ready_reach_keep_actual_raw_yaw(self):
        s=self.saved();s.update(home=[0,0,-.6243,0],ready=[0,0,-.6243,0],reach=[0,0,-.6243,0])
        r=audit(s,self.defaults(),current_raw=[.2,0,0,0],calibration_current=True,pose_path_verified=True)
        self.assertEqual(r['poses'][1]['conditional_raw'][0],.2);self.assertEqual(r['issues'],[])
        self.assertFalse(r['may_execute'])
    def test_current_raw_limit_violation_reported(self):
        self.assertIn('current_outside_calibrated_R6_or_motor_limits',audit(self.saved(),self.defaults(),[0,0,1.,0])['issues'])

    def test_current_R6_source_has_no_builtin_pose_fallback(self):
        self.assertEqual(source_defaults(Path(__file__).with_name('pi_arm_exec.py')), {})
        r=audit(self.saved(),{});self.assertTrue(all(p['logical'] is None for p in r['poses']));self.assertFalse(r['may_execute'])

if __name__=='__main__':unittest.main()
