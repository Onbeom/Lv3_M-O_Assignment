import unittest
from arm_generation_test import source_stamp
from pi_arm_status_producer_test import stamp_body
class Generation(unittest.TestCase):
    def body(self):return dict(status_seq=5,joint_age_s=.01,grip_age_s=.02)
    def test_headerless_blocked(self):
        with self.assertRaises(ValueError):source_stamp(self.body(),'boot','sha')
    def test_dds_delay_preserved(self):
        d=stamp_body(self.body(),7.,'boot','sha');st,seq=source_stamp(d,'boot','sha')
        self.assertAlmostEqual(10.-st,3.02);self.assertEqual(seq,5)
    def test_source_callback_time_before_age_conservative(self):
        d=stamp_body(self.body(),7.,'boot','sha');st,_=source_stamp(d,'boot','sha')
        self.assertLessEqual(st,7.-.01)
    def test_foreign_producer_blocked(self):
        d=stamp_body(self.body(),7.,'boot','other')
        with self.assertRaises(ValueError):source_stamp(d,'boot','sha')
    def test_source_sequence_binding(self):
        d=stamp_body(self.body(),7.,'boot','sha');d['status_seq']=6
        with self.assertRaises(ValueError):source_stamp(d,'boot','sha')
    def test_deep_independent_stamping(self):
        b=self.body();b['raw']=[1,2];d=stamp_body(b,7.,'boot','sha');b['raw'][0]=99;self.assertEqual(d['raw'][0],1)
if __name__=='__main__':unittest.main()
