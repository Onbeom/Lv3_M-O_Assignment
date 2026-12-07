import unittest
from evidence_protocol_test import Challenges
class Causal(unittest.TestCase):
    def setup_c(self):
        c=Challenges('boot','instance');q=c.request(10.)
        d=dict(**q,boot_id='boot',instance='instance',seq=1,sensors={k:dict(source_seq=1,age_s=.05,data={}) for k in ('odom','scan','joints','arm')})
        return c,d
    def test_roundtrip_included_in_expiry(self):
        c,d=self.setup_c();c.accept(d,10.1);self.assertAlmostEqual(c.deadline,10.25);c.current(10.25)
        with self.assertRaises(ValueError):c.current(10.25001)
    def test_late_response_locks(self):
        c,d=self.setup_c()
        with self.assertRaises(ValueError):c.accept(d,10.16)
        self.assertTrue(c.locked)
    def test_boot_change_locks(self):
        c,d=self.setup_c();d['boot_id']='other'
        with self.assertRaises(ValueError):c.accept(d,10.01)
    def test_missing_sensor_locks(self):
        c,d=self.setup_c();del d['sensors']['joints']
        with self.assertRaises(ValueError):c.accept(d,10.01)
    def test_source_stale_even_fast_network(self):
        c,d=self.setup_c();d['sensors']['scan']['age_s']=.299
        with self.assertRaises(ValueError):c.accept(d,10.01)
    def test_replay_no_refresh(self):
        c,d=self.setup_c();c.accept(d,10.01)
        with self.assertRaises(ValueError):c.accept(d,10.02)
        self.assertTrue(c.locked)
    def test_nonfinite_rejected(self):
        c,d=self.setup_c();d['sensors']['odom']['age_s']=float('nan')
        with self.assertRaises(ValueError):c.accept(d,10.01)
    def test_source_mutation_does_not_change_snapshot(self):
        c,d=self.setup_c();d['sensors']['joints']['data']['position']=[1.,2.]
        returned=c.accept(d,10.01);d['sensors']['joints']['data']['position'][0]=99
        returned['sensors']['joints']['data']['position'][0]=88
        current=c.current(10.02);self.assertEqual(current['sensors']['joints']['data']['position'][0],1.)
        current['sensors']['joints']['data']['position'][0]=77
        self.assertEqual(c.current(10.03)['sensors']['joints']['data']['position'][0],1.)
    def test_backward_clock_rejected(self):
        c,d=self.setup_c();c.accept(d,10.01)
        with self.assertRaises(ValueError):c.current(10.)
if __name__=='__main__':unittest.main()
