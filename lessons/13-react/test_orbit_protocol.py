import unittest
from orbit_protocol import Lease,speeds

S='1234567890abcdef'
def packet(seq=0,session=S,**kw):return dict(session=session,seq=seq,**kw)
class LeaseTests(unittest.TestCase):
    def test_probe_then_unique_increasing_seq_and_dead_session(self):
        l=Lease();l.packet(packet(),10.,'probe');l.packet(packet(1),10.1,'motion')
        for d in (packet(1),packet(0),packet(2,session='fedcba0987654321')):
            with self.assertRaises(ValueError):l.packet(d,10.2,'motion')
        l.close('stop')
        with self.assertRaises(ValueError):l.packet(packet(3),10.2,'probe')
    def test_maximum_monotonic_lease_and_no_reactivation(self):
        for lease in (.31,0.,float('nan'),True,'0.3'):
            l=Lease();l.packet(packet(),0.,'probe')
            with self.assertRaises(ValueError):l.packet(packet(1,lease_s=lease),.1,'motion')
        l=Lease();l.packet(packet(),1.,'probe');self.assertTrue(l.expired(1.301))
        with self.assertRaises(ValueError):l.packet(packet(1),1.301,'motion')
        self.assertIsNone(l.session)
    def test_speed_strict_numbers_and_initial_limits(self):
        self.assertEqual(speeds(dict(vx=.04,wz=-.15)),(.04,-.15))
        for v,w in [(True,0),(0,'0'),(-.01,0),(.041,0),(0,.151),(0,float('nan'))]:
            with self.assertRaises(ValueError):speeds(dict(vx=v,wz=w))
if __name__=='__main__':unittest.main()
