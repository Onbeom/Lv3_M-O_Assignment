from types import SimpleNamespace as NS
import unittest
from opencr_torque_release import release
class ReleaseTests(unittest.TestCase):
    def fake(self,fail=None):
        flags={149:1,199:1};calls=[];closed=[]
        class Port:
            def setBaudRate(self,v):return True
            def closePort(self):closed.append(True)
        class Packet:
            def readTxRx(self,p,id,a,n):return [flags[a]],0,0
            def write1ByteTxRx(self,p,id,a,value):
                calls.append((id,a,value))
                if fail==a:return -1,0
                flags[a]=value;return 0,0
        return NS(PortHandler=lambda dev:Port(),PacketHandler=lambda ver:Packet()),calls,closed
    def test_only_two_zero_writes_and_verified_off_allow_manual(self):
        sdk,calls,closed=self.fake();r=release(sdk,'fake',True,users=lambda d:[],lock=lambda *a:None)
        self.assertEqual(calls,[(200,149,0),(200,199,0)]);self.assertTrue(r['manual_reposition_allowed']);self.assertTrue(closed)
    def test_partial_failure_attempts_both_but_never_allows_manual(self):
        for address in (149,199):
            sdk,calls,closed=self.fake(address);r=release(sdk,'fake',True,users=lambda d:[],lock=lambda *a:None)
            self.assertEqual(len(calls),1 if address==149 else 2);self.assertFalse(r['manual_reposition_allowed']);self.assertEqual(r['status'],'partial_or_failed');self.assertTrue(closed)
    def test_deadline_during_first_write_never_sends_second_or_reads_flags_again(self):
        events=[]
        class Port:
            def setBaudRate(self,v):return True
            def closePort(self):events.append('close')
        class Packet:
            def readTxRx(self,p,id,a,n):events.append(('read',a));return [1],0,0
            def write1ByteTxRx(self,p,id,a,v):events.append(('write',a));raise TimeoutError('deadline')
        sdk=NS(PortHandler=lambda dev:Port(),PacketHandler=lambda v:Packet())
        r=release(sdk,'fake',True,users=lambda d:[],lock=lambda *a:None)
        self.assertEqual(events,[('read',149),('read',199),('write',149),'close'])
        self.assertFalse(r['manual_reposition_allowed']);self.assertEqual(len(r['writes']),1)
    def test_no_confirmation_or_busy_means_no_serial_operation(self):
        sdk,calls,closed=self.fake()
        with self.assertRaises(ValueError):release(sdk,'fake',False,users=lambda d:[],lock=lambda *a:None)
        with self.assertRaises(RuntimeError):release(sdk,'fake',True,users=lambda d:[42],lock=lambda *a:None)
        self.assertEqual(calls,[]);self.assertEqual(closed,[])
if __name__=='__main__':unittest.main()
