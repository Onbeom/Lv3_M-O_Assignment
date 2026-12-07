from types import SimpleNamespace as NS
import unittest
from opencr_readonly import Registers,ALLOW,probe,tick_radian
class ReadTests(unittest.TestCase):
    def fake(self,fail=None):
        seen=[];time=[0];closed=[]
        class Port:
            def setBaudRate(self,v):seen.append(('baud',v));return fail!='open'
            def closePort(self):closed.append(True)
        class Packet:
            def readTxRx(self,port,id,address,length):
                seen.append(('read',id,address,length))
                if fail=='read':return [],-1,0
                if address==10:time[0]+=100
                value=time[0] if address==10 else 1 if address in (16,148) else 0 if address in (149,199) else 2048
                return list(int(value).to_bytes(length,'little')),0,0
        return NS(PortHandler=lambda device:Port(),PacketHandler=lambda version:Packet()),seen,closed
    def test_only_fixed_READs_no_actuator_writes_and_clock_evidence_limited(self):
        sdk,seen,closed=self.fake();result=probe(sdk,'fixture',users=lambda d:[],lock=lambda *a:None,sleep=lambda t:None)
        self.assertEqual(result['status'],'read_complete');self.assertEqual(len(result['samples']),3);self.assertTrue(closed)
        self.assertEqual({row[2:] for row in seen if row[0]=='read'},set(ALLOW.items()))
        self.assertTrue(all(row[1]==200 for row in seen if row[0]=='read'));self.assertFalse(result['motor_feedback_freshness_verified'])
    def test_disallowed_address_wrong_length_and_signed_conversion(self):
        sdk,seen,_=self.fake();r=Registers(None,sdk.PacketHandler(2.))
        for address,length in [(200,4),(199,4),(10,1),(True,1)]:
            with self.assertRaises(ValueError):r.read(address,length)
        self.assertEqual(seen,[]);self.assertAlmostEqual(tick_radian(0),-3.141592653589793)
        r.packet=NS(readTxRx=lambda *a:([255]*4,0,0));self.assertEqual(r.read(224,4),-1)
    def test_busy_open_read_and_cleanup_failures_never_return_zero_fallback(self):
        for fault in ('busy','open','read','unlock'):
            sdk,seen,closed=self.fake(fault)
            def lock(port,on):
                if fault=='unlock' and not on:raise OSError('unlock failed')
            if fault=='busy':
                with self.assertRaises(RuntimeError):probe(sdk,'fixture',users=lambda d:[123],lock=lock)
                self.assertEqual(seen,[]);continue
            result=probe(sdk,'fixture',users=lambda d:[],lock=lock,sleep=lambda t:None)
            self.assertEqual(result['status'],'failed');self.assertTrue(closed)
            if fault=='read':self.assertEqual(result['samples'],[])
if __name__=='__main__':unittest.main()
