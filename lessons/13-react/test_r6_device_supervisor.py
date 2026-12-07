import json,subprocess,tempfile,unittest
from pathlib import Path
from types import SimpleNamespace as NS
from r6_pose_operator import run_device_worker,GuardedPacket
class DeviceSupervisorTests(unittest.TestCase):
    def test_external_timeout_and_worker_result_cannot_allow_manual_after_timeout(self):
        for code in (0,124,137):
            with tempfile.TemporaryDirectory() as t:
                root=Path(t);seen={}
                class Child:
                    pid=424242
                    def wait(self,timeout):return code
                    def poll(self):return code
                def spawn(args,**kw):
                    seen.update(args=args,**kw);Path(args[-1]).write_text(json.dumps(dict(status='torque_off_confirmed',manual_reposition_allowed=True)));return Child()
                result=run_device_worker(root,'release',root/'one',popen=spawn)
                self.assertTrue(seen['start_new_session']);self.assertEqual(seen['args'][:5],['/usr/bin/timeout','--signal=TERM','--kill-after=2s','5s',seen['args'][4]])
                self.assertEqual(result['manual_reposition_allowed'],code==0);self.assertEqual(result['_supervisor']['timed_out'],code!=0)
    def test_sdk_swallowed_deadline_cannot_trigger_next_request(self):
        state={'cancelled':False};calls=[]
        class Packet:
            def write1ByteTxRx(self,*args):calls.append(args);state['cancelled']=True;return 0,0
            def readTxRx(self,*args):calls.append(args);return [0],0,0
        proxy=GuardedPacket(Packet(),'release',lambda:state['cancelled'])
        with self.assertRaises(TimeoutError):proxy.write1ByteTxRx(None,200,149,0)
        with self.assertRaises(TimeoutError):proxy.write1ByteTxRx(None,200,199,0)
        with self.assertRaises(TimeoutError):proxy.readTxRx(None,200,199,1)
        self.assertEqual(len(calls),1)
    def test_read_phase_and_wrong_address_or_on_value_never_write(self):
        packet=NS(write1ByteTxRx=lambda *a:self.fail('write reached SDK'))
        for action,address,value in [('snapshot',149,0),('release',200,0),('release',149,1),('release',199,True)]:
            with self.assertRaises(ValueError):GuardedPacket(packet,action,lambda:False).write1ByteTxRx(None,200,address,value)
if __name__=='__main__':unittest.main()
