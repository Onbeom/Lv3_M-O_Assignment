import unittest
from types import SimpleNamespace as NS
from orbit_capture_adapter import Coordinator

class Controller:
    def __init__(self):self.rig=NS(swept_clear=lambda *a:True)
    def update(self,s):return dict(state='model_command',joints=[0.]*4,vx=.02,wz=.1)
class AdapterTests(unittest.TestCase):
    def setUp(self):
        self.now=10.;self.sent=[];self.saved=[];self.clear=True;self.c=Controller()
        self.n=Coordinator(self.c,[0.]*4,lambda t,d:self.sent.append((t,d)),lambda s,c:self.saved.append(s),lambda:self.now,lambda s:self.clear,execute=True)
        self.sample=NS(time=1.,joints=[0.]*4,base_velocity=(0.,0.))
    def ack(self,source,phase,target_seq=None,session=None,seq=None):
        issued=sorted(self.n.issued[source]);previous=self.n.ack.get(source,({},0))[0]
        self.n.on_ack(source,dict(session=session or self.n.session,seq=issued[-1] if seq is None else seq,status_seq=previous.get('status_seq',0)+1,phase=phase,target_seq=target_seq),self.now)
    def begin(self):
        self.n.start();self.ack('base','probe');self.ack('arm','probe');self.n.update(self.sample)
    def step(self):self.now+=.05;self.sample.time+=.05
    def motions(self):return [d for _,d in self.sent if d['action']=='orbit_twist' and (d['vx'] or d['wz'])]
    def test_default_inspect_and_probe_have_no_motion(self):
        self.n.execute=False;self.n.start();self.assertEqual(self.sent,[])
        self.setUp();self.n.start();self.assertEqual([d['action'] for _,d in self.sent],['orbit_probe','orbit_probe'])
    def test_arm_must_reach_matching_target_before_wheels(self):
        self.begin();self.assertEqual(self.motions(),[])
        self.step();self.ack('base','applied');self.ack('arm','accepted');self.n.update(self.sample);self.assertEqual(self.motions(),[])
        self.step();self.ack('base','applied');self.ack('arm','reached',self.n.target_seq+100);self.n.update(self.sample);self.assertEqual(self.motions(),[])
        self.step();self.ack('base','applied');self.ack('arm','reached',self.n.target_seq);self.n.update(self.sample);self.assertEqual(len(self.motions()),1)
    def test_wrong_session_seq_and_replayed_ack_do_not_unlock(self):
        self.n.start();self.ack('base','probe',session='another_session16');self.ack('arm','probe',seq=999)
        self.n.update(self.sample);self.assertEqual(self.n.state,'probe')
        self.now+=.21;self.sample.time+=.21;self.n.update(self.sample);self.assertEqual(self.n.state,'stopped');self.assertEqual(self.motions(),[])
    def test_obstacle_on_final_check_cancellation_and_communication_stop(self):
        for fault in ('obstacle','cancel','disconnect','reverse'):
            self.setUp();self.begin();self.step();self.ack('base','applied');self.ack('arm','reached',self.n.target_seq)
            if fault=='obstacle':self.c.rig.swept_clear=lambda *a:False
            if fault=='cancel':
                def check(s):self.n.stop('external');return True
                self.n.clear_now=check
            if fault=='disconnect':self.now+=.3;self.sample.time+=.3
            if fault=='reverse':self.sample.time=0.
            self.n.update(self.sample);self.assertEqual(self.n.state,'stopped');self.assertEqual(self.motions(),[])
            count=len(self.sent);self.n.update(self.sample);self.assertEqual(len(self.sent),count)
    def test_old_ack_counter_cannot_refresh_freshness(self):
        self.n.start();self.ack('base','probe');old=dict(self.n.ack['base'][0]);self.now+=.1
        self.n.on_ack('base',old,self.now);self.assertEqual(self.n.ack['base'][1],10.)
if __name__=='__main__':unittest.main()
