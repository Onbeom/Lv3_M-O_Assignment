import json,tempfile,time,unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
import numpy as np
import live_base_bridge_test as B
from evidence_protocol_test import Challenges
class Fixes(unittest.TestCase):
    def test_single_attempt_is_not_reset_by_output_path(self):
        with tempfile.TemporaryDirectory() as t:
            p=dict(permit_id='a'*32,review_turn='TEST_FIXTURE_NOT_APPROVAL',boot_id='fixture',scope='fixture',source_sha256={'fixture':'a'})
            f=B.consume_attempt(p,Path(t));before=f.read_bytes()
            with self.assertRaises(FileExistsError):B.consume_attempt(p,Path(t))
            self.assertEqual(f.read_bytes(),before)
    def test_locked_evidence_still_drains_action_callbacks(self):
        with tempfile.TemporaryDirectory() as t:
            n=B.LiveNav.__new__(B.LiveNav);n.out=Path(t);n.events=[];n.failure='fixture';n.probed=True;n.last_challenge=0
            n.challenges=NS(locked=True);n.ledger=NS(cancel=lambda:None,terminal_known=False)
            n.gate=NS(start_zero=lambda t:None);n.send=lambda *a,**kw:None;n.measured_zero_current=lambda:False
            n.node=NS(destroy_node=lambda:None);calls=[]
            def spin(*a,**kw):calls.append(1);n.ledger.terminal_known=True
            n.rclpy=NS(spin_once=spin,shutdown=lambda:None)
            clock=[0.]
            def now():clock[0]+=.1;return clock[0]
            with patch.object(B.time,'monotonic',now):result=n.close()
            self.assertGreater(len(calls),0);self.assertFalse(result)
            self.assertFalse(json.loads((Path(t)/'live_result.json').read_text())['stop_confirmed'])
    def test_stop_publication_failure_still_drains_and_reports(self):
        with tempfile.TemporaryDirectory() as t:
            n=B.LiveNav.__new__(B.LiveNav);n.out=Path(t);n.events=[];n.failure=None;n.probed=True;n.last_challenge=0
            n.challenges=NS(locked=True);n.ledger=None;n.gate=NS(start_zero=lambda t:None)
            def send(*a,**kw):raise RuntimeError('fixture stop publication failed')
            n.send=send;n.measured_zero_current=lambda:False;n.node=NS(destroy_node=lambda:None);calls=[]
            n.rclpy=NS(spin_once=lambda *a,**kw:calls.append(1),shutdown=lambda:None)
            clock=[0.]
            def now():clock[0]+=.1;return clock[0]
            with patch.object(B.time,'monotonic',now):result=n.close()
            self.assertFalse(result);self.assertGreater(len(calls),0)
            d=json.loads((Path(t)/'live_result.json').read_text());self.assertTrue(any('stop_publication' in x for x in d['cleanup_errors']))
    def test_freshness_expires_during_geometry_no_nonzero_publication(self):
        n=B.LiveNav.__new__(B.LiveNav);clock=NS(now=10.)
        n.challenges=Challenges('b','i');request=n.challenges.request(9.99)
        response=dict(**request,boot_id='b',instance='i',seq=1,sensors={k:dict(age_s=.28,source_seq=1,data={}) for k in ('odom','scan','joints','arm')})
        n.challenges.accept(response,10.)
        n.node=NS(get_clock=lambda:NS(now=lambda:NS(nanoseconds=int(clock.now*1e9))))
        n.p=dict(expires_unix=time.time()+10,footprint_radius_m=.35,measured_stop_delay_s=.5)
        n.gate=NS(locked=False);n.graph=lambda:None;n.failure=None;n.probed=True;n.last_ack=({},10.)
        n.evidence=dict(pose=(0.,0.,0.),vx=0.,wz=0.);n.ledger=NS(state='accepted',cancel_requested=False,terminal_known=False)
        n.rclpy=NS(spin_once=lambda *a,**kw:None);n.cmd=(.04,0.,10.);n.last_challenge=10.;n.last_sent=0.
        n.path=([(0.,0.),(.2,0.)],10.);n.path_generation=1;n.grid_generation=1;n.path_cache=None;n.progress=None
        n.grid=(np.zeros((80,80)),(-2.,-2.),.05,10.,10.);published=[];n.send=lambda *a,**kw:published.append((a,kw))
        def slow_geometry(*a,**kw):clock.now+=.04;return True
        with patch.object(B.time,'monotonic',lambda:clock.now),patch.object(B,'safe_path',slow_geometry):
            with self.assertRaises(ValueError):n.tick(motion=True)
        self.assertEqual(published,[])
if __name__=='__main__':unittest.main()
