import json,tempfile,time,unittest
from pathlib import Path
from live_base_bridge_test import load_permit,LiveNav
class S:
    def __init__(self,data):self.data=data
class P:
    def __init__(self):self.messages=[]
    def publish(self,m):self.messages.append(json.loads(m.data))
class Bridge(unittest.TestCase):
    def test_unapproved_file_cannot_construct_actual_adapter(self):
        with tempfile.TemporaryDirectory() as t:
            p=Path(t)/'permit.json';p.write_text(json.dumps(dict(approved=False)))
            with self.assertRaises(ValueError):load_permit(p)
    def test_base_output_protocol_only(self):
        n=LiveNav.__new__(LiveNav);n.seq=0;n.pub=P();n.String=S;n.session='a'*32
        n.send('orbit_probe');n.send('orbit_twist',vx=.04,wz=.1);n.send('orbit_stop')
        self.assertEqual([x['action'] for x in n.pub.messages],['orbit_probe','orbit_twist','orbit_stop'])
        self.assertEqual([x['seq'] for x in n.pub.messages],[1,2,3])
        self.assertTrue(all(x['lease_s']==.3 and x['session']=='a'*32 for x in n.pub.messages))
    def test_path_not_associated_with_goal_ignored(self):
        n=LiveNav.__new__(LiveNav);n.goal_stamp=None;n.path=None;n.on_path(None);self.assertIsNone(n.path)
    def test_unconfirmed_evidence_is_never_zero(self):
        n=LiveNav.__new__(LiveNav)
        class Bad:
            def current(self,t):raise ValueError('stale')
        n.challenges=Bad();self.assertFalse(n.measured_zero_current())
if __name__=='__main__':unittest.main()
