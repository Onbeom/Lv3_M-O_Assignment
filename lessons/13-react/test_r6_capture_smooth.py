import copy,unittest
from r6_capture_smooth import coalesce,SmoothMover
import test_r6_capture_move as F
import r6_capture_move as M
class SmoothTests(unittest.TestCase):
    def test_turns_and_joint_order_are_preserved(self):
        p=F.plan();groups=coalesce(p['start_ticks'],p['waypoints']);self.assertEqual(groups[-1][2],p['target_ticks'])
        for a,b,end in groups:
            prev=p['start_ticks'] if a==0 else p['waypoints'][a-1]
            j=next(k for k in range(4) if end[k]!=prev[k]);lo,hi=sorted((prev[j],end[j]))
            for w in p['waypoints'][a:b+1]:
                self.assertTrue(lo<=w[j]<=hi)
                self.assertTrue(all(w[k]==prev[k] for k in range(4) if k!=j))
    def test_fewer_stops_without_increasing_motor_speed(self):
        p=F.plan();c=F.Clock();fw=F.FakeFirmware(c,p['start_ticks']);slow=M.Mover(M.Bus(None,fw,clock=c),copy.deepcopy(p),F.OFF,clock=c,sleep=c.sleep,operator_watch=True);slow.run();slow_time=c()-100.
        c=F.Clock();fw=F.FakeFirmware(c,p['start_ticks']);bus=M.Bus(None,fw,clock=c);fast=SmoothMover(bus,copy.deepcopy(p),F.OFF,clock=c,sleep=c.sleep,operator_watch=True);fast.run()
        self.assertLess(c()-100.,slow_time)
        self.assertEqual(fw.goal[:4],p['target_ticks'])
        event=next(e for e in fast.events if e['kind']=='smooth_unfold');self.assertLess(event['continuous_segments'],event['original_waypoints'])
        self.assertTrue(all(v==M.PROFILE_VEL for v in fw.vel[:4]));self.assertFalse(any(w['addr'] in (149,199,221) for w in bus.writes))
        print('nominal model seconds old/smooth:',round(slow_time,1),round(c()-100.,1),'segments:',event['continuous_segments'])
if __name__=='__main__':unittest.main()
