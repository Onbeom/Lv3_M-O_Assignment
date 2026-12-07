import sys,json,time
from pathlib import Path
from types import SimpleNamespace as N
from unittest.mock import patch
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import live_base_bridge_test as M
from live_gate_test import safe_path
rows=[]
# Occupied square [.3,.4] x [.3,.4] intersects radius .3 around (.099,.099).
g=np.zeros((40,40),int);g[13,13]=100
ok=safe_path(g,[-1.,-1.],.1,[(.099,.099)],.3)
rows.append(dict(case='intersecting_occupied_cell_omitted',safe_path=ok,min_distance_to_obstacle_square=2**.5*(.3-.099),radius=.3));assert ok
# Path is clear elsewhere, actual current robot center is outside the whole costmap.
n=M.LiveNav.__new__(M.LiveNav);now=time.monotonic();n.p={'expires_unix':time.time()+60,'footprint_radius_m':.3};n.failure=None;n.probed=True;n.last_challenge=now;n.last_sent=0.
n.rclpy=N(spin_once=lambda *a,**k:None);n.node=object();n.graph=lambda:None;n.challenges=N(current=lambda now:{})
n.last_ack=({},now);n.cmd=(.04,0.,now);n.path=([(0.,0.),(.2,0.)],now);n.grid=(np.zeros((60,60)),(-1.5,-1.5),.05,now)
n.evidence={'pose':(10.,10.,0.)};sent=[];n.send=lambda action,**kw:sent.append(dict(action=action,**kw));n.tick(motion=True)
rows.append(dict(case='actual_pose_outside_map_but_unrelated_path_clear',current_pose=n.evidence['pose'],output=sent));assert sent[0]['vx']>.0
# Locked evidence causes request to throw before spin_once throughout close.
class Clock:
 t=100.
 def monotonic(self):self.t+=.05;return self.t
class Sink:
 def __truediv__(self,x):return self
 def write_text(self,x):self.report=json.loads(x)
c=Clock();n=M.LiveNav.__new__(M.LiveNav);n.ledger=N(cancel=lambda:None,terminal_known=False);n.gate=N(start_zero=lambda now:None);n.probed=True;n.last_challenge=0.;n.events=[];n.failure='evidence_locked';n.out=Sink();n.node=N(destroy_node=lambda:None)
calls=[];n.rclpy=N(spin_once=lambda *a,**k:calls.append('spin'),shutdown=lambda:None)
def locked(*a):raise ValueError('locked')
n.qpub=N(publish=lambda m:None);n.String=lambda **k:N(**k);n.challenges=N(request=locked,current=locked);n.send=lambda *a,**k:None
with patch.object(M,'time',c):confirmed=n.close()
rows.append(dict(case='close_on_evidence_lock_does_not_spin',spin_calls=len(calls),stop_confirmed=confirmed));assert not calls
print(json.dumps(rows,indent=2))
