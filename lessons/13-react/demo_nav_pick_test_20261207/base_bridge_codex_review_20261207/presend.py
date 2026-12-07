import sys,json,time
from pathlib import Path
from types import SimpleNamespace as N
from unittest.mock import patch
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import live_base_bridge_test as M
n=M.LiveNav.__new__(M.LiveNav);now=time.monotonic();deadline=now+.02
n.p={'expires_unix':time.time()+60,'footprint_radius_m':.3};n.failure=None;n.probed=True;n.last_challenge=now;n.last_sent=0.
n.rclpy=N(spin_once=lambda *a,**k:None);n.node=object();n.graph=lambda:None
checks=[]
def current(t):
 checks.append(t)
 if t>deadline:raise ValueError('expired')
 return {}
n.challenges=N(current=current);n.last_ack=({},now);n.cmd=(.04,0.,now);n.path=([(0.,0.),(.2,0.)],now);n.grid=(np.zeros((60,60)),(-1.5,-1.5),.05,now)
out=[];n.send=lambda action,**kw:out.append(dict(action=action,at=time.monotonic(),**kw))
def slow(*args):time.sleep(.04);return True
with patch.object(M,'safe_path',slow):n.tick(motion=True)
r=dict(freshness_checks=len(checks),checked_before_expiry=checks[0]<=deadline,request_sent_after_expiry=out[0]['at']>deadline,output_vx=out[0]['vx'],delay_after_expiry_ms=(out[0]['at']-deadline)*1000)
print(json.dumps(r,indent=2));assert r['request_sent_after_expiry'] and r['output_vx']>.0
