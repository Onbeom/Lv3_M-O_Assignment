import sys,json
from pathlib import Path
from types import SimpleNamespace as N
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import nav2_sim_port as M
from nav_goal_ledger import GoalLedger
class Clock:
 t=10.
 def monotonic(self):return self.t
c=Clock();p=M.Nav2SimPort.__new__(M.Nav2SimPort)
p.odom_zero_since=p.command_zero_since=p.odom_t=p.command_t=None
p.distance=0.;p.last_odom_xy=None
odom=N(twist=N(twist=N(linear=N(x=0.),angular=N(z=0.))),pose=N(pose=N(position=N(x=0.,y=0.))))
cmd=N(twist=N(linear=N(x=0.),angular=N(z=0.)))
with patch.object(M,'time',c):
 p._odom(odom);p._applied(cmd)
 c.t=11. # no zero observations at all for 1s
 p._odom(odom);p._applied(cmd)
 zero=p.measured_zero()
g=GoalLedger();g.terminal_status=5;g.state='terminal';g.zero_confirmed=zero
print(json.dumps(dict(zero_observation_times=[10.,11.],gap_s=1.,odom_zero_since=p.odom_zero_since,command_zero_since=p.command_zero_since,current_observations_fresh=True,measured_zero=zero,ledger_stopped=g.stopped),indent=2))
assert zero and g.stopped
