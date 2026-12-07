import sys,json
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from test_demo_owner_contract import OwnerTests,IDS
from demo_owner_contract import MeasuredAck
T=OwnerTests();rows=[]
# A matching command completion claims a different active actuator command.
o,d=T.ready();a=T.begin(o,'nav')['command']
result=o.command_ack(MeasuredAck(T.ack(d,a,active_command='another-active-command'),10.1),10.1)
rows.append(dict(case='foreign_active_command_in_completion',completion=result,state=o.state,next_intent=T.begin(o,'nav',now=10.2)['decision']))
assert result['decision']=='candidate' and o.active is not None # next intent was opened
# Source age close to the limit expires before the receive lease, but begin only checks receive age.
o,d=T.ready();d={**d,'status_seq':2,'generated_t':100.2,'source_age_s':.49,'grip_age_s':.49}
observed=o.owner_ack(MeasuredAck(d,10.1),10.1)
begin=o.begin('nav',IDS['nav'],now=10.3)
rows.append(dict(case='source_age_expires_before_receive_lease',validated_at=10.1,source_age_when_validated=.49,begin_at=10.3,effective_source_age=.69,receive_age=.2,observed=observed,intent=begin['decision']))
assert begin['decision']=='candidate'
print(json.dumps(rows,indent=2))
