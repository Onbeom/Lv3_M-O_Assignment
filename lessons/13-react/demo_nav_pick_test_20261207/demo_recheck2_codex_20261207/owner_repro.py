import sys,json
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from test_demo_owner_contract import OwnerTests
from demo_owner_contract import MeasuredAck
T=OwnerTests();rows=[]
o,d=T.ready('capture_B');r=o.begin('transition','a'*64,'drive_v2',[.8,-.5,.3,-.4]);before=list(o.active['target_raw'])
r['command']['target_raw'][0]=1.7
out=o.command_ack(MeasuredAck(T.ack(d,r['command']),10.),10.1)
rows.append(dict(case='returned_intent_alias_changes_accepted_target',original_target=before,mutated_target=r['command']['target_raw'],out=out,mode=o.mode))
assert out['decision']=='candidate' and o.mode=='drive_v2'
for payload in (None,[],42):
 o,d=T.ready();a=o.begin('nav','a'*64)['command']
 try:out=o.command_ack(MeasuredAck(payload,10.),10.1);err=None
 except Exception as ex:err=type(ex).__name__;out=None
 rows.append(dict(case='malformed_measured_ack',payload_type=type(payload).__name__,error=err,state=o.state,active_retained=o.active is not None))
 assert err=='AttributeError' and o.state=='waiting_for_command_ack'
# These expose currently unspecified extra contracts; not hardware permission.
o,d=T.ready('capture_B');r=o.begin('transition','a'*64,'drive_v2',[0.]*4)
out=o.command_ack(MeasuredAck(T.ack(d,r['command']),10.),10.1)
rows.append(dict(case='mode_is_caller_label_not_pose_proof',mode=o.mode,raw=o.hold_raw,next_nav=o.begin('nav','b'*64)['decision'],actual_publish_allowed=out['actual_publish_allowed']))
o,d=T.ready();new={**d,'boot_id':'new_boot'}
ignored=o.owner_ack(MeasuredAck(new,10.),10.1)
rows.append(dict(case='idle_owner_change_has_no_observe_api',notice=ignored,state=o.state,next_nav=o.begin('nav','b'*64)['decision']))
print(json.dumps(rows,indent=2))
