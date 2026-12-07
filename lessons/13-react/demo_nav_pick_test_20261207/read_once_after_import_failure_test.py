"""NEW TEST: separately reviewed one physical READ after original call failed BEFORE SDK open.
Original release/tool/receipt/budget remain untouched. Requires explicit Check approval before execution.
No arm/wheel goal, torque, heartbeat or profile writes. Uses original unchanged allowlisted probe.
"""
import fcntl,hashlib,importlib,importlib.util,json,os,sys,time
from pathlib import Path
BOOT='7407dcf6-9325-43ff-85cd-0d0c07623af9'
release=Path.home()/'p3_capture_release_v13m'
if Path('/proc/sys/kernel/random/boot_id').read_text().strip()!=BOOT:raise SystemExit('boot_changed')
expected=json.loads((release/'reviewed_sdk_sources.json').read_text())
allowed={Path(n).resolve():d for n,d in expected.items()}
for p,d in allowed.items():
 if hashlib.sha256(p.read_bytes()).hexdigest()!=d:raise SystemExit('SDK_source_changed')
init=next(p for p in allowed if p.name=='__init__.py');sys.path.insert(0,str(init.parent.parent))
sdk=importlib.import_module('dynamixel_sdk');observed={}
for name in ['dynamixel_sdk','dynamixel_sdk.packet_handler','dynamixel_sdk.port_handler','dynamixel_sdk.protocol2_packet_handler']:
 m=importlib.import_module(name);p=Path(m.__file__).resolve();d=hashlib.sha256(p.read_bytes()).hexdigest()
 if p not in allowed or allowed[p]!=d:raise SystemExit('actual_SDK_binding_changed')
 observed[str(p)]=d
original_budget=release/'reports/current_snapshot_v2_budget.json'
budget_before=original_budget.read_bytes()
if json.loads(budget_before).get(BOOT)!=1:raise SystemExit('original_failure_budget_must_remain_consumed_1')
sys.path.insert(0,str(release))
import opencr_current_snapshot_v2 as original
if hashlib.sha256(Path(original.__file__).read_bytes()).hexdigest()!='d9f19d0253cd9aff0d1e75b6d87a790773d9942eac39a7fa923823249e31de45':raise SystemExit('original_snapshot_changed')
from r6_pose_operator import verify_release,idle_robot
from opencr_readonly import serial_users,exclusive
verify_release(release);original.check_addendum(release);idle_robot()
if serial_users('/dev/opencr'):raise SystemExit('serial_in_use')
# New and explicitly separate operation, never clears/reuses the original snapshot or move budgets.
folder=Path.home()/'p3_demo_test_20261207';folder.mkdir(exist_ok=True)
claim=folder/('read_after_import_failure_'+BOOT+'.once')
with claim.open('x') as f:json.dump(dict(operation='separate_READ_after_pre_port_import_failure',boot_id=BOOT,t=time.time(),original_budget_sha=hashlib.sha256(budget_before).hexdigest()),f)
result=original.probe(sdk,'/dev/opencr',serial_users,exclusive)
result.update(original.judge(result['samples']),boot_id=BOOT,actual_sdk_sources=observed,
 original_failed_call_preserved=True,original_budget_unchanged=original_budget.read_bytes()==budget_before,
 operation='separate_explicitly_reviewed_READ_after_import_failure',budget_claim=str(claim))
print(json.dumps(result,indent=2),flush=True)
if not result['original_budget_unchanged']:raise SystemExit('original_budget_changed_unexpectedly')
