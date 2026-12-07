"""New TEST SDK import preflight ONLY. No SDK objects, no serial/device/API calls or budget writes."""
from pathlib import Path
import hashlib,importlib,importlib.util,json,sys
boot=Path('/proc/sys/kernel/random/boot_id').read_text().strip()
assert boot=='7407dcf6-9325-43ff-85cd-0d0c07623af9','unexpected boot'
release=Path.home()/'p3_capture_release_v13m'
expected=json.loads((release/'reviewed_sdk_sources.json').read_text())
for name,digest in expected.items():assert hashlib.sha256(Path(name).read_bytes()).hexdigest()==digest,'SDK source changed'
init=next(Path(x).resolve() for x in expected if Path(x).name=='__init__.py')
sys.path.insert(0,str(init.parent.parent))
spec=importlib.util.find_spec('dynamixel_sdk')
assert spec is not None and Path(spec.origin).resolve()==init,'SDK import origin changed'
sdk=importlib.import_module('dynamixel_sdk')
actual={}
allowed={Path(name).resolve():digest for name,digest in expected.items()}
for name in ['dynamixel_sdk','dynamixel_sdk.packet_handler','dynamixel_sdk.port_handler','dynamixel_sdk.protocol2_packet_handler']:
 m=importlib.import_module(name);f=Path(m.__file__).resolve();digest=hashlib.sha256(f.read_bytes()).hexdigest()
 assert f in allowed and allowed[f]==digest,'actual imported module not reviewed'
 actual[str(f)]=digest
budget=release/'reports/current_snapshot_v2_budget.json'
print(json.dumps(dict(mode='IMPORT_PREFLIGHT_ONLY_NO_SDK_OBJECTS_NO_PORT',python=sys.version,boot_id=boot,
 actual_sdk_sources=actual,source_path_explicitly_added=str(init.parent.parent),
 original_snapshot_budget=json.loads(budget.read_text()) if budget.exists() else None),indent=2))
