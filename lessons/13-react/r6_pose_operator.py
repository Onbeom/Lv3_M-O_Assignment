#!/usr/bin/env python3
"""Operator-owned R6 preparation. Default is file verification; Pi off means do not run.
No automatic recovery or pose invention. Release and launch are separate explicit steps.
"""
import argparse,ast,fcntl,hashlib,importlib,importlib.util,ipaddress,json,math,os,signal,subprocess,sys,time
from pathlib import Path
from datetime import datetime,timezone
from types import SimpleNamespace
from arm_frames import PROFILE,logical,raw_safe
from joint_frames_relay import read_profile


def verify_sdk(path):
    expected=json.loads(Path(path).read_text())
    if not expected:raise ValueError('reviewed SDK fingerprint missing')
    for name,digest in expected.items():
        if hashlib.sha256(Path(name).read_bytes()).hexdigest()!=digest:raise ValueError('SDK source changed: '+name)
    return expected

def load_reviewed_sdk(path):
    expected=verify_sdk(path)
    init=next((Path(p).resolve() for p in expected if Path(p).name=='__init__.py'),None)
    spec=importlib.util.find_spec('dynamixel_sdk')
    if spec is None or spec.origin is None or Path(spec.origin).resolve()!=init:raise ValueError('unreviewed SDK import origin')
    sdk=importlib.import_module('dynamixel_sdk')
    names=['dynamixel_sdk','dynamixel_sdk.port_handler','dynamixel_sdk.packet_handler','dynamixel_sdk.protocol2_packet_handler']
    allowed={Path(name).resolve():digest for name,digest in expected.items()};observed={}
    for name in names:
        module=sdk if name=='dynamixel_sdk' else sys.modules[name]
        file=Path(module.__file__).resolve()
        if file not in allowed or hashlib.sha256(file.read_bytes()).hexdigest()!=allowed[file]:raise ValueError('unreviewed actual SDK module: '+str(file))
        observed[str(file)]=allowed[file]
    if sdk.PortHandler.__module__!=names[1] or sdk.PacketHandler.__module__!=names[2]:raise ValueError('SDK factory binding changed')
    if type(sdk.PacketHandler(2.)).__module__!=names[3]:raise ValueError('wrong SDK protocol handler')
    if len(observed)!=4:raise ValueError('SDK module binding incomplete')
    return sdk,observed

def verify_overlay(record_path,requested,env=None,resolver=None):
    record=json.loads(Path(record_path).read_text());root=Path(requested).expanduser().resolve()
    if root!=Path(record['root']).resolve():raise ValueError('unreviewed overlay root')
    for name,digest in {**record['installed_files'],**record['protected_hardware']}.items():
        if hashlib.sha256(Path(name).read_bytes()).hexdigest()!=digest:raise ValueError('approved overlay/hardware changed: '+name)
    child_env=dict(os.environ if env is None else env)
    prefixes=[root/'install'/n for n in ('turtlebot3_manipulation_description','turtlebot3_manipulation_bringup')]
    child_env['AMENT_PREFIX_PATH']=':'.join(map(str,prefixes))+':'+child_env.get('AMENT_PREFIX_PATH','')
    libraries=[str(Path(p).parent) for p in record['protected_hardware'] if p.endswith('.so')]
    if not libraries:raise ValueError('reviewed hardware ELF missing')
    child_env['LD_LIBRARY_PATH']=':'.join(libraries)+':'+child_env.get('LD_LIBRARY_PATH','')
    if resolver is None:
        code="import json,sys;from ament_index_python.packages import get_package_share_directory as g;print(json.dumps({n:g(n) for n in json.loads(sys.argv[1])}))"
        paths=json.loads(subprocess.check_output([sys.executable,'-c',code,json.dumps(list(record['package_paths']))],env=child_env,text=True,timeout=3.))
    else:paths=resolver(child_env,list(record['package_paths']))
    if any(Path(paths.get(k,'/missing')).resolve()!=Path(value).resolve() for k,value in record['package_paths'].items()):raise ValueError('actual ament resolution differs from reviewed overlay')
    return child_env,dict(package_paths=paths,installed_files=len(record['installed_files']),protected_hardware=len(record['protected_hardware']))

class GuardedPacket:
    def __init__(self,packet,action,cancelled):self.packet,self.action,self.cancelled=packet,action,cancelled
    def check(self):
        if self.cancelled():raise TimeoutError('device operation cancelled: no further communication')
    def readTxRx(self,port,identity,address,length):
        from opencr_readonly import ALLOW
        allowed={149:1,199:1} if self.action=='release' else ALLOW
        self.check()
        if identity!=200 or allowed.get(address)!=length:raise ValueError('device READ contract mismatch')
        result=self.packet.readTxRx(port,identity,address,length);self.check();return result
    def write1ByteTxRx(self,port,identity,address,value):
        self.check()
        if self.action!='release' or identity!=200 or address not in (149,199) or type(value) is not int or value!=0:raise ValueError('only reviewed TORQUE OFF requests allowed')
        result=self.packet.write1ByteTxRx(port,identity,address,value);self.check();return result

def device_worker(action,result_path):
    folder=Path(__file__).resolve().parent;verify_release(folder);authorize_action(folder,action);idle_robot()
    sdk,modules=load_reviewed_sdk(folder/'reviewed_sdk_sources.json')
    expired={'value':False};deadline=time.monotonic()+4.5
    def cancelled(signum,frame):
        expired['value']=True
        raise TimeoutError('external device operation deadline')
    signal.signal(signal.SIGTERM,cancelled)
    real_sdk=sdk
    sdk=SimpleNamespace(PortHandler=real_sdk.PortHandler,PacketHandler=lambda version:GuardedPacket(real_sdk.PacketHandler(version),action,lambda:expired['value'] or time.monotonic()>deadline))
    if action=='release':
        from opencr_torque_release import release
        payload=release(sdk,'/dev/opencr',supported=True)
    else:
        from opencr_readonly import probe
        payload=probe(sdk,'/dev/opencr')
    payload['actual_sdk_sources']=modules
    with Path(result_path).open('x') as output:json.dump(payload,output,indent=2)
    return 0

def run_device_worker(folder,action,stem,popen=subprocess.Popen):
    folder=Path(folder);stem=Path(stem);payload_path=stem.with_suffix('.device.json')
    stdout_path=stem.with_suffix('.device.stdout');stderr_path=stem.with_suffix('.device.stderr')
    code="import sys;from r6_pose_operator import device_worker;raise SystemExit(device_worker(sys.argv[1],sys.argv[2]))"
    args=['/usr/bin/timeout','--signal=TERM','--kill-after=2s','5s',sys.executable,'-B','-c',code,action,str(payload_path)]
    child=None;rc=None;error=None;timed_out=False
    with stdout_path.open('xb') as stdout,stderr_path.open('xb') as stderr:
        try:
            child=popen(args,cwd=folder,stdout=stdout,stderr=stderr,start_new_session=True)
            try:rc=child.wait(timeout=9.)
            except subprocess.TimeoutExpired:timed_out=True;raise TimeoutError('outer device supervisor deadline')
        except BaseException as exc:
            error=repr(exc)
            if child is not None and child.poll() is None:
                try:
                    os.killpg(child.pid,signal.SIGTERM)
                    try:rc=child.wait(timeout=2.)
                    except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);rc=child.wait(timeout=1.)
                except Exception as cleanup:error+='; cleanup: '+repr(cleanup)
    timed_out=timed_out or rc in (124,137)
    try:
        payload=json.loads(payload_path.read_text()) if payload_path.exists() else {}
        if not isinstance(payload,dict):raise ValueError('worker result object required')
    except (OSError,ValueError) as exc:payload={};error=(error or '')+'; result: '+repr(exc)
    if rc!=0 or error or timed_out:
        payload.update(status='failed',manual_reposition_allowed=False)
    payload['_supervisor']=dict(pid=child.pid if child else None,exit_code=rc,timed_out=timed_out,error=error,stdout=str(stdout_path),stderr=str(stderr_path))
    return payload

def idle_robot():
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit():continue
        try:args=(proc/'cmdline').read_bytes().decode(errors='replace').split('\0')
        except OSError:continue
        if any(Path(a).name in ('ros2_control_node','pi_all.launch.py','pi_exec_cont.py','pi_arm_exec.py','pi_pick_ik.py') for a in args):raise RuntimeError('robot launch/executor already running: '+proc.name)

def verify_release(folder):
    folder=Path(folder).resolve();manifest=json.loads((folder/'manifest.json').read_text())
    for row in manifest['files']:
        p=folder/row['name']
        if not p.is_file() or p.is_symlink() or not p.resolve().is_relative_to(folder):raise ValueError('unsafe release member')
        raw=p.read_bytes()
        if hashlib.sha256(raw).hexdigest()!=row['sha256']:raise ValueError('release changed: '+row['name'])
        ast.parse(raw.decode())
    for row in manifest.get('auxiliary_files',[]):
        path=folder/row['name']
        if path.is_symlink() or not path.resolve().is_relative_to(folder) or hashlib.sha256(path.read_bytes()).hexdigest()!=row['sha256']:raise ValueError('release auxiliary changed')
    return manifest

def classify_snapshot(result,offsets):
    classified=[]
    for row in result.get('samples',[]):
        q=logical(row['raw_joints'],offsets);grip=row['gripper_m']
        classified.append(dict(raw_joints=row['raw_joints'],logical_joints=q,within_R6_and_command_envelope=raw_safe(row['raw_joints'],offsets),gripper_m=grip,gripper_within_URDF=-.010<=grip<=.019,wheel_torque=row['wheel_torque'],arm_torque=row['arm_torque']))
    safe=result.get('status')=='read_complete' and len(classified)==3 and all(row['within_R6_and_command_envelope'] and row['gripper_within_URDF'] for row in classified)
    return dict(samples=classified,bounds_pass=safe,pose_or_path_certified=False,automatic_recovery=False)

def authorize_action(folder,action):
    folder=Path(folder);receipt=json.loads((folder/'operation_approval.json').read_text())
    if receipt.get('manifest_sha256')!=hashlib.sha256((folder/'manifest.json').read_bytes()).hexdigest():raise ValueError('operation approval does not match fixed release')
    if action not in receipt.get('approved_actions',[]):raise ValueError('operation not approved in this release: '+action)
    if not receipt.get('review_turn'):raise ValueError('review receipt missing')
    return receipt

def consume_budget(folder,action,boot_id):
    directory=Path(folder)/'reports';directory.mkdir(parents=True,exist_ok=True)
    with (directory/'.budget.lock').open('a+') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        path=directory/'operation_budget.json'
        data=json.loads(path.read_text()) if path.exists() else {}
        if data.get('boot_id')!=boot_id:data=dict(boot_id=boot_id,read=0,release=0)
        key='release' if action=='release' else 'read';maximum=1 if key=='release' else 6
        if data[key]>=maximum:raise RuntimeError('reviewed per-boot operation budget exhausted; no automatic retry')
        data[key]+=1
        temporary=directory/'operation_budget.pending';temporary.write_text(json.dumps(data,indent=2));os.replace(temporary,path)
        return data

def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('action',choices=['verify','snapshot','release','start-inspect'])
    p.add_argument('--overlay',default=str(Path.home()/'p3_r6_frames_v3_20261203'));p.add_argument('--out');a=p.parse_args(argv)
    folder=Path(__file__).resolve().parent;verify_release(folder)
    result=dict(action=a.action,frame_profile=PROFILE,boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip())
    if a.action=='verify':print(json.dumps(dict(result,files_verified=True,device_opened=False)));return 0
    authorize_action(folder,a.action)
    if a.action in ('release','start-inspect'):
        token='SUPPORTED' if a.action=='release' else 'HOLD'
        message='팔과 차체를 받쳤고 평평한 곳이며 다른 실행기가 없습니다. 토크 OFF만 요청합니다.' if a.action=='release' else '현재 팔을 받친 상태입니다. 다음 bringup은 현재 위치 유지 목표와 토크 ON을 수행합니다.'
        if input(message+' 진행하려면 '+token+': ').strip()!=token:raise RuntimeError('operator confirmation missing')
    idle_robot();verify_sdk(folder/'reviewed_sdk_sources.json')
    overlay_env=None
    if a.action=='start-inspect':overlay_env,result['overlay']=verify_overlay(folder/'reviewed_overlay.json',a.overlay)
    offsets,pose_sha=(None,None) if a.action=='release' else read_profile(Path.home()/'arm_poses.json')
    out=Path(a.out).expanduser() if a.out else folder/'reports'/(datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'-'+a.action+'-'+str(time.time_ns())+'.json')
    out.parent.mkdir(parents=True,exist_ok=True)
    if out.exists():raise FileExistsError('do not overwrite previous operation receipt')
    result['operation_budget']=consume_budget(folder,a.action,result['boot_id'])
    payload=run_device_worker(folder,a.action,out.with_suffix('.worker'))
    if a.action=='release':result['release']=payload;okay=payload.get('manual_reposition_allowed') is True
    else:
        result['read']=payload;result['classification']=classify_snapshot(payload,offsets)
        result['offsets']=offsets;result['poses_sha256']=pose_sha;okay=payload.get('status')=='read_complete'
    with out.open('x') as f:json.dump(result,f,indent=2)
    print('REPORT '+str(out),flush=True)
    print(json.dumps(result,indent=2),flush=True)
    if not okay:return 2
    if a.action!='start-inspect':return 0
    if time.monotonic()-result['read']['samples'][-1]['received_monotonic']>2.:raise RuntimeError('prelaunch measurement too old')
    if not result['classification']['bounds_pass']:raise RuntimeError('current pose outside R6/gripper bounds; no torque ON or automatic recovery')
    if read_profile(Path.home()/'arm_poses.json')!=(offsets,pose_sha):raise RuntimeError('saved profile changed')
    env,_=verify_overlay(folder/'reviewed_overlay.json',a.overlay,env=overlay_env)
    if time.monotonic()-result['read']['samples'][-1]['received_monotonic']>2.:raise RuntimeError('measurement expired during final launch verification')
    env['ROS_DOMAIN_ID']='23';env['ROS_AUTOMATIC_DISCOVERY_RANGE']='SUBNET';env.pop('ROS_LOCALHOST_ONLY',None)
    env['RMW_IMPLEMENTATION']='rmw_cyclonedds_cpp'
    ssh_peer=os.environ.get('SSH_CONNECTION','').split()
    if ssh_peer:env['ROS_STATIC_PEERS']=str(ipaddress.ip_address(ssh_peer[0]))
    print('ROS peer='+env.get('ROS_STATIC_PEERS','SUBNET discovery'),flush=True)
    os.execvpe('ros2',['ros2','launch',str(folder/'pi_all.launch.py'),'arm_motion_enabled:=false','calibration_confirmed:=false'],env)

if __name__=='__main__':raise SystemExit(main())
