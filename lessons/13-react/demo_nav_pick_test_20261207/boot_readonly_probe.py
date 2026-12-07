"""Send on SSH stdin AFTER reviewed user power1. Files/proc only, no ROS or device opening."""
import os,json,hashlib,subprocess,time
from pathlib import Path
r={'read_only':True,'query_unix_s':time.time(),'boot_id':Path('/proc/sys/kernel/random/boot_id').read_text().strip(),'uptime':Path('/proc/uptime').read_text().strip(),'device_links':{},'files':{},'processes':[]}
for name in ('opencr','lidar'):
 p=Path('/dev')/name;r['device_links'][str(p)]=str(p.resolve()) if p.exists() else None
for name in ['arm_poses.json','p3_capture_runtime_v13l/start_capture_v2t.sh','p3_capture_runtime_v13l/capture_env_v2t.bash','p3_capture_runtime_v13l/pi_capture.launch.py','p3_capture_runtime_v13l/pi_exec_cont.py','p3_capture_runtime_v13l/pi_arm_exec.py','p3_capture_runtime_v13l/capture_profile.json','p3_capture_overlay_v2t/install/p3_capture_hardware/lib/libp3_capture_hardware.so']:
 p=Path.home()/name
 if p.is_file():
  b=p.read_bytes();d={'size':len(b),'sha256':hashlib.sha256(b).hexdigest()}
  if name=='arm_poses.json':
   try:d['content']=json.loads(b)
   except ValueError:d['parse_error']=True
  r['files'][name]=d
 else:r['files'][name]={'missing':True}
for p in Path('/proc').iterdir():
 if not p.name.isdecimal():continue
 try:
  comm=(p/'comm').read_text().strip();raw=(p/'cmdline').read_bytes().split(b'\0');cmd=[x.decode(errors='replace') for x in raw if x]
  # Never dump shells, SSH commands, credentials or unrelated process environments.
  selected=(comm in ('ros2_control_no','ros2_control_n','robot_state_pub','component_conta','lifecycle_manag') or
   any(Path(x).name in ('ros2_control_node','robot_state_publisher','pi_exec_cont.py','pi_arm_exec.py','pi_cam_relay.py','ros2','orbit_simple_v2.py') for x in cmd[:3]))
  if not selected:continue
  env={}
  for x in (p/'environ').read_bytes().split(b'\0'):
   k,_,v=x.partition(b'=')
   if k.decode(errors='replace') in ('ROS_DOMAIN_ID','RMW_IMPLEMENTATION','ROS_AUTOMATIC_DISCOVERY_RANGE','ROS_STATIC_PEERS','ROS_LOCALHOST_ONLY'):env[k.decode()]=v.decode(errors='replace')
  r['processes'].append(dict(pid=int(p.name),comm=comm,argv=cmd,ros_env=env))
 except (OSError,PermissionError):continue
for kind,args in [('system',[]),('user',['--user'])]:
 try:
  q=subprocess.run(['systemctl',*args,'list-units','--all','--type=service','--no-pager','--plain','--no-legend'],capture_output=True,text=True,timeout=3.)
  r[kind+'_relevant_services']=[x for x in q.stdout.splitlines() if any(t in x.lower() for t in ('robot','ros2','opencr','p3_capture','turtlebot'))]
  r[kind+'_service_query_returncode']=q.returncode
 except (OSError,subprocess.TimeoutExpired) as e:r[kind+'_service_query_error']=type(e).__name__
print(json.dumps(r,ensure_ascii=False,indent=2))
