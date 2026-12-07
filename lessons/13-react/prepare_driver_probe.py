#!/usr/bin/env python3
"""Prepare an isolated Pi diagnostic overlay. Never stop/start ROS or modify the live checkout."""
import argparse
from datetime import datetime,timezone
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import uuid


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def prepare(repo,patch,manifest,out):
    repo,patch,manifest=map(lambda p:Path(p).expanduser().resolve(),(repo,patch,manifest))
    expected=json.loads(manifest.read_text())['base_sha256']
    actual={name:sha(repo/name) for name in expected}
    if actual!=expected:raise ValueError('Pi source hash differs from reviewed patch base; no changes made')
    if not shutil.which('patch'):raise RuntimeError('system patch command missing; do not install automatically')
    if shutil.disk_usage(repo).free<500*1024**2:raise OSError('at least 500MiB free required')
    out=Path(out).expanduser().resolve()
    if out.is_relative_to(repo):raise ValueError('diagnostic output must be outside the live checkout')
    out.mkdir(parents=True,exist_ok=False)
    backups=out/'original';backups.mkdir()
    record=dict(created_utc=datetime.now(timezone.utc).isoformat(),repo=str(repo),patch_sha256=sha(patch),
                base_sha256=actual,live_checkout_modified=False,ros_started_or_stopped=False)
    files=list(expected)+['turtlebot3_manipulation_bringup/config/hardware_controller_manager.yaml',
                        'turtlebot3_manipulation_description/ros2_control/turtlebot3_manipulation_system.ros2_control.xacro',
                        'turtlebot3_manipulation_hardware/src/opencr.cpp']
    for name in files:
        source=repo/name
        if source.exists():
            dest=backups/name;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(source,dest)
    diff=subprocess.run(['git','diff','--binary'],cwd=repo,capture_output=True,text=True,check=True)
    (out/'original_diff.patch').write_text(diff.stdout)
    (out/'record.json').write_text(json.dumps(record,indent=2))
    src=out/'src';src.mkdir()
    shutil.copytree(repo/'turtlebot3_manipulation_hardware',src/'turtlebot3_manipulation_hardware')
    subprocess.run(['patch','--batch','--forward','--dry-run','-p1','-i',str(patch)],cwd=src,check=True)
    subprocess.run(['patch','--batch','--forward','-p1','-i',str(patch)],cwd=src,check=True)
    if {name:sha(repo/name) for name in expected}!=actual:raise RuntimeError('unexpected original source change')
    record['prepared_overlay_source']=str(src)
    (out/'record.json').write_text(json.dumps(record,indent=2))
    return out


def running_controller_pids():
    result=[]
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit():continue
        try:
            argv=(entry/'cmdline').read_bytes().split(b'\0')
            if argv and argv[0].decode(errors='replace').endswith('/ros2_control_node'):result.append(int(entry.name))
        except OSError:pass
    return result


def build(out):
    pids=running_controller_pids()
    if pids:raise RuntimeError('controller is running (PIDs '+str(pids)+'); build refused to avoid worsening control latency; no process was stopped')
    command=['colcon','--log-base',str(out/'log'),'build','--base-paths',str(out/'src'),
             '--build-base',str(out/'build'),'--install-base',str(out/'install'),
             '--executor','sequential','--packages-select','turtlebot3_manipulation_hardware','--allow-overriding','turtlebot3_manipulation_hardware']
    environment=os.environ.copy()
    environment.update(CMAKE_BUILD_PARALLEL_LEVEL='1',MAKEFLAGS='-j1')
    with (out/'build.log').open('w') as log:
        result=subprocess.run(command,cwd=out,stdout=log,stderr=subprocess.STDOUT,env=environment)
    record=json.loads((out/'record.json').read_text());record['build_exit_code']=result.returncode
    (out/'record.json').write_text(json.dumps(record,indent=2))
    if result.returncode:raise RuntimeError('build failed; see '+str(out/'build.log'))
    return out/'install/setup.bash'


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--repo',type=Path,default=Path.home()/'waffle-mpx-lyrical')
    ap.add_argument('--patch',type=Path,default=Path(__file__).with_name('pi_driver_timing_probe.patch'))
    ap.add_argument('--manifest',type=Path,default=Path(__file__).with_name('pi_driver_timing_probe.json'))
    ap.add_argument('--out',type=Path,default=Path.home()/('p3_driver_probe_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'_'+uuid.uuid4().hex[:4]))
    args=ap.parse_args()
    try:
        out=prepare(args.repo,args.patch,args.manifest,args.out);setup=build(out)
    except Exception as exc:print('FAILED:',str(exc));return 2
    print('BUILT_ISOLATED_OVERLAY',out)
    print('SETUP_FILE',setup)
    print('Live ROS unchanged. Do not restart without the separately reviewed arm support/start procedure.')
    return 0


if __name__=='__main__':raise SystemExit(main())
