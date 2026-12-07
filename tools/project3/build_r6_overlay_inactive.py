#!/usr/bin/env python3
"""Pi-only bounded two-package build. No sourcing overlay, ROS launch or device access.
This tool is an execution operation and needs separate review authorization.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time

PACKAGES=('turtlebot3_manipulation_description','turtlebot3_manipulation_bringup')

def verify(root):
    manifest=json.loads((root/'manifest.json').read_text())
    if manifest.get('packages')!=list(PACKAGES):raise ValueError('only two configuration packages permitted')
    for row in manifest['files']:
        rel=Path(row['path']);p=root/rel
        if rel.is_absolute() or '..' in rel.parts or not p.is_file() or p.is_symlink() or not p.resolve().is_relative_to(root):raise ValueError('unsafe input path')
        if hashlib.sha256(p.read_bytes()).hexdigest()!=row['sha256']:raise ValueError('input SHA mismatch')
    return manifest

def protected(root):
    rows=json.loads((root/'protected.json').read_text())
    if not rows:raise ValueError('protected underlay snapshot required')
    for path,expected in rows.items():
        if hashlib.sha256(Path(path).read_bytes()).hexdigest()!=expected:raise ValueError('protected file changed: '+path)
    return rows

def group_members(pgid):
    result=[]
    for path in Path('/proc').iterdir():
        if not path.name.isdigit():continue
        try:
            fields=(path/'stat').read_text().rsplit(')',1)[1].split()
            if int(fields[2])==pgid and fields[0]!='Z':result.append(int(path.name))
        except (OSError,ValueError,IndexError):continue
    return result


def run(root,timeout=180.,popen=subprocess.Popen,clock=time.monotonic,sleep=time.sleep,members=group_members):
    root=Path(root).resolve();verify(root);before=protected(root)
    if not 0<timeout<=180:raise ValueError('timeout must be <=180')
    for name in ('build','install','log','build_result.json'):
        if (root/name).exists():raise FileExistsError('fresh build only: '+name)
    for p in Path('/proc').iterdir():
        if not p.name.isdigit():continue
        try:args=(p/'cmdline').read_bytes().decode(errors='replace').split('\0')
        except OSError:continue
        if any(Path(a).name in ('ros2_control_node','pi_all.launch.py','pi_arm_exec.py','pi_exec_cont.py','pi_pick_ik.py') for a in args):raise RuntimeError('live robot process: '+p.name)
    args=['colcon','--log-base',str(root/'log'),'build','--base-paths',*[str(root/'src'/p) for p in PACKAGES],
          '--packages-select',*PACKAGES,'--executor','sequential','--parallel-workers','1',
          '--allow-overriding',*PACKAGES,'--build-base',str(root/'build'),'--install-base',str(root/'install'),
          '--cmake-args','-DBUILD_TESTING=OFF']
    env=dict(os.environ,ROS_DOMAIN_ID='78',ROS_AUTOMATIC_DISCOVERY_RANGE='OFF',CMAKE_BUILD_PARALLEL_LEVEL='1',MAKEFLAGS='-j1')
    start=clock();child=None;timed_out=False;cleanup=[];original=None;code=None;remaining=[];orphaned=[];signals=[];log=None
    try:
        log=(root/'build_stdout.log').open('xb')
        child=popen(args,cwd=root,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:code=child.wait(timeout=timeout)
        except subprocess.TimeoutExpired:timed_out=True;original='build timeout'
    except BaseException as exc:original=repr(exc)
    finally:
        if child is not None:
            try:
                remaining=members(child.pid)
                if remaining and child.poll() is not None:orphaned=list(remaining)
                for sig,grace in ((signal.SIGTERM,5.),(signal.SIGKILL,2.)):
                    if not remaining:break
                    try:os.killpg(child.pid,sig);signals.append(int(sig))
                    except ProcessLookupError:pass
                    except Exception as exc:cleanup.append('signal: '+repr(exc))
                    deadline=clock()+grace
                    while remaining and clock()<deadline:
                        child.poll();sleep(.05);remaining=members(child.pid)
                try:code=child.wait(timeout=1.)
                except Exception as exc:cleanup.append('parent_wait: '+repr(exc));code=child.poll()
                remaining=members(child.pid)
                if remaining:cleanup.append('owned group remains: '+str(remaining))
            except Exception as exc:cleanup.append('group_cleanup: '+repr(exc));remaining=['unknown']
        if log is not None:
            try:log.close()
            except Exception as exc:cleanup.append('log_close: '+repr(exc))
        try:
            verify(root);after=protected(root)
            if before!=after:raise ValueError('protected snapshot changed')
        except (OSError,ValueError) as exc:cleanup.append(str(exc))
        result=dict(status='complete' if code==0 and not timed_out and original is None and not cleanup and not orphaned else 'failed',
                    exit_code=code,timed_out=timed_out,timeout_s=timeout,pid=child.pid if child else None,
                    child_exited=child is None or child.poll() is not None,remaining_group=remaining,orphaned_group=orphaned,signals=signals,
                    elapsed_s=clock()-start,args=args,packages=list(PACKAGES),activated_overlay=False,ros_nodes_started=0,
                    device_access=False,original_error=original,cleanup_errors=cleanup,protected_file_count=len(before))
        try:(root/'build_result.json').write_text(json.dumps(result,indent=2))
        except Exception as exc:result['status']='failed';cleanup.append('result_write: '+repr(exc))
    return result

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root');p.add_argument('--execute',action='store_true');a=p.parse_args()
    root=Path(a.root).expanduser().resolve();m=verify(root)
    if not a.execute:print(json.dumps(dict(mode='verify_only',files=len(m['files']),build_executed=False)))
    else:
        result=run(root);print(json.dumps(result,indent=2));raise SystemExit(0 if result['status']=='complete' else 2)
