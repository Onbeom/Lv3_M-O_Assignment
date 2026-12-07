#!/usr/bin/env python3
"""One bounded mock trial. Default prints a plan; --run requires prior review approval."""
import argparse
import hashlib
import json
import math
import os
import signal
from pathlib import Path
import sys
import time
import uuid
import yaml

from compare_map import write_map, clearance, SOURCE
from compare_metrics import assess
from compare_runtime import Supervisor

HERE=Path(__file__).resolve().parent
LESSON=HERE.parents[1]
ROOT=LESSON.parents[1]
OUTPUT_ROOT=ROOT/'artifacts/nav_compare'


def commands(kind,out):
    py=sys.executable
    return [
        ('mock',[py,str(HERE/'compare_mock.py'),'--truth',str(out/'truth.jsonl')]),
        ('pi',[py,str(LESSON/'pi_exec_cont.py')]),
        ('nav',['ros2','launch',str(LESSON/'nav2_lab.launch.py'),'loc:=amcl',
                f'map:={out}/map/rooms.yaml',f'params:={HERE}/{kind}_draft.yaml']),
        ('observer',[py,str(HERE/'compare_observer.py'),'--out',str(out)])]


def summarize(out):
    import numpy as np
    observer=json.loads((out/'observer.json').read_text())
    truth=[json.loads(line) for line in (out/'truth.jsonl').read_text().splitlines()]
    start,end=observer['start'],observer['end']
    if start is None or end is None or observer['error']:
        raise RuntimeError(f'observer failed: {observer.get("error")}')
    streams=observer['streams'];streams['truth']=[r['t'] for r in truth]
    metrics=assess(streams,start,end)
    records=[r for r in truth if start<=r['t']<=end]
    before=[r for r in truth if r['t']<=start]
    after=[r for r in truth if r['t']>=end]
    if not records or not before or not after:
        metrics['valid']=False;metrics['reasons'].append('truth boundaries missing')
    baseline=before[-1] if before else None
    final=after[0] if after else None
    if baseline and final:
        metrics['true_distance_m']=final['distance']-baseline['distance']
        metrics['collision_ticks']=final['collisions']-baseline['collisions']
        interval=[baseline,*records,final]
        metrics['sampled_collision_event_runs']=sum(b['collisions']>a['collisions'] and (i==0 or a['collisions']==interval[i-1]['collisions'])
            for i,(a,b) in enumerate(zip(interval,interval[1:])))
        metrics['accumulated_rotation_rad']=sum(abs(b['yaw']-a['yaw']) for a,b in zip(interval,interval[1:]))
        metrics['goal_xy_error_m']=math.hypot(final['x']-4,final['y']-2.05)
        metrics['goal_yaw_error_rad']=abs(math.remainder(final['yaw'],2*math.pi))
        grid=np.load(out/'map/collision_grid.npy',allow_pickle=False)
        metrics['sampled_min_clearance_m']=min(clearance(grid,.02,(r['x'],r['y'],r['yaw'])) for r in interval)
        metrics['clearance_note']='0.1s sampled poses, capped at 0.8m; no continuous swept or arm guarantee'
    success=(metrics['valid'] and observer['outcome']=='action_succeeded' and baseline and final
             and metrics['goal_xy_error_m']<=.12 and metrics['goal_yaw_error_rad']<=.20
             and metrics['collision_ticks']==0)
    metrics.update(outcome=observer['outcome'],success=bool(success),wall_time_s=end-start,
                   hardware_validated=False,footprint='base rectangle only, no arm')
    navlog=(out/'nav.log').read_text(errors='replace')
    metrics['missed_rate_warning_lines']=sum('missed its desired rate' in line for line in navlog.splitlines())
    (out/'metrics.json').write_text(json.dumps(metrics,indent=2))
    return metrics


def run(kind,domain):
    out=OUTPUT_ROOT/(time.strftime('%Y%m%dT%H%M%S')+'_'+kind+'_'+uuid.uuid4().hex[:8])
    out.mkdir(parents=True,exist_ok=False)
    supervisor=Supervisor(out,domain)
    error=None
    try:
        supervisor.preflight()
        write_map(out/'map')
        paths=[SOURCE,LESSON/'pi_exec_cont.py',LESSON/'nav2_lab.launch.py',LESSON/'nav_bridge.py',
               HERE/f'{kind}_draft.yaml',*HERE.glob('*.py')]
        manifest={'controller':kind,'domain':domain,'commands':commands(kind,out),
                  'sources':{str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths},
                  'token':supervisor.token,'ros_distro':os.environ.get('ROS_DISTRO'),
                  'installed_package_xml_sha256':{str(p):hashlib.sha256(p.read_bytes()).hexdigest()
                      for name in ('dwb_core','dwb_plugins','dwb_critics','nav2_controller',
                                   'nav2_regulated_pure_pursuit_controller','nav2_rotation_shim_controller')
                      for p in [Path('/opt/ros/lyrical/share')/name/'package.xml'] if p.is_file()},
                  'env':{k:supervisor.env.get(k) for k in ('ROS_DOMAIN_ID','ROS_STATIC_PEERS',
                    'ROS_AUTOMATIC_DISCOVERY_RANGE','RMW_IMPLEMENTATION','CYCLONEDDS_URI')}}
        (out/'manifest.json').write_text(json.dumps(manifest,indent=2))
        for name,cmd in commands(kind,out):
            child=supervisor.start(name,cmd)
            if name=='observer':supervisor.wait(child,220)
        # Keep truth writer alive long enough to cover the action-end boundary.
        supervisor.sleep(.25)
    except BaseException as e:error=f'{type(e).__name__}: {e}'
    finally:
        try:supervisor.cleanup()
        except BaseException as e:error=str(error)+' cleanup:'+str(e)
    if not error:
        try:summarize(out)
        except BaseException as e:error=f'metrics: {type(e).__name__}: {e}'
    (out/'run_result.json').write_text(json.dumps({'error':error,'out':str(out)},indent=2))
    print(json.dumps({'error':error,'out':str(out)}))
    return 2 if error else 0


def signal_guard(action):
    previous={sig:signal.getsignal(sig) for sig in (signal.SIGINT,signal.SIGTERM)}
    def terminate(signum,frame):
        # One interruption enters run's finally; repeated signals cannot skip cleanup.
        for sig in previous:signal.signal(sig,signal.SIG_IGN)
        raise SystemExit(128+signum)
    try:
        for sig in previous:signal.signal(sig,terminate)
        return action()
    finally:
        for sig,handler in previous.items():signal.signal(sig,handler)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--controller',choices=['rpp','dwb'],required=True)
    p.add_argument('--domain',type=int,choices=[77,78],default=77)
    p.add_argument('--run',action='store_true');a=p.parse_args()
    if not a.run:
        print(json.dumps({'mode':'plan only; no processes or files created',
            'commands':commands(a.controller,OUTPUT_ROOT/'RUN_ID'),'domain':a.domain},indent=2));return 0
    return signal_guard(lambda:run(a.controller,a.domain))

if __name__=='__main__':raise SystemExit(main())
