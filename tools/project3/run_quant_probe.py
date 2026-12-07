#!/usr/bin/env python3
"""Supervise exactly one reviewed kernel child, with a fixed timeout and isolated PYTHONPATH."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import time


def supervise(command,env,root,log,result,spawn=subprocess.Popen):
    record=dict(status='starting',command=command,timeout_s=120,model_loaded=False,timed_out=False);start=time.monotonic()
    proc=None
    try:
        with log.open('x') as stream:
            proc=spawn(command,cwd=root,env=env,stdout=stream,stderr=subprocess.STDOUT)
            record.update(pid=proc.pid,status='running');result.write_text(json.dumps(record,indent=2))
            try:code=proc.wait(timeout=120)
            except subprocess.TimeoutExpired:
                record['timed_out']=True;proc.terminate()
                try:code=proc.wait(timeout=5)
                except subprocess.TimeoutExpired:proc.kill();code=proc.wait(timeout=5)
            record['exit_code']=code
            record['status']='complete' if code==0 and not record.get('timed_out') else 'error'
    finally:
        if proc is not None and proc.poll() is None:
            proc.kill();proc.wait(timeout=5)
        record['wall_time_s']=time.monotonic()-start
        record['child_exited']=proc is not None and proc.poll() is not None
        result.write_text(json.dumps(record,indent=2))
    return record


def main(run_id=1):
    root=Path(__file__).resolve().parents[2];base=root/'artifacts/quantization_v1'
    if run_id not in (1,2):raise ValueError('unreviewed run id')
    result=base/f'kernel_supervisor{run_id}.json';log=base/f'kernel_probe{run_id}.log';out=base/f'kernel_probe{run_id}'
    if any(p.exists() for p in (result,log,out)):raise FileExistsError('preserve previous run; no automatic retry')
    env=os.environ.copy();env.update(PYTHONPATH=str(base/'deps'),HF_HUB_OFFLINE='1',TRANSFORMERS_OFFLINE='1',PYTHONDONTWRITEBYTECODE='1')
    command=['/home/pa4/IsaacLab/.venv/bin/python',str(root/'sim/recycle_synth/quant_kernel_probe.py'),
             str(base/'deps'),str(base/'install_manifest.json'),
             str(root/'artifacts/external_training_v1/rustdesk_baseline.json'),str(out)]
    record=supervise(command,env,root,log,result)
    print(json.dumps(record,indent=2))
    return 0 if record['status']=='complete' else 1

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--run-id',type=int,choices=(1,2),default=1)
    raise SystemExit(main(p.parse_args().run_id))
