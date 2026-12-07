#!/usr/bin/env python3
"""Bounded 12-scene render pilot using existing Isaac environment; no model inference."""
import argparse
import json
import os
from pathlib import Path
from run_quant_probe import supervise

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--frames',type=int,choices=(12,180),default=12);args=parser.parse_args()
    name='pilot12' if args.frames==12 else 'supplement180'
    root=Path(__file__).resolve().parents[2];base=root/'artifacts/recycle_products_v3'
    out=base/name;log=base/(name+'.log');result=base/(name+'_supervisor.json')
    if any(p.exists() for p in (out,log,result)):raise FileExistsError('preserve previous results; no automatic retries')
    env=os.environ.copy();env.update(HF_HUB_OFFLINE='1',TRANSFORMERS_OFFLINE='1',PYTHONDONTWRITEBYTECODE='1',OMP_NUM_THREADS='1')
    command=['/home/pa4/isaacsim6_venv/bin/python',str(root/'sim/recycle_synth/gen_product_scenes.py'),
        '--out',str(out),'--meshes',str(root/'artifacts/recycle_products_v2/meshes_draft2'),
        '--scenes',str(base/'scene_plan'),'--n',str(args.frames),'--seed','20261204']
    r=supervise(command,env,root,log,result)
    if r['status']=='complete':
        # Child exit alone is insufficient: require completed frame validation.
        validation=json.loads((out/'validation.json').read_text())
        if validation['frames']!=args.frames or validation['placed_objects']!=3*args.frames:raise ValueError('incomplete validation')
    print(json.dumps(r,indent=2))
    raise SystemExit(0 if r['status']=='complete' else 1)
