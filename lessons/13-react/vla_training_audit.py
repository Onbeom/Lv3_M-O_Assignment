#!/usr/bin/env python3
"""Read-only historical state/action coverage audit. No model forward or fitting."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import numpy as np
from arm_ik import LIM_R6
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'learning'))
from actions import LOW,HIGH,SCHEMA


def decode(values):
    a=np.asarray(values,float)
    if a.ndim!=2 or a.shape[1]!=7 or not np.isfinite(a).all() or np.max(np.abs(a))>1.0001:raise ValueError('expected finite normalized schema7')
    return LOW+(a+1)*(HIGH-LOW)/2


def violations(a):
    a=np.asarray(a,float)
    if a.ndim!=2 or a.shape[1]!=7 or not np.isfinite(a).all():raise ValueError('expected state/action7')
    per={f'joint{i+1}':int(np.sum((a[:,i+2]<lo)|(a[:,i+2]>hi))) for i,(lo,hi) in enumerate(LIM_R6)}
    any_arm=np.any(np.stack([(a[:,i+2]<lo)|(a[:,i+2]>hi) for i,(lo,hi) in enumerate(LIM_R6)],1),1)
    return dict(per_joint=per,any_arm=int(any_arm.sum()),forward_over_point08=int((a[:,0]>.080001).sum()),
        reverse_over_point05=int((a[:,0]<-.050001).sum()),yaw_over_point20=int((np.abs(a[:,1])>.200001).sum()),
        min=a.min(0).tolist(),max=a.max(0).tolist())


def audit(cache,checkpoint_metadata,out):
    cache=Path(cache);meta=json.loads(Path(checkpoint_metadata).read_text());out=Path(out)
    if out.exists():raise FileExistsError('preserve existing audit')
    with np.load(cache,allow_pickle=False) as z:
        x=z['x'];y=z['y'];ep=z['ep'];names=z['names'];tasks=z['task']
    if x.ndim!=2 or x.shape[1]!=967 or len(x)!=len(y) or len(ep)!=len(x) or list(names)!=meta['episodes'] or len(x)!=meta['frames']:raise ValueError('checkpoint/cache dimensions/episodes mismatch')
    state=decode(x[:,:7]);action=decode(y)
    record=dict(status='coverage_audit_only',cache_sha256=hashlib.sha256(cache.read_bytes()).hexdigest(),checkpoint_sha256=meta['sha256'],
        action_schema=SCHEMA,frames=len(x),episodes=len(names),instruction_counts={str(t):int((tasks==t).sum()) for t in np.unique(tasks)},
        state=violations(state),teacher_action=violations(action),model_forward_executed=False,fitting=False,
        real_product_validated=False,raw_state_vs_calibrated_URDF_verified=False,
        limitations='Historical normalized values decoded with recorded-code schema. Out-of-margin counts are compatibility warnings, not predictions or live motor evidence. R6 changed after these demos. No synthetic/external image can supply missing robot actions.')
    out.write_text(json.dumps(record,indent=2));print(json.dumps(record,indent=2));return record

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for n in ('cache','metadata','out'):p.add_argument(n)
    a=p.parse_args();audit(a.cache,a.metadata,a.out)
