#!/usr/bin/env python3
"""Reviewed, isolated Linear8bitLt GPU smoke probe; never loads a model."""
import argparse
import importlib.metadata as metadata
import json
import os
from pathlib import Path
import time
import numpy as np
from external_experiment import gpu_info
from external_gpu_guard import guard


def relative_error(reference,actual):
    a=np.asarray(reference,dtype=np.float64);b=np.asarray(actual,dtype=np.float64)
    if a.shape!=b.shape or not np.isfinite(a).all() or not np.isfinite(b).all() or not a.size:
        raise ValueError('invalid kernel output')
    denom=float(np.linalg.norm(a))
    if denom==0:raise ValueError('zero reference')
    return dict(relative_l2=float(np.linalg.norm(a-b)/denom),max_abs=float(np.max(np.abs(a-b))))


def validate_deps(target,manifest):
    target=Path(target).resolve(strict=True);m=json.loads(Path(manifest).read_text())
    if m.get('status')!='complete' or m.get('target')!=str(target) or m.get('before')!=m.get('after'):
        raise ValueError('unverified installation')
    found={d.metadata['Name'].lower():d.version for d in metadata.distributions(path=[str(target)])}
    if found!={'bitsandbytes':'0.50.2','accelerate':'1.16.0'}:raise ValueError('dependency versions changed')
    for name in found:
        entry=target/name/'__init__.py'
        if not entry.is_file() or not entry.resolve().is_relative_to(target):raise ValueError('dependency path invalid')
    return target


def run(target,manifest,baseline,out):
    # PYTHONPATH must be supplied to this child only. Never alter site-packages/sys.path here.
    target=validate_deps(target,manifest);out=Path(out);out.mkdir(parents=True,exist_ok=False)
    record=dict(status='running',pid=os.getpid(),model_loaded=False,seed=20261203,
                shape={'x':[8,128],'weight':[64,128]},dependency_target=str(target))
    start=time.monotonic()
    try:
        record['gpu_guard']=guard(gpu_info(),json.loads(Path(baseline).read_text()))
        import torch
        import bitsandbytes as bnb
        import accelerate
        for module in (bnb,accelerate):
            if not Path(module.__file__).resolve().is_relative_to(target):raise ValueError('import escaped experiment target')
        record.update(torch=torch.__version__,bnb=bnb.__version__,accelerate=accelerate.__version__,
                      gpu=torch.cuda.get_device_name(),capability=torch.cuda.get_device_capability())
        torch.manual_seed(record['seed']);torch.cuda.reset_peak_memory_stats()
        x=torch.randn(8,128,device='cuda',dtype=torch.float16)*.1
        weight=torch.randn(64,128,dtype=torch.float16)*.1
        layer=bnb.nn.Linear8bitLt(128,64,bias=False,has_fp16_weights=False,threshold=6.)
        layer.weight=bnb.nn.Int8Params(weight,requires_grad=False,has_fp16_weights=False)
        layer=layer.to('cuda').eval()
        with torch.inference_mode():
            reference=torch.nn.functional.linear(x,weight.to('cuda'))
            layer(x);torch.cuda.synchronize();t=time.monotonic()
            output=layer(x);torch.cuda.synchronize();record['warm_kernel_ms']=(time.monotonic()-t)*1000
        record['comparison']=relative_error(reference.float().cpu().numpy(),output.float().cpu().numpy())
        record['int8_weight_dtype']=str(layer.weight.dtype)
        if layer.weight.dtype!=torch.int8 or record['comparison']['relative_l2']>.05:raise ValueError('kernel acceptance failed')
        record['peak_allocated_mib']=torch.cuda.max_memory_allocated()/1024**2
        record['peak_reserved_mib']=torch.cuda.max_memory_reserved()/1024**2
        record['gpu_after']=gpu_info();record['status']='complete'
    except BaseException as e:
        record.update(status='error',error=f'{type(e).__name__}: {e}');raise
    finally:
        record['wall_time_s']=time.monotonic()-start
        (out/'kernel.json').write_text(json.dumps(record,indent=2,default=str))

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('target','manifest','baseline','out'):p.add_argument(name)
    a=p.parse_args();run(a.target,a.manifest,a.baseline,a.out)
