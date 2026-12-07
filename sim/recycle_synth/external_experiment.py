#!/usr/bin/env python3
"""Offline, fixed 93-crop extraction and CPU ridge pilot; run only after review approval."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import threading
import time

import numpy as np
from PIL import Image
from external_consumer import CLASSES,SPEC,MODEL,REV,PROMPT,digest
from external_ridge import fit,scores,predictions,report
from external_gpu_guard import guard


def prepared_rows(root):
    root=Path(root).resolve();meta=json.loads((root/'preprocessing.json').read_text())
    if meta.get('prepared_samples_sha256')!=digest(root/'samples.jsonl'):raise ValueError('prepared manifest SHA mismatch')
    for key,value in SPEC.items():
        if meta.get(key)!=value:raise ValueError('preprocessing spec mismatch: '+key)
    if meta.get('class_order')!=list(CLASSES):raise ValueError('class order mismatch')
    rows=[json.loads(s) for s in (root/'samples.jsonl').read_text().splitlines()]
    if len(rows)!=93:raise ValueError('pilot requires exactly 93 samples')
    seen=set();groups={};hashes={}
    for r in rows:
        if r['id'] in seen:raise ValueError('duplicate sample id')
        seen.add(r['id'])
        if r.get('label') not in CLASSES or r.get('source_type')!='external_real':raise ValueError('unapproved classification source')
        if (r['role'],r['official_split'],r['training_candidate']) not in (('train','train',True),('external_val','test',False)):
            raise ValueError('split eligibility mismatch')
        for mapping,key in ((groups,'source_group'),(hashes,'original_sha256'),(hashes,'image_sha256')):
            old=mapping.setdefault(r[key],r['role'])
            if old!=r['role']:raise ValueError('cross split duplicate')
        if any(r.get(k) is not None for k in ('depth','intrinsics','camera_pose','action')):raise ValueError('unexpected 3D/action data')
        p=Path(r['image']).resolve(strict=True)
        if not p.is_relative_to(root/'images') or digest(p)!=r['image_sha256']:raise ValueError('prepared image path/hash mismatch')
        with Image.open(p) as im:
            if im.mode!='RGB' or im.size!=(512,512):raise ValueError('unexpected prepared RGB dimensions')
            im.verify()
    for role,counts in [('train',[15,16,17,12]),('external_val',[10,9,9,5])]:
        actual=[sum(r['role']==role and r['label']==c for r in rows) for c in CLASSES]
        if actual!=counts:raise ValueError('approved class counts changed')
    return rows,meta


def gpu_info():
    r=subprocess.run(['nvidia-smi','--query-gpu=index,memory.free,memory.total','--format=csv,noheader,nounits'],
                     check=True,capture_output=True,text=True,timeout=3)
    lines=[x.strip().split(',') for x in r.stdout.splitlines() if x.strip()]
    if len(lines)!=1:raise RuntimeError('expected one visible physical GPU')
    gpu={'index':int(lines[0][0]),'free_mib':float(lines[0][1]),'total_mib':float(lines[0][2])}
    r=subprocess.run(['nvidia-smi','--query-compute-apps=pid,process_name,used_memory','--format=csv,noheader,nounits'],
                     check=True,capture_output=True,text=True,timeout=3)
    gpu['compute_processes']=[x for x in r.stdout.splitlines() if x.strip()]
    return gpu


def extract(prepared,out,rustdesk_baseline=None):
    rows,prep=prepared_rows(prepared);out=Path(out);out.mkdir(parents=True,exist_ok=False)
    previous={k:os.environ.get(k) for k in ('HF_HUB_OFFLINE','TRANSFORMERS_OFFLINE')}
    os.environ.update(HF_HUB_OFFLINE='1',TRANSFORMERS_OFFLINE='1')
    start=time.monotonic();summary={'status':'running','pid':os.getpid(),'prepared':str(Path(prepared).resolve()),
        'prepared_spec_sha256':digest(Path(prepared)/'preprocessing.json'),'model':MODEL,'revision':REV,
        'previous_offline_env':previous,'nvml_samples':[]}
    stop=threading.Event();monitor=None;old=signal.getsignal(signal.SIGALRM)
    def timeout(signum,frame):raise TimeoutError('600s extraction deadline')
    signal.signal(signal.SIGALRM,timeout);signal.alarm(600)
    try:
        gpu=gpu_info();summary['gpu_before']=gpu
        baseline=json.loads(Path(rustdesk_baseline).read_text()) if rustdesk_baseline else None
        summary['gpu_guard']=guard(gpu,baseline)
        if rustdesk_baseline:summary['rustdesk_baseline_sha256']=digest(rustdesk_baseline)
        import torch
        import transformers
        from transformers import AutoProcessor,SmolVLMModel
        torch.cuda.reset_peak_memory_stats()
        def sample_gpu():
            while not stop.is_set():
                try:
                    g=gpu_info();summary['nvml_samples'].append(dict(t=time.monotonic()-start,**g))
                except Exception as e:summary.setdefault('nvml_errors',[]).append(str(e))
                stop.wait(1.)
        monitor=threading.Thread(target=sample_gpu,daemon=True);monitor.start()
        proc=AutoProcessor.from_pretrained(MODEL,revision=REV,local_files_only=True)
        proc.image_processor.do_image_splitting=False;proc.image_processor.size={'longest_edge':512}
        summary['processor_config']=proc.to_dict()
        snapshot=Path.home()/'.cache/huggingface/hub/models--HuggingFaceTB--SmolVLM2-500M-Video-Instruct/snapshots'/REV
        summary['config_sha256']={p.name:digest(p) for p in snapshot.glob('*.json')}
        model=SmolVLMModel.from_pretrained(MODEL,revision=REV,local_files_only=True,dtype=torch.float16).to('cuda').eval()
        model.requires_grad_(False)
        prompt=proc.apply_chat_template([{'role':'user','content':[{'type':'image'},{'type':'text','text':PROMPT}]}],
                                        add_generation_prompt=True,tokenize=False)
        features=[];latencies=[]
        for i,r in enumerate(rows):
            t=time.monotonic()
            with Image.open(r['image']) as im:batch=proc(text=prompt,images=[im.convert('RGB')],return_tensors='pt')
            batch=batch.to(device='cuda',dtype=torch.float16)
            with torch.inference_mode():feature=model(**batch,use_cache=False).last_hidden_state[0,-1].float().cpu().numpy()
            if feature.shape!=(960,) or not np.isfinite(feature).all():raise ValueError('feature shape/finite check failed')
            features.append(feature);latencies.append(time.monotonic()-t)
            if i==2:print('first3 sanity passed; continuing approved 93-crop pilot',flush=True)
            if (i+1)%10==0 or i==len(rows)-1:print(f'features {i+1}/{len(rows)} elapsed {time.monotonic()-start:.1f}s',flush=True)
        np.savez(out/'features.npz',x=np.stack(features),y=np.array([CLASSES.index(r['label']) for r in rows]),
                 ids=np.array([r['id'] for r in rows]),roles=np.array([r['role'] for r in rows]))
        (out/'samples.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
        summary.update(status='complete',count=len(rows),feature_shape=[len(rows),960],dtype='float32',
            torch_version=torch.__version__,transformers_version=transformers.__version__,
            allocated_mib=torch.cuda.memory_allocated()/1024**2,reserved_mib=torch.cuda.memory_reserved()/1024**2,
            peak_allocated_mib=torch.cuda.max_memory_allocated()/1024**2,
            peak_reserved_mib=torch.cuda.max_memory_reserved()/1024**2,
            latency_s=latencies,feature_sha256=digest(out/'features.npz'),samples_sha256=digest(out/'samples.jsonl'))
    except BaseException as e:
        summary.update(status='error',error=f'{type(e).__name__}: {e}');raise
    finally:
        signal.alarm(0);signal.signal(signal.SIGALRM,old);stop.set()
        if monitor:monitor.join(7)
        summary['wall_time_s']=time.monotonic()-start
        (out/'extraction.json').write_text(json.dumps(summary,indent=2,default=str))


def train(features,out):
    features=Path(features);out=Path(out)
    meta=json.loads((features/'extraction.json').read_text())
    if meta.get('status')!='complete' or meta.get('feature_sha256')!=digest(features/'features.npz'):
        raise ValueError('incomplete/changed feature cache')
    if meta.get('samples_sha256')!=digest(features/'samples.jsonl'):raise ValueError('feature sample metadata changed')
    rows=[json.loads(s) for s in (features/'samples.jsonl').read_text().splitlines()]
    # Re-validate the prepared data/roles against its pinned spec before fitting.
    original,_=prepared_rows(meta['prepared'])
    if original!=rows or meta['prepared_spec_sha256']!=digest(Path(meta['prepared'])/'preprocessing.json'):
        raise ValueError('feature/prepared provenance mismatch')
    with np.load(features/'features.npz',allow_pickle=False) as z:
        x=z['x'];y=z['y'];ids=z['ids'];roles=z['roles']
    if x.shape!=(93,960) or not np.isfinite(x).all() or list(ids)!=[r['id'] for r in rows]:raise ValueError('feature identity/shape mismatch')
    if list(roles)!=[r['role'] for r in rows] or not np.array_equal(y,[CLASSES.index(r['label']) for r in rows]):raise ValueError('feature labels/roles mismatch')
    tr=roles=='train';va=roles=='external_val'
    if int(tr.sum())!=60 or int(va.sum())!=33:raise ValueError('frozen split changed')
    out.mkdir(parents=True,exist_ok=False)
    (out/'protocol.json').write_text(json.dumps(dict(alpha=1.,head='NumPy class-balanced dual ridge',
        class_order=CLASSES,class_weight='n/(4*n_class)',zero_variance_std=1.,bias_regularized=False,
        tie='first class in fixed order',train_n=60,val_n=33,feature_sha256=meta['feature_sha256']),indent=2))
    t=time.monotonic();model=fit(x[tr],y[tr])
    np.savez(out/'ridge.npz',**model)
    raw=scores(model,x[va]);pred=raw.argmax(1)
    valrows=[r for r,keep in zip(rows,va) if keep]
    (out/'predictions.jsonl').write_text(''.join(json.dumps(dict(id=r['id'],truth=r['label'],pred=CLASSES[int(p)],
        raw_scores=v.tolist(),scores_are_probabilities=False))+'\n' for r,p,v in zip(valrows,pred,raw)))
    result=report(y[va],pred);result.update(training_n=60,head='NumPy class-balanced dual ridge',alpha=1.,
        class_weight='n/(4*n_class)',zero_variance_std=1.,bias_regularized=False,tie='first class in fixed order',
        feature_sha256=meta['feature_sha256'],scaler_fit_on='train only',evaluation_role='visually selected WaRP external_val',
        real_product_validated=False,model_deployed=False,wall_time_s=time.monotonic()-t,
        training_objective=float(model['objective']),normal_gradient_max=float(model['gradient_max']))
    (out/'metrics.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=['extract','train']);p.add_argument('input');p.add_argument('out');p.add_argument('--rustdesk-baseline')
    a=p.parse_args();extract(a.input,a.out,a.rustdesk_baseline) if a.mode=='extract' else train(a.input,a.out)
