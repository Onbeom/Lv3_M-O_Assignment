#!/usr/bin/env python3
"""WaRP train258 fixed FP16 baseline (EXTERNAL_V2_TRAIN_PLAN.md). Run any mode only after Lv3 approval.

Order: prepare-train -> extract-train -> fit (freezes model) -> holdout (one shot, global lock).
- One fixed setting: SmolVLM2-500M FP16 frozen, last hidden 960, RGB512/25% black pad, ridge alpha1.
- dev4 and reference_val33 are never opened. Old 60 features are not reused (all 258 forwarded).
- holdout14 images are opened only inside `holdout`, after the freeze is re-verified and the
  global lock file is created exclusively. The lock is never removed: a second attempt, a re-fit
  after an attempt, or a retry after a failure needs a new review decision.
"""
import argparse
from collections import Counter
import json
import os
from pathlib import Path
import signal
import threading
import time

import numpy as np
from PIL import Image,ImageDraw
from external_consumer import CLASSES,SPEC,MODEL,REV,PROMPT,digest
from external_consumer_v2 import prepare as prepare_selected,select_role
from external_experiment import gpu_info
from external_gpu_guard import guard
from external_ridge import fit as ridge_fit,scores,report

HERE=Path(__file__).resolve().parent
REPO=HERE.parents[1]
MANIFEST_SHA='8cebd281aee0dda6a0abfadda7cfecb99b81ef3e3bb7b0ae096f66f955c15055'  # artifacts/external_waste_v2/index_v2/manifest.jsonl
ROOTS=(REPO/'artifacts/external_waste_v1/curation',REPO/'artifacts/external_expand_v1/curation')
EXPECTED={'train':{'can':68,'pet':63,'pack':71,'other':56},'holdout':{'can':2,'pet':5,'pack':3,'other':4}}
LOCK=REPO/'artifacts/external_training_v2/HOLDOUT14_ATTEMPT.json'
TOOL_FILES=('external_baseline_v2.py','external_consumer.py','external_consumer_v2.py','external_dataset_v2.py',
            'external_experiment.py','external_gpu_guard.py','external_ridge.py')
EXTRACT_DEADLINE_S=600
SNAPSHOT=Path.home()/'.cache/huggingface/hub/models--HuggingFaceTB--SmolVLM2-500M-Video-Instruct/snapshots'/REV
SNAPSHOT_FILES=('config.json','model.safetensors','preprocessor_config.json','processor_config.json','tokenizer.json',
                'tokenizer_config.json','chat_template.json')


def model_snapshot_ok(snapshot=None):
    """File presence only (local_files_only cache); the model is not loaded here."""
    snapshot=Path(snapshot or SNAPSHOT)
    missing=[n for n in SNAPSHOT_FILES if not (snapshot/n).resolve().is_file()]
    if missing:raise RuntimeError('model snapshot incomplete (no download allowed): '+','.join(missing))
    return str(snapshot)


def preflight(rustdesk_baseline=None):
    """L3-20 C1: GPU guard + snapshot check before the holdout lock; blocked means no lock, no image opened."""
    baseline=json.loads(Path(rustdesk_baseline).read_text()) if rustdesk_baseline else None
    return dict(gpu_guard=guard(gpu_info(),baseline),model_snapshot=model_snapshot_ok())


def tool_sha():
    return {name:digest(HERE/name) for name in TOOL_FILES}


def counts(rows):
    return {c:sum(r['label']==c for r in rows) for c in CLASSES}


def check_selection(manifest,role,expected,manifest_sha):
    """Metadata only: pinned manifest SHA and frozen per-class counts, before any image is opened."""
    if manifest_sha is not None and digest(manifest)!=manifest_sha:raise ValueError('index_v2 manifest SHA mismatch')
    rows=select_role([json.loads(x) for x in Path(manifest).read_text().splitlines()],role)
    if counts(rows)!=expected[role]:raise ValueError(f'{role} class counts changed: {counts(rows)}')
    return rows


def prepare_role(manifest,role,out,expected=EXPECTED,roots=ROOTS,manifest_sha=MANIFEST_SHA):
    check_selection(manifest,role,expected,manifest_sha)
    meta=prepare_selected(manifest,role,[str(r) for r in roots],out)
    if meta['class_counts']!={c:n for c,n in expected[role].items() if n} or meta['nonselected_image_open_count']!=0:
        raise ValueError('prepared counts mismatch')
    return meta


def load_prepared(root,role,expected=EXPECTED):
    root=Path(root).resolve();meta=json.loads((root/'preprocessing.json').read_text())
    if meta.get('prepared_samples_sha256')!=digest(root/'samples.jsonl'):raise ValueError('prepared manifest SHA mismatch')
    for key,value in SPEC.items():
        if meta.get(key)!=value:raise ValueError('preprocessing spec mismatch: '+key)
    if meta.get('class_order')!=list(CLASSES) or meta.get('selected_role')!=role:raise ValueError('class order/role mismatch')
    rows=[json.loads(s) for s in (root/'samples.jsonl').read_text().splitlines()]
    if counts(rows)!=expected[role] or any(r['role']!=role for r in rows):raise ValueError('prepared role/class counts changed')
    if len({r['id'] for r in rows})!=len(rows):raise ValueError('duplicate sample id')
    for r in rows:
        p=Path(r['image']).resolve(strict=True)
        if not p.is_relative_to(root/'images') or digest(p)!=r['image_sha256']:raise ValueError('prepared image path/hash mismatch')
        with Image.open(p) as im:
            if im.mode!='RGB' or im.size!=(512,512):raise ValueError('unexpected prepared RGB dimensions')
    return rows,meta


def smolvlm_features(rows,summary,log):
    """Fixed frozen-encoder features; same configuration as the approved 93-crop pilot."""
    import torch
    import transformers
    from transformers import AutoProcessor,SmolVLMModel
    torch.cuda.reset_peak_memory_stats()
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
        features.append(feature);latencies.append(time.monotonic()-t)
        if (i+1)%25==0 or i==len(rows)-1:log(f'features {i+1}/{len(rows)}')
    summary.update(torch_version=torch.__version__,transformers_version=transformers.__version__,latency_s=latencies,
        peak_allocated_mib=torch.cuda.max_memory_allocated()/1024**2,peak_reserved_mib=torch.cuda.max_memory_reserved()/1024**2)
    return features


def extract(prepared,role,out,rustdesk_baseline=None,expected=EXPECTED,featurizer=smolvlm_features):
    rows,_=load_prepared(prepared,role,expected);out=Path(out);out.mkdir(parents=True,exist_ok=False)
    previous={k:os.environ.get(k) for k in ('HF_HUB_OFFLINE','TRANSFORMERS_OFFLINE')}
    os.environ.update(HF_HUB_OFFLINE='1',TRANSFORMERS_OFFLINE='1')
    start=time.monotonic();summary={'status':'running','pid':os.getpid(),'role':role,'prepared':str(Path(prepared).resolve()),
        'prepared_spec_sha256':digest(Path(prepared)/'preprocessing.json'),'model':MODEL,'revision':REV,
        'previous_offline_env':previous,'reused_old_features':False,'nvml_samples':[]}
    stop=threading.Event();monitor=None;old=signal.getsignal(signal.SIGALRM)
    def timeout(signum,frame):raise TimeoutError(f'{EXTRACT_DEADLINE_S}s extraction deadline')
    signal.signal(signal.SIGALRM,timeout);signal.alarm(EXTRACT_DEADLINE_S)
    try:
        gpu=gpu_info();summary['gpu_before']=gpu
        baseline=json.loads(Path(rustdesk_baseline).read_text()) if rustdesk_baseline else None
        summary['gpu_guard']=guard(gpu,baseline)  # blocks before the model is loaded
        if rustdesk_baseline:summary['rustdesk_baseline_sha256']=digest(rustdesk_baseline)
        def sample_gpu():
            while not stop.is_set():
                try:summary['nvml_samples'].append(dict(t=time.monotonic()-start,**gpu_info()))
                except Exception as e:summary.setdefault('nvml_errors',[]).append(str(e))
                stop.wait(1.)
        monitor=threading.Thread(target=sample_gpu,daemon=True);monitor.start()
        features=featurizer(rows,summary,lambda m:print(f'{m} elapsed {time.monotonic()-start:.1f}s',flush=True))
        x=np.stack(features).astype(np.float32)
        if x.shape!=(len(rows),960) or not np.isfinite(x).all():raise ValueError('feature shape/finite check failed')
        if np.ptp(x,axis=0).max()==0:raise ValueError('features identical across samples')
        np.savez(out/'features.npz',x=x,y=np.array([CLASSES.index(r['label']) for r in rows]),
                 ids=np.array([r['id'] for r in rows]),roles=np.array([r['role'] for r in rows]))
        (out/'samples.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
        summary.update(status='complete',count=len(rows),feature_shape=list(x.shape),dtype='float32',
            feature_sha256=digest(out/'features.npz'),samples_sha256=digest(out/'samples.jsonl'))
    except BaseException as e:
        summary.update(status='error',error=f'{type(e).__name__}: {e}');raise
    finally:
        signal.alarm(0);signal.signal(signal.SIGALRM,old);stop.set()
        if monitor:monitor.join(7)
        summary['wall_time_s']=time.monotonic()-start
        (out/'extraction.json').write_text(json.dumps(summary,indent=2,default=str))
    return summary


def load_features(features,role,expected=EXPECTED):
    features=Path(features);meta=json.loads((features/'extraction.json').read_text())
    if meta.get('status')!='complete' or meta.get('role')!=role or meta.get('feature_sha256')!=digest(features/'features.npz'):
        raise ValueError('incomplete/changed feature cache')
    if meta.get('samples_sha256')!=digest(features/'samples.jsonl'):raise ValueError('feature sample metadata changed')
    rows=[json.loads(s) for s in (features/'samples.jsonl').read_text().splitlines()]
    original,_=load_prepared(meta['prepared'],role,expected)
    if original!=rows or meta['prepared_spec_sha256']!=digest(Path(meta['prepared'])/'preprocessing.json'):
        raise ValueError('feature/prepared provenance mismatch')
    with np.load(features/'features.npz',allow_pickle=False) as z:x,y,ids,roles=z['x'],z['y'],z['ids'],z['roles']
    if x.shape!=(len(rows),960) or not np.isfinite(x).all() or list(ids)!=[r['id'] for r in rows] or set(roles)!={role}:
        raise ValueError('feature identity/shape mismatch')
    if not np.array_equal(y,[CLASSES.index(r['label']) for r in rows]):raise ValueError('feature labels mismatch')
    return x,y,rows,meta


def fit(features,out,expected=EXPECTED,lock=LOCK):
    if Path(lock).exists():raise RuntimeError('holdout already attempted; re-fit needs a new review decision')
    x,y,rows,meta=load_features(features,'train',expected)
    out=Path(out);out.mkdir(parents=True,exist_ok=False);t=time.monotonic()
    model=ridge_fit(x,y);np.savez(out/'ridge.npz',**model)
    train_pred=scores(model,x).argmax(1)
    protocol=dict(alpha=1.,head='NumPy class-balanced dual ridge',class_order=CLASSES,class_weight='n/(4*n_class)',
        zero_variance_std=1.,bias_regularized=False,tie='first class in fixed order',train_n=len(y),
        train_class_counts=counts(rows),feature_sha256=meta['feature_sha256'],scaler_fit_on='train only',
        model_selection='none (single fixed setting); dev4/reference_val33 never opened',scores_are_probabilities=False)
    (out/'protocol.json').write_text(json.dumps(protocol,indent=2))
    freeze=dict(status='frozen',ridge_sha256=digest(out/'ridge.npz'),protocol_sha256=digest(out/'protocol.json'),
        features_dir=str(Path(features).resolve()),feature_sha256=meta['feature_sha256'],prepared=meta['prepared'],
        prepared_spec_sha256=meta['prepared_spec_sha256'],manifest_sha256=MANIFEST_SHA,tool_sha256=tool_sha(),
        training_objective=float(model['objective']),normal_gradient_max=float(model['gradient_max']),
        train_resubstitution_accuracy=float((train_pred==y).mean()),
        train_resubstitution_note='fit sanity only; not a validation result',wall_time_s=time.monotonic()-t,frozen_at=time.time())
    (out/'freeze.json').write_text(json.dumps(freeze,indent=2));print(json.dumps(freeze,indent=2))
    return freeze


def verify_freeze(fit_dir,expected=EXPECTED):
    fit_dir=Path(fit_dir);freeze=json.loads((fit_dir/'freeze.json').read_text())
    if freeze.get('status')!='frozen' or freeze['ridge_sha256']!=digest(fit_dir/'ridge.npz') or freeze['protocol_sha256']!=digest(fit_dir/'protocol.json'):
        raise ValueError('frozen model files changed')
    if freeze['tool_sha256']!=tool_sha():raise ValueError('tool source changed after freeze')
    x,y,rows,meta=load_features(freeze['features_dir'],'train',expected)
    if meta['feature_sha256']!=freeze['feature_sha256']:raise ValueError('train features changed after freeze')
    with np.load(fit_dir/'ridge.npz',allow_pickle=False) as z:model={k:z[k] for k in z.files}
    return freeze,model


def error_sheet(rows,truth,pred,path):
    wrong=[(r,t,p) for r,t,p in zip(rows,truth,pred) if t!=p]
    sheet=Image.new('RGB',(4*192,max(1,(len(wrong)+3)//4)*212),'white');draw=ImageDraw.Draw(sheet)
    for i,(r,t,p) in enumerate(wrong):
        with Image.open(r['image']) as im:sheet.paste(im.resize((192,192)),((i%4)*192,(i//4)*212))
        draw.text(((i%4)*192+2,(i//4)*212+194),f"{r['id'].split(':')[-1]} {t}->{p}",fill='black')
    sheet.save(path,quality=90)


def holdout(fit_dir,manifest,out,rustdesk_baseline=None,expected=EXPECTED,roots=ROOTS,manifest_sha=MANIFEST_SHA,
            lock=LOCK,featurizer=smolvlm_features):
    freeze,model=verify_freeze(fit_dir,expected)  # no holdout image opened before this point
    check_selection(manifest,'holdout',expected,manifest_sha)
    pre=preflight(rustdesk_baseline)  # C1(a)(b): blocked here leaves no lock; extract keeps its own guard (C1(c))
    out=Path(out)
    if out.exists():raise ValueError('holdout output exists')
    lock=Path(lock);lock.parent.mkdir(parents=True,exist_ok=True)
    try:fd=os.open(lock,os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o444)
    except FileExistsError:raise RuntimeError('holdout14 already attempted; another attempt needs a new review decision') from None
    with os.fdopen(fd,'w') as f:
        json.dump(dict(pid=os.getpid(),started_at=time.time(),fit_dir=str(Path(fit_dir).resolve()),out=str(out.resolve()),
                       ridge_sha256=freeze['ridge_sha256'],auto_retry=False),f,indent=2)
    out.mkdir(parents=True)
    result=dict(status='running',fit_dir=str(Path(fit_dir).resolve()),ridge_sha256=freeze['ridge_sha256'],preflight=pre)
    try:
        prepare_role(manifest,'holdout',out/'prepared',expected,roots,manifest_sha)
        extract(out/'prepared','holdout',out/'features',rustdesk_baseline,expected,featurizer)
        x,y,rows,_=load_features(out/'features','holdout',expected)
        raw=scores(model,x);pred=raw.argmax(1)
        (out/'predictions.jsonl').write_text(''.join(json.dumps(dict(id=r['id'],truth=r['label'],pred=CLASSES[int(p)],
            raw_scores=v.tolist(),scores_are_probabilities=False))+'\n' for r,p,v in zip(rows,pred,raw)))
        error_sheet(rows,[CLASSES[int(t)] for t in y],[CLASSES[int(p)] for p in pred],out/'errors.jpg')
        result.update(report(y,pred),status='complete',evaluation_role='WaRP holdout14 (one shot)',holdout_n=len(y),
            training_n=int(freeze_train_n(fit_dir)),real_product_validated=False,model_deployed=False,
            limitation='14 WaRP crops; not a real product, wrist-camera or distractor-rejection test')
    except BaseException as e:
        result.update(status='error',error=f'{type(e).__name__}: {e}');raise
    finally:
        (out/'metrics.json').write_text(json.dumps(result,indent=2,default=str))
    print(json.dumps(result,indent=2,default=str));return result


def freeze_train_n(fit_dir):
    return json.loads((Path(fit_dir)/'protocol.json').read_text())['train_n']


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    sub=p.add_subparsers(dest='mode',required=True)
    a=sub.add_parser('prepare-train');a.add_argument('manifest');a.add_argument('out')
    a=sub.add_parser('extract-train');a.add_argument('prepared');a.add_argument('out');a.add_argument('--rustdesk-baseline')
    a=sub.add_parser('fit');a.add_argument('features');a.add_argument('out')
    a=sub.add_parser('holdout');a.add_argument('fit_dir');a.add_argument('manifest');a.add_argument('out');a.add_argument('--rustdesk-baseline')
    a=p.parse_args()
    if a.mode=='prepare-train':print(json.dumps(prepare_role(a.manifest,'train',a.out),indent=2))
    elif a.mode=='extract-train':print(json.dumps(extract(a.prepared,'train',a.out,a.rustdesk_baseline),indent=2,default=str)[:4000])
    elif a.mode=='fit':fit(a.features,a.out)
    else:holdout(a.fit_dir,a.manifest,a.out,a.rustdesk_baseline)
