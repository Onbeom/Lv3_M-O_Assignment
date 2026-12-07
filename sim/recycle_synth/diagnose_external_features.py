#!/usr/bin/env python3
"""Three train-only feature invariance checks. No head fit or val evaluation."""
import argparse
import json
import os
from pathlib import Path
import signal
import time

import numpy as np
from external_consumer import MODEL,REV,PROMPT,digest
from external_experiment import prepared_rows,gpu_info
from external_gpu_guard import guard

ATOL=1e-5


def select_train(rows):
    selected=[]
    for label in ('can','pet','pack'):
        candidates=sorted((r for r in rows if r['role']=='train' and r['label']==label),key=lambda r:r['id'])
        if not candidates:raise ValueError('missing train class '+label)
        selected.append(candidates[0])
    return selected


def compare_array(a,b,tolerance=0.):
    a=np.asarray(a);b=np.asarray(b)
    if a.shape!=b.shape or a.dtype!=b.dtype or not np.isfinite(a).all() or not np.isfinite(b).all():
        raise ValueError('array shape/dtype/finite mismatch')
    difference=float(np.max(np.abs(a.astype(np.float64)-b.astype(np.float64)))) if a.size else 0.
    return {'pass':difference<=tolerance,'max_abs':difference,'shape':list(a.shape),'dtype':str(a.dtype)}


def diagnose(prepared,features,baseline,out):
    os.environ.update(HF_HUB_OFFLINE='1',TRANSFORMERS_OFFLINE='1')
    rows,meta=prepared_rows(prepared);chosen=select_train(rows);features=Path(features);out=Path(out)
    prior=json.loads((features/'extraction.json').read_text())
    if prior['status']!='complete' or prior['feature_sha256']!=digest(features/'features.npz'):raise ValueError('unverified old features')
    if prior['prepared_spec_sha256']!=digest(Path(prepared)/'preprocessing.json'):raise ValueError('prepared spec mismatch')
    with np.load(features/'features.npz',allow_pickle=False) as z:
        old_features={str(k):v.copy() for k,v in zip(z['ids'],z['x']) if str(k) in {r['id'] for r in chosen}}
    if len(old_features)!=3:raise ValueError('missing selected cached train feature')
    out.mkdir(parents=True,exist_ok=False)
    record={'status':'running','pid':os.getpid(),'sample_ids':[r['id'] for r in chosen],
        'selection':'lexicographically first train sample per can/pet/pack; no predictions used',
        'feature_atol':ATOL,'tensor_atol':0.,'val_evaluated':False,'head_trained':False,'checks':[]}
    start=time.monotonic();handler=signal.getsignal(signal.SIGALRM)
    def alarm(signum,frame):raise TimeoutError('diagnostic 600s soft deadline')
    signal.signal(signal.SIGALRM,alarm);signal.alarm(600)
    try:
        record['gpu_guard']=guard(gpu_info(),json.loads(Path(baseline).read_text()))
        from PIL import Image
        import torch
        from transformers import AutoProcessor,SmolVLMModel
        proc=AutoProcessor.from_pretrained(MODEL,revision=REV,local_files_only=True)
        proc.image_processor.do_image_splitting=False;proc.image_processor.size={'longest_edge':512}
        model,info=SmolVLMModel.from_pretrained(MODEL,revision=REV,local_files_only=True,
                    dtype=torch.float16,output_loading_info=True)
        record['loading_info']={k:list(v) if isinstance(v,(list,set,tuple)) else v for k,v in info.items()}
        unexpected=set(info.get('unexpected_keys',[]))
        if info.get('missing_keys') or info.get('mismatched_keys') or info.get('error_msgs') or unexpected-{'lm_head.weight'}:
            raise ValueError('unexpected model weight loading report')
        model=model.to('cuda').eval();model.requires_grad_(False)
        root_pad=model.config.pad_token_id;text_pad=model.config.text_config.pad_token_id
        record['pad']={'root':root_pad,'text':text_pad,'runtime_padding_idx':model.padding_idx,
            'embedding_vocab':model.get_input_embeddings().num_embeddings,'tokenizer_pad':proc.tokenizer.pad_token_id}
        if model.padding_idx!=text_pad:raise ValueError('runtime/text pad mismatch')
        conversation=[{'role':'user','content':[{'type':'image'},{'type':'text','text':PROMPT}]}]
        a=proc.apply_chat_template(conversation,add_generation_prompt=True,tokenize=False)
        b=proc.apply_chat_template(conversation,add_generation_prompt=True,tokenize=False,
            processor_kwargs={'num_frames':proc.video_processor.num_frames,'fps':proc.video_processor.fps})
        record['prompt_equal']=a==b
        if a!=b:raise ValueError('template routing changed prompt')
        for r in chosen:
            with Image.open(r['image']) as im:
                ba=proc(text=a,images=[im.convert('RGB')],return_tensors='pt')
                bb=proc(text=b,images=[im.convert('RGB')],return_tensors='pt')
            if set(ba)!=set(bb):raise ValueError('processor keys changed')
            tensors={k:compare_array(ba[k].cpu().numpy(),bb[k].cpu().numpy()) for k in ba}
            if not all(c['pass'] for c in tensors.values()):raise ValueError('processor tensor changed')
            ids=ba['input_ids'];mask=ba.get('attention_mask')
            vocab=model.get_input_embeddings().num_embeddings
            if int(ids.min())<0 or int(ids.max())>=vocab:raise ValueError('input token outside actual embeddings')
            if int((ids==model.image_token_id).sum())!=64:raise ValueError('image token count changed')
            ba=ba.to(device='cuda',dtype=torch.float16)
            def forward():
                with torch.inference_mode():return model(**ba,use_cache=False).last_hidden_state[0,-1].float().cpu().numpy()
            model.config.pad_token_id=root_pad
            fa=forward();repeat=forward()
            model.config.pad_token_id=text_pad
            fb=forward();model.config.pad_token_id=root_pad
            checks={'id':r['id'],'tensor_checks':tensors,
                'input_ids_min':int(ids.min()),'input_ids_max':int(ids.max()),
                'text_pad_token_count':int((ids==text_pad).sum()),
                'masked_text_positions':int((mask==0).sum()) if mask is not None else None,
                'repeat':compare_array(fa,repeat,ATOL),'root_pad_only':compare_array(fa,fb,ATOL),
                'cached_train_feature':compare_array(fa,old_features[r['id']],ATOL)}
            record['checks'].append(checks)
            if not all(checks[k]['pass'] for k in ('repeat','root_pad_only','cached_train_feature')):
                raise ValueError('feature invariance tolerance exceeded')
        record['status']='complete';record['all_three_train_checks_passed']=True
        record['note']='This batch1 feature-only probe does not validate generation, padding batches, other tasks, or classification quality.'
    except BaseException as e:
        record.update(status='error',error=f'{type(e).__name__}: {e}');raise
    finally:
        signal.alarm(0);signal.signal(signal.SIGALRM,handler);record['wall_time_s']=time.monotonic()-start
        (out/'diagnostic.json').write_text(json.dumps(record,indent=2,default=str))

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('prepared');p.add_argument('features');p.add_argument('baseline');p.add_argument('out')
    a=p.parse_args();diagnose(a.prepared,a.features,a.baseline,a.out)
