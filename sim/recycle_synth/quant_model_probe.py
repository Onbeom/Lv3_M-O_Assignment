#!/usr/bin/env python3
"""One frozen SmolVLM FP16 or int8 child, fixed three train images only."""
import argparse
import json
import os
from pathlib import Path
import time
import numpy as np
from external_consumer import MODEL,REV,PROMPT,digest
from external_experiment import gpu_info
from external_gpu_guard import guard
from prepare_quant_train3 import load_input
from quant_kernel_probe import validate_deps


def compare_features(a,b):
    a=np.asarray(a,np.float64);b=np.asarray(b,np.float64)
    if a.shape!=b.shape or a.shape!=(3,960) or not np.isfinite(a).all() or not np.isfinite(b).all():raise ValueError('invalid 3x960 features')
    na=np.linalg.norm(a,axis=1);nb=np.linalg.norm(b,axis=1)
    if np.any(na==0) or np.any(nb==0):raise ValueError('zero feature')
    return dict(cosine=(np.sum(a*b,axis=1)/(na*nb)).tolist(),relative_l2=(np.linalg.norm(a-b,axis=1)/na).tolist(),
                max_abs=np.max(np.abs(a-b),axis=1).tolist())


def run(mode,prepared,target,manifest,baseline,out):
    if mode not in ('fp16','int8'):raise ValueError('unsupported mode')
    target=validate_deps(target,manifest);rows,_,input_record=load_input(prepared)
    out=Path(out);out.mkdir(parents=True,exist_ok=False)
    r=dict(status='running',pid=os.getpid(),mode=mode,sample_ids=[v['id'] for v in rows],model=MODEL,revision=REV,
           prepared_sha256=digest(Path(prepared)/'input.json'),seed=20261203,training=False,validation=False,latency_ms=[],gpu_samples=[])
    start=time.monotonic()
    try:
        os.environ.update(HF_HUB_OFFLINE='1',TRANSFORMERS_OFFLINE='1')
        r['guard']=guard(gpu_info(),json.loads(Path(baseline).read_text()))
        import torch
        import bitsandbytes as bnb
        import accelerate
        from PIL import Image
        import transformers
        from transformers import AutoProcessor,SmolVLMModel,BitsAndBytesConfig
        for module in (bnb,accelerate):
            if not Path(module.__file__).resolve().is_relative_to(target):raise ValueError('dependency import escaped target')
        torch.manual_seed(r['seed']);torch.cuda.reset_peak_memory_stats()
        proc=AutoProcessor.from_pretrained(MODEL,revision=REV,local_files_only=True)
        proc.image_processor.do_image_splitting=False;proc.image_processor.size={'longest_edge':512}
        kwargs=dict(revision=REV,local_files_only=True,dtype=torch.float16,device_map={'':0},output_loading_info=True)
        if mode=='int8':
            config=BitsAndBytesConfig(load_in_8bit=True,llm_int8_threshold=6.,llm_int8_has_fp16_weight=False,llm_int8_enable_fp32_cpu_offload=False)
            kwargs['quantization_config']=config;r['quant_config']=config.to_dict()
        model,info=SmolVLMModel.from_pretrained(MODEL,**kwargs)
        r['loading_info']=info
        if any(info.get(k) for k in ('missing_keys','mismatched_keys','error_msgs')) or set(info.get('unexpected_keys',[]))-{'lm_head.weight'}:
            raise ValueError('unexpected weight loading report')
        if any(p.device.type!='cuda' for p in model.parameters()):raise ValueError('CPU/disk parameter offload not allowed')
        model.eval();model.requires_grad_(False)
        r['int8_modules']=[dict(name=n,weight_dtype=str(m.weight.dtype)) for n,m in model.named_modules() if isinstance(m,bnb.nn.Linear8bitLt)]
        if mode=='int8' and (not r['int8_modules'] or any(m['weight_dtype']!='torch.int8' for m in r['int8_modules'])):raise ValueError('int8 conversion missing')
        if mode=='fp16' and r['int8_modules']:raise ValueError('FP16 unexpectedly quantized')
        r['parameter_bytes']=sum(p.numel()*p.element_size() for p in model.parameters())
        r['runtime_versions']=dict(torch=torch.__version__,transformers=transformers.__version__,bnb=bnb.__version__,accelerate=accelerate.__version__)
        r['gpu_samples'].append(gpu_info())
        prompt=proc.apply_chat_template([{'role':'user','content':[{'type':'image'},{'type':'text','text':PROMPT}]}],add_generation_prompt=True,tokenize=False)
        r['prompt']=prompt;r['processor_config']=proc.to_dict();r['input_hashes']=[];features=[]
        for index,row in enumerate(rows):
            with Image.open(row['image']) as im:batch=proc(text=prompt,images=[im.convert('RGB')],return_tensors='pt')
            import hashlib
            r['input_hashes'].append({k:hashlib.sha256(v.cpu().numpy().tobytes()).hexdigest() for k,v in batch.items()})
            batch=batch.to(device='cuda',dtype=torch.float16)
            if index==0:
                with torch.inference_mode():model(**batch,use_cache=False)
                torch.cuda.synchronize()
            torch.cuda.synchronize();t=time.monotonic()
            with torch.inference_mode():feature=model(**batch,use_cache=False).last_hidden_state[0,-1].float().cpu().numpy()
            torch.cuda.synchronize();r['latency_ms'].append((time.monotonic()-t)*1000)
            if feature.shape!=(960,) or not np.isfinite(feature).all():raise ValueError('invalid feature')
            features.append(feature);r['gpu_samples'].append(gpu_info())
        np.savez(out/'features.npz',x=np.stack(features),ids=np.array(r['sample_ids']))
        r.update(status='complete',feature_sha256=digest(out/'features.npz'),
            allocated_mib=torch.cuda.memory_allocated()/1024**2,reserved_mib=torch.cuda.memory_reserved()/1024**2,
            peak_allocated_mib=torch.cuda.max_memory_allocated()/1024**2,peak_reserved_mib=torch.cuda.max_memory_reserved()/1024**2)
    except BaseException as e:r.update(status='error',error=f'{type(e).__name__}: {e}');raise
    finally:
        r['wall_time_s']=time.monotonic()-start;(out/'probe.json').write_text(json.dumps(r,indent=2,default=str))

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('mode',choices=('fp16','int8'))
    for n in ('prepared','target','manifest','baseline','out'):p.add_argument(n)
    a=p.parse_args();run(a.mode,a.prepared,a.target,a.manifest,a.baseline,a.out)
