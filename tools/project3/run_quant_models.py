#!/usr/bin/env python3
"""Sequential, bounded FP16/int8 train-only probes. No fitting, validation or deployment."""
import json
import os
from pathlib import Path
import sys
import numpy as np
from run_quant_probe import supervise
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'sim/recycle_synth'))
from external_consumer import digest
from quant_model_probe import compare_features
from external_ridge import scores
from prepare_quant_train3 import load_input


def main():
    base=ROOT/'artifacts/quantization_v1';out=base/'model_probe1';out.mkdir(exist_ok=False)
    env=os.environ.copy();env.update(PYTHONPATH=str(base/'deps'),HF_HUB_OFFLINE='1',TRANSFORMERS_OFFLINE='1',PYTHONDONTWRITEBYTECODE='1',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1')
    rows,reference,input_record=load_input(base/'train3_input')
    report=dict(status='running',validation=False,training=False,operational_change=False)
    try:
        vectors={};records={}
        for mode in ('fp16','int8'):
            command=['/home/pa4/IsaacLab/.venv/bin/python',str(ROOT/'sim/recycle_synth/quant_model_probe.py'),mode,
                str(base/'train3_input'),str(base/'deps'),str(base/'install_manifest.json'),
                str(ROOT/'artifacts/external_training_v1/rustdesk_baseline.json'),str(out/mode)]
            supervisor=supervise(command,env,ROOT,out/(mode+'.log'),out/(mode+'_supervisor.json'))
            if supervisor['status']!='complete' or not supervisor['child_exited']:raise RuntimeError(mode+' child failed')
            rec=json.loads((out/mode/'probe.json').read_text())
            if rec['status']!='complete' or rec['feature_sha256']!=digest(out/mode/'features.npz'):raise ValueError('incomplete output')
            records[mode]=rec
            with np.load(out/mode/'features.npz',allow_pickle=False) as z:
                if list(z['ids'])!=rec['sample_ids']:raise ValueError('sample id mismatch')
                vectors[mode]=z['x'].copy()
            if mode=='fp16':
                report['cached_fp16_comparison']=compare_features(reference,vectors['fp16'])
                if max(report['cached_fp16_comparison']['max_abs'])>1e-5:raise ValueError('FP16 invariance failed; int8 blocked')
        if records['fp16']['sample_ids']!=records['int8']['sample_ids'] or records['fp16']['input_hashes']!=records['int8']['input_hashes'] or records['fp16']['prompt']!=records['int8']['prompt']:
            raise ValueError('FP16/int8 input protocol mismatch')
        report['feature_difference']=compare_features(vectors['fp16'],vectors['int8'])
        head=ROOT/'artifacts/external_training_v1/ridge/ridge.npz';report['existing_head_sha256']=digest(head)
        with np.load(head,allow_pickle=False) as z:head_model={k:z[k] for k in z.files}
        raw={mode:scores(head_model,x) for mode,x in vectors.items()}
        report['raw_head_scores_not_probabilities']={mode:x.tolist() for mode,x in raw.items()}
        report['head_argmax_consistency']=(raw['fp16'].argmax(1)==raw['int8'].argmax(1)).tolist()
        report['modes']={mode:{k:r[k] for k in ('sample_ids','peak_allocated_mib','peak_reserved_mib','parameter_bytes','latency_ms','wall_time_s')} for mode,r in records.items()}
        report['status']='complete';report['limitations']='Three train inputs only. No accuracy/real-product/LLM-STT concurrency result. No current VLA/head compatibility guarantee.'
    except BaseException as e:report.update(status='error',error=f'{type(e).__name__}: {e}');raise
    finally:(out/'comparison.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2))

if __name__=='__main__':main()
