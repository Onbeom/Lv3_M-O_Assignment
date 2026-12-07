#!/usr/bin/env python3
"""Metadata-only source-separated index; never trains or opens image payloads."""
from collections import Counter
import json
from pathlib import Path
from external_expand_audit import capture,bucket
from external_ingest import sha

ROLES=('train','dev','holdout','reference_val')


def normalize(row,source):
    r=dict(row);old_role=r['role']
    if source=='initial93':
        if old_role not in ('train','external_val'):raise ValueError('unexpected original role')
        r['role']='reference_val' if old_role=='external_val' else 'train'
        if r['review'].get('decision')!='accept':raise ValueError('original sample not accepted')
    elif source=='expanded216':
        if old_role not in ('train','dev','holdout') or r['review']!='accept':raise ValueError('expansion sample not accepted')
        r['id']='warp_expand:'+r['id'];r['review']=dict(decision='accept',reason=r['review_reason'])
    else:raise ValueError('unknown source cohort')
    if r['label'] not in ('can','pet','pack','other') or r['license']!='CC0-1.0' or r['source_type']!='external_real':raise ValueError('unapproved category/license/source')
    if r['role']=='train' and r['official_split']!='train':raise ValueError('official test may not train')
    if any(r.get(k) is not None for k in ('depth','intrinsics','camera_pose','action')):raise ValueError('unexpected fabricated 3D/action data')
    c,d,t=capture(r['source_scene'])
    r.update(cohort=source,original_role=old_role,source_group='warp:'+r['source_scene'],temporal_group=bucket(r['source_scene']),
        capture_camera=c,capture_day=d,capture_second=t,sample_kind='classification_crop',
        training_candidate=r['role']=='train',operational_product_validated=False,review_approval_pending=source=='expanded216')
    return r


def validate(rows):
    ids=set();scenes={};hashes={};groups={};legacy_temporal=[]
    for r in rows:
        if r['id'] in ids:raise ValueError('duplicate identity')
        ids.add(r['id'])
        for seen,key in ((scenes,'source_scene'),(hashes,'sha256')):
            prior=seen.setdefault(r[key],r['role'])
            if prior!=r['role']:raise ValueError('cross-role source/hash/temporal group')
        for prior in groups.setdefault(r['temporal_group'],[]):
            if prior['role']!=r['role']:
                if prior['cohort']=='initial93' and r['cohort']=='initial93':legacy_temporal.append([prior['id'],r['id'],r['temporal_group']])
                else:raise ValueError('new cross-role temporal group')
        groups[r['temporal_group']].append(r)
    conflicts=[]
    # Previously evaluated reference_val remains excluded; new splits are conservatively separated.
    for i,a in enumerate(rows):
        for b in rows[:i]:
            if a['role']!=b['role'] and (a['cohort']=='expanded216' or b['cohort']=='expanded216') and a['capture_camera']==b['capture_camera'] and a['capture_day']==b['capture_day'] and abs(a['capture_second']-b['capture_second'])<=600:conflicts.append((a['id'],b['id']))
    if conflicts:raise ValueError('temporal embargo conflict')
    return dict(total=len(rows),label_counts=dict(Counter(r['label'] for r in rows)),role_counts=dict(Counter(r['role'] for r in rows)),
        role_label_counts=dict(Counter(r['role']+'/'+r['label'] for r in rows)),source_cross_role_conflicts=0,new_temporal_conflicts=0,legacy_temporal_cross_role_pairs=legacy_temporal)


def build(initial,expansion,out):
    initial=Path(initial);expansion=Path(expansion);out=Path(out);out.mkdir(parents=True,exist_ok=False)
    inputs={initial/'train_candidates.jsonl':'initial93',initial/'external_val.jsonl':'initial93',expansion/'manifest.jsonl':'expanded216'}
    rows=[normalize(json.loads(line),cohort) for p,cohort in inputs.items() for line in p.read_text().splitlines()]
    result=validate(rows)
    for role in ROLES:(out/(role+'.jsonl')).write_text(''.join(json.dumps(r)+'\n' for r in rows if r['role']==role))
    (out/'manifest.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
    result.update(status='index_only_pending_review',input_sha256={str(p):sha(p) for p in inputs},
        model_selection_allowed=False,training_executed=False,holdout_predictions=0,
        limitations='Old 33 already evaluated and temporally close to some old train: reference only. New dev lacks can/pack. Not a real product holdout. Synthetic scenes excluded from this crop index.')
    (out/'registry.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2));return result

if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser(description=__doc__)
    for n in ('initial','expansion','out'):p.add_argument(n)
    a=p.parse_args();build(a.initial,a.expansion,a.out)
