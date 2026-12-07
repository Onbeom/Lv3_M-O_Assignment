"""Validate all visual decisions and write source-separated accepted manifests."""
from collections import Counter,defaultdict
import json
from pathlib import Path
from external_ingest import sha
from external_prepare import decode


def finalize(root):
    root=Path(root);out=root/'accepted';out.mkdir(exist_ok=False)
    records=[json.loads(x) for x in (root/'candidates.jsonl').read_text().splitlines()]
    decisions=[json.loads(x) for x in (root/'decisions.jsonl').read_text().splitlines()]
    if len(records)!=240 or len(decisions)!=240 or len({r['id'] for r in records})!=240 or len({d['id'] for d in decisions})!=240:raise ValueError('complete unique decisions required')
    decisions={r['id']:r for r in decisions}
    if set(decisions)!={r['id'] for r in records}:raise ValueError('decision identities mismatch')
    source_roles={};group_roles={};accepted=[];quarantine=[]
    for r in records:
        d=decisions[r['id']]
        if d.get('label')!=r['label'] or d.get('decision') not in ('accept','quarantine') or not d.get('reason'):raise ValueError('invalid visual decision')
        p=(root/r['image']).resolve(strict=True)
        if not p.is_relative_to(root/'images') or sha(p)!=r['sha256']:raise ValueError('candidate file changed')
        im=decode(p.read_bytes())
        if im.size!=(r['width'],r['height']):raise ValueError('candidate dimensions changed')
        if r['official_split']!='train' or r['role'] not in ('train','dev','holdout'):raise ValueError('unexpected source split')
        if any(r.get(k) is not None for k in ('depth','intrinsics','camera_pose','action')):raise ValueError('external 3D/action fabricated')
        for mapping,key in ((source_roles,'source_scene'),(group_roles,'temporal_group')):
            prior=mapping.setdefault(r[key],r['role'])
            if prior!=r['role']:raise ValueError('cross split scene/group')
        new=dict(r,review=d['decision'],review_reason=d['reason'],training_candidate=r['role']=='train' and d['decision']=='accept',
                 image=str(p),material_verified=False,exact_user_product_verified=False)
        if d['decision']=='accept':
            if r['review']!='pending':raise ValueError('cannot accept duplicate quarantine without separate review')
            accepted.append(new)
        else:quarantine.append(new)
    # Repeat temporal embargo on accepted subset, independent of metadata generator.
    for i,a in enumerate(accepted):
        for b in accepted[:i]:
            if a['capture_camera']==b['capture_camera'] and a['capture_day']==b['capture_day'] and a['role']!=b['role'] and abs(a['capture_second']-b['capture_second'])<=600:raise ValueError('cross split temporal proximity')
    for role in ('train','dev','holdout'):
        (out/(role+'.jsonl')).write_text(''.join(json.dumps(r)+'\n' for r in accepted if r['role']==role))
    (out/'manifest.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in accepted));(out/'quarantine.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in quarantine))
    report=dict(status='complete_curation',accepted=len(accepted),quarantine=len(quarantine),all_files_verified=len(records),
        label_counts=dict(Counter(r['label'] for r in accepted)),role_label_counts=dict(Counter(r['role']+'/'+r['label'] for r in accepted)),
        source_group_cross_split=0,temporal_embargo_seconds=600,temporal_conflicts=0,
        input_sha256={n:sha(root/n) for n in ('candidates.jsonl','decisions.jsonl','audit.json')},
        training_executed=False,holdout_predictions=0,model_selection_allowed=False,
        note='dev lacks pack; no 4-candidate model selection. Source material/identity not physically verified. Independent real product test still required.')
    (out/'validation.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2));return report

if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root');a=p.parse_args();finalize(Path(a.root).resolve())
