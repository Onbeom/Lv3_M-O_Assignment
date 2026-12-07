#!/usr/bin/env python3
"""Apply explicit visual decisions and link external crops to the preserved geometry pilot."""
from collections import Counter,defaultdict
import json
from pathlib import Path
from external_ingest import sha


def validate(rows):
    groups=defaultdict(set);hashes=defaultdict(set);ids=set()
    for r in rows:
        if r['id'] in ids:raise ValueError('duplicate sample id')
        ids.add(r['id']);groups[r['source_group']].add(r['role']);hashes[r['rgb_sha256']].add(r['role'])
        if r['source_type']=='external_real':
            if any(r.get(k) is not None for k in ('depth','intrinsics','camera_pose','action')):
                raise ValueError('invented external 3D/action annotation')
            if r['official_split']=='test' and r['role']!='external_val':
                raise ValueError('official test cannot enter training')
            if r['label']=='pack' and r.get('source_class') not in ('milk-cardboard','juice-cardboard'):
                raise ValueError('only visually verified beverage-carton subclasses can map to pack')
    if any(len(v)>1 for v in groups.values()):raise ValueError('source scene split leakage')
    if any(len(v)>1 for v in hashes.values()):raise ValueError('exact RGB cross-split leakage')


def finalize(root,pilot,decisions):
    root=Path(root).resolve();pilot=Path(pilot).resolve();c=root/'curation'
    candidates=[json.loads(x) for x in (c/'candidates.jsonl').read_text().splitlines()]
    decisions=json.loads(Path(decisions).read_text());expected={r['id'] for r in candidates}
    if set(decisions)!=expected:raise ValueError('every candidate needs one explicit review decision')
    rows=[];rejected=[]
    for r in candidates:
        d=decisions[r['id']]
        if not d.get('reason') or d.get('decision') not in ('accept','quarantine'):raise ValueError('invalid review')
        if d['decision']!='accept':rejected.append(dict(id=r['id'],reason=d['reason']));continue
        path=c/r['image']
        if sha(path)!=r['sha256']:raise ValueError('candidate changed since review')
        rows.append(dict(r,id='warp:'+r['id'],image=str(path),rgb_sha256=r['sha256'],
            sample_kind='classification_crop',crop_xyxy=[0,0,r['width'],r['height']],review=d,
            label_scope='generic beverage-can appearance' if r['label']=='can' else
                'transparent beverage-bottle appearance; PET material unverified' if r['label']=='pet' else
                'visually verified milk/juice beverage carton; exact product unverified' if r['label']=='pack' else
                'selected non-target packaging; not exhaustive unknown coverage',
            training_candidate=r['role']=='train',original_bbox=None,segmentation=None))
    # Near duplicates remain auditable: both sides must be quarantined until explicitly cleared.
    audit=json.loads((c/'audit.json').read_text());accepted={r['id'].split(':',1)[1] for r in rows}
    if any(p['a'] in accepted or p['b'] in accepted for p in audit['near_duplicate_pairs']):
        raise ValueError('unresolved near-duplicate candidate; quarantine both')
    for line in (pilot/'labels.jsonl').read_text().splitlines():
        r=json.loads(line);rgb=pilot/'frames'/f'{r["id"]}_rgb.jpg'
        rows.append(dict(id='isaac:products_pilot20:'+r['id'],dataset='products_geometry_pilot20',
            source_type='isaac_synthetic',sample_kind='multi_object_scene',image=str(rgb),rgb_sha256=sha(rgb),
            source_group='isaac:products_pilot20:'+r['id'],role='geometry_check_only',training_candidate=False,
            objects=r['objects'],depth=str(pilot/'frames'/f'{r["id"]}_depth.png'),
            segmentation=str(pilot/'frames'/f'{r["id"]}_mask.png'),
            intrinsics={'source':str(pilot/'meta.json')},
            camera_pose={'eye':r['camera_eye'],'optical_rotation_world':r['optical_rotation_world']},
            action=None,labels_source=str(pilot/'labels.jsonl'),labels_source_sha256=sha(pilot/'labels.jsonl')))
    validate(rows)
    for r in rows:
        if not Path(r['image']).is_file():raise ValueError('missing image')
    out=root/'linked_v1';out.mkdir(exist_ok=False)
    (out/'manifest.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
    (out/'train_candidates.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows if r['training_candidate']))
    (out/'external_val.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows if r['role']=='external_val'))
    report=dict(total=len(rows),by_source=dict(Counter(r['source_type'] for r in rows)),
        by_role=dict(Counter(r['role'] for r in rows)),
        accepted_external_labels=dict(Counter(r['label'] for r in rows if r['source_type']=='external_real')),
        rejected=rejected,external_depth_action_null=True,source_group_cross_split=0,exact_sha_cross_split=0,
        model_training_executed=False,geometry_pilot_training_eligible=False,
        note='Data linkage only; split/sample-kind aware consumer required. Visually reviewed external_val is not a blind product test.')
    (out/'validation.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))

if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root');p.add_argument('pilot');p.add_argument('decisions')
    a=p.parse_args();finalize(a.root,a.pilot,a.decisions)
