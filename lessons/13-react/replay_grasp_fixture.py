#!/usr/bin/env python3
"""Diagnostic replay of the approved 20-frame synthetic depth fixture through recycle_grasp_candidate.

Annotated bboxes/classes are oracle region inputs (no semantic model). Reports association rate and
posture distribution only (L3-21 C8); not an accuracy, detection or grasp-success measure.
"""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import numpy as np
from PIL import Image
from recycle_grasp_candidate import grasp_candidates

HINT={'can':'can','pet':'pet','pack':'pack'}


def replay(source,out):
    source=Path(source).resolve(strict=True);out=Path(out);out.mkdir(parents=True,exist_ok=False)
    meta=json.loads((source/'meta.json').read_text());rows=[json.loads(x) for x in (source/'labels.jsonl').read_text().splitlines()]
    if meta['dataset']!='geometry_pilot' or len(rows)!=20:raise ValueError('requires existing reviewed 20-frame pilot')
    frames=[];items=[]
    for row in rows:
        with Image.open(source/'frames'/(row['id']+'_depth.png')) as im:depth=np.array(im)
        t=np.eye(4);t[:3,:3]=row['optical_rotation_world'];t[:3,3]=row['camera_eye']
        objs=row['objects'];regions=[o['bbox2d'] for o in objs]
        res=grasp_candidates(regions,depth,'mm',meta['K'],t,[0,0,1,0],np.ones(depth.shape,bool),
                             dict.fromkeys(('color','depth','info','tf'),10.),10.,True,[HINT.get(o['cls']) for o in objs])
        for o,r in zip(objs,res):
            items.append(dict(frame=row['id'],annotation_cls=o['cls'],annotation_lying=o['lying'],annotation_state=o['state'],
                screen_clipped=o['screen_clipped'],decision=r['decision'],reason=r['reason'],posture=r.get('posture'),
                yaw_defined=r['yaw_defined'],top_height_m=r.get('top_height_m'),plane_length_m=r.get('plane_length_m')))
        frames.append(dict(frame=row['id'],results=res))
    key=lambda i:f"{i['annotation_cls']}/{'lying' if i['annotation_lying'] else 'standing'}/{i['annotation_state']}"
    summary=dict(status='complete',frames=len(rows),regions=len(items),
        decision_counts=dict(Counter(i['decision'] for i in items)),reason_counts=dict(Counter(i['reason'] for i in items)),
        association_rate=sum(i['reason'] not in ('no_depth_cluster','ambiguous_association') for i in items)/len(items),
        posture_distribution_by_annotation={k:dict(Counter(str(i['posture']) for i in items if key(i)==k)) for k in sorted({key(i) for i in items})},
        source=str(source),source_meta_sha256=hashlib.sha256((source/'meta.json').read_bytes()).hexdigest(),
        source_labels_sha256=hashlib.sha256((source/'labels.jsonl').read_bytes()).hexdigest(),
        semantic_model_used=False,real_calibration_verified=False,grasp_verified=False,operational_connection=False,
        note='Diagnostic only (association rate, posture distribution). Oracle K/TF/plane and annotated boxes; render-only deformations.')
    (out/'items.jsonl').write_text(''.join(json.dumps(i)+'\n' for i in items))
    (out/'frames.jsonl').write_text(''.join(json.dumps(f)+'\n' for f in frames))
    (out/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2));return summary

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('source');p.add_argument('out');a=p.parse_args();replay(a.source,a.out)
