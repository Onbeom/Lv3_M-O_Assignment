#!/usr/bin/env python3
"""CPU replay of existing synthetic depth through geometry candidates; no semantic model."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from PIL import Image
from recycle_geometry import candidates


def iou(a,b):
    if a is None or b is None:return 0.
    lo=np.maximum(a[:2],b[:2]);hi=np.minimum(a[2:],b[2:]);inter=float(np.maximum(hi-lo,0).prod())
    aa=(a[2]-a[0])*(a[3]-a[1]);bb=(b[2]-b[0])*(b[3]-b[1])
    return inter/(aa+bb-inter) if aa+bb-inter else 0.


def replay(source,out):
    source=Path(source).resolve(strict=True);out=Path(out);out.mkdir(parents=True,exist_ok=False)
    meta=json.loads((source/'meta.json').read_text());rows=[json.loads(x) for x in (source/'labels.jsonl').read_text().splitlines()]
    if meta['dataset']!='geometry_pilot' or len(rows)!=20:raise ValueError('requires existing reviewed 20-frame pilot')
    results=[]
    for row in rows:
        with Image.open(source/'frames'/(row['id']+'_depth.png')) as im:depth=np.array(im)
        t=np.eye(4);t[:3,:3]=row['optical_rotation_world'];t[:3,3]=row['camera_eye']
        result=candidates(depth,'mm',meta['K'],t,[0,0,1,0],np.ones(depth.shape,bool),dict.fromkeys(('color','depth','info','tf'),10.),10.,True)
        matches=[]
        for obj in row['objects']:
            overlaps=[iou(obj['bbox2d'],c['bbox_xyxy']) for c in result['objects']]
            index=int(np.argmax(overlaps)) if overlaps else None
            matches.append(dict(label_from_annotation_only=obj['cls'],visible_pixels=obj['visible_px'],screen_clipped=obj['screen_clipped'],
                candidate_index=index,best_bbox_iou=overlaps[index] if index is not None else 0.))
        results.append(dict(frame=row['id'],geometry=result,matches=matches))
    matches=[m for r in results for m in r['matches']]
    summary=dict(status='complete',frames=len(rows),annotated_objects=len(matches),bbox_iou_at_least_point1=sum(m['best_bbox_iou']>=.1 for m in matches),
        source=str(source),source_meta_sha256=hashlib.sha256((source/'meta.json').read_bytes()).hexdigest(),
        source_labels_sha256=hashlib.sha256((source/'labels.jsonl').read_bytes()).hexdigest(),
        semantic_model_used=False,real_calibration_verified=False,grasp_verified=False,
        limitations='Renderer K/TF/plane are oracle fixture inputs. Matching is non-exclusive bbox diagnostic, not detection accuracy or grasp success.')
    (out/'frames.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in results));(out/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2))
    return summary

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('source');p.add_argument('out');a=p.parse_args();replay(a.source,a.out)
