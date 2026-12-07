#!/usr/bin/env python3
"""CPU integrity/split audit and deterministic visual QA sheet for rendered v3 scenes."""
from collections import Counter,defaultdict
import hashlib
import json
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw
from gen_product_scenes import check,CLASSES


def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def audit(root,plan):
    root=Path(root);plan=Path(plan);destination=root/'audit_v1';destination.mkdir(exist_ok=False)
    validation=check(root);meta=json.loads((root/'meta.json').read_text());plans={r['id']:r for r in map(json.loads,(plan/'scenes.jsonl').read_text().splitlines())}
    rows=[json.loads(x) for x in (root/'labels.jsonl').read_text().splitlines()]
    if len(rows)!=180 or len({r['id'] for r in rows})!=180 or {r['id'] for r in rows}!=set(plans):raise ValueError('missing/duplicate scene identity')
    if meta['scene_plan_sha256']!=sha(plan/'scenes.jsonl') or meta['training_eligible'] is not False:raise ValueError('plan/training contract changed')
    splitcounts=Counter();variants=defaultdict(lambda:defaultdict(set));files=[];focus=[];states=Counter();clipped=Counter();seen=set()
    for row in rows:
        p=plans[row['id']];split=row['split'];splitcounts[split]+=1
        if split!=p['split'] or row['frame_seed']!=p['frame_seed']:raise ValueError('scene provenance mismatch')
        if not np.allclose(row['camera_eye'],p['camera_eye']) or not np.allclose(row['optical_rotation_world'],p['optical_rotation_world']):raise ValueError('camera changed since plan')
        for obj,proposed in zip(row['objects'],p['objects']):
            cls=obj['cls']
            if cls!=proposed['cls'] or obj['variant']!=proposed['variant'] or obj['lying']!=proposed['lying']:raise ValueError('object changed since plan')
            variants[cls][split].add(obj['variant']);states[(split,cls,'lying' if obj['lying'] else 'standing')]+=1
            clipped[(split,'clipped' if obj['screen_clipped'] else 'unclipped')]+=1
            if proposed['zone']==int(row['id'])%3+1:
                if obj['screen_clipped'] or obj['visible_px']<100:raise ValueError('invalid focus product')
                focus.append(dict(id=row['id'],split=split,cls=cls,pixels=obj['visible_px']))
        for suffix in ('rgb.jpg','depth.png','mask.png'):
            file=root/'frames'/(row['id']+'_'+suffix)
            if str(file) in seen:raise ValueError('duplicate file reference')
            seen.add(str(file));files.append(dict(path=str(file.resolve()),sha256=sha(file),bytes=file.stat().st_size))
    if dict(splitcounts)!=dict(train=120,dev=30,holdout=30):raise ValueError('split counts mismatch')
    for cls,byrole in variants.items():
        for a,b in (('train','dev'),('train','holdout'),('dev','holdout')):
            if byrole[a]&byrole[b]:raise ValueError('cross split deformation identity')
    selected=set()
    for role in ('train','dev','holdout'):
        subset=[r for r in rows if r['split']==role];ids=[r['id'] for r in subset]
        selected.update((ids[0],ids[len(ids)//2],ids[-1]))
        fs=[r for r in focus if r['split']==role]
        selected.update((min(fs,key=lambda r:r['pixels'])['id'],max(fs,key=lambda r:r['pixels'])['id'],min(subset,key=lambda r:r['light_intensity'])['id'],max(subset,key=lambda r:r['light_intensity'])['id']))
    selected=sorted(selected);columns=4;canvas=Image.new('RGB',(columns*320,((len(selected)+3)//4)*260),'white');draw=ImageDraw.Draw(canvas)
    for i,id in enumerate(selected):
        r=next(r for r in focus if r['id']==id);image=Image.open(root/'frames'/(id+'_rgb.jpg'));image.thumbnail((320,240));x=i%columns*320;y=i//columns*260;canvas.paste(image,(x,y));draw.text((x+3,y+243),f"{id} {r['split']} {r['cls']} {r['pixels']}px",fill='black')
    canvas.save(destination/'contact_sheet.jpg',quality=95)
    (destination/'file_manifest.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in files))
    result=dict(status='cpu_audit_complete_pending_review',frames=len(rows),placed_objects=3*len(rows),visible_objects=validation['visible_objects'],
        files_verified=len(files),total_bytes=sum(r['bytes'] for r in files),split_counts=dict(splitcounts),focus_min_pixels=min(r['pixels'] for r in focus),
        focus_count=len(focus),variant_sets={c:{role:sorted(v) for role,v in rs.items()} for c,rs in variants.items()},
        pose_counts={'/'.join(k):v for k,v in states.items()},clip_counts={'/'.join(k):v for k,v in clipped.items()},visual_qa_ids=selected,
        meta_sha256=sha(root/'meta.json'),labels_sha256=sha(root/'labels.jsonl'),plan_sha256=sha(plan/'scenes.jsonl'),training_eligible=False,
        limitations='Plain opaque approximate geometry; no real R6/K/TF/printing certification. Variant split is not an independent product/real-world test. Pilot12 overlaps and must not be merged.')
    (destination/'audit.json').write_text(json.dumps(result,indent=2));print(json.dumps({k:v for k,v in result.items() if k not in ('variant_sets','pose_counts')},indent=2));return result

if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root');p.add_argument('plan');a=p.parse_args();audit(a.root,a.plan)
