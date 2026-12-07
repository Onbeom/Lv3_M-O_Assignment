#!/usr/bin/env python3
"""Metadata-only WaRP train expansion plan. Never reads/extracts image members."""
import argparse
from collections import Counter,defaultdict
import hashlib
import json
from pathlib import Path,PurePosixPath
import re
from external_prepare import scene_for

SALT='p3-warp-expand-20261203-v1'


def capture(stem):
    m=re.fullmatch(r'(.+?)[_-](\d{2}-[A-Za-z]{3})_(\d{2})-(\d{2})-(\d{2})',stem)
    if not m:raise ValueError('unparsed capture time')
    camera,day,hour,minute,second=m.groups();h,mi,se=map(int,(hour,minute,second))
    if not (h<24 and mi<60 and se<60):raise ValueError('invalid capture time')
    return camera,day,h*3600+mi*60+se


def bucket(stem):
    camera,day,seconds=capture(stem)
    return f'{camera}/{day}/{seconds//600:03d}'


def role(group):
    n=int(hashlib.sha256((SALT+'|'+group).encode()).hexdigest()[:16],16)%10
    return 'train' if n<6 else 'dev' if n<8 else 'holdout'


def label_for(parts):
    cls=parts[-2]
    if 'cans' in parts:return 'can'
    if cls in ('bottle-transp','bottle-transp-full'):return 'pet'
    if cls in ('milk-cardboard','juice-cardboard'):return 'pack'
    if 'detergent' in parts or any(x.startswith('glass-') for x in parts):return 'other'
    return None


def audit(root,out):
    root=Path(root);out=Path(out);out.mkdir(parents=True,exist_ok=False)
    inventory=json.loads((root/'warp_inventory.json').read_text())
    old=[json.loads(x) for x in (root/'curation/candidates.jsonl').read_text().splitlines()]
    originals=defaultdict(list)
    for row in inventory:
        n=row['path'];p=PurePosixPath(n)
        if n.startswith('Warp-D/') and p.suffix.lower() in ('.jpg','.jpeg','.png'):
            split='train' if 'train' in p.parts else 'test' if 'test' in p.parts else None
            if split:originals[p.stem].append((split,n))
    old_paths={r['source_path'] for r in old};old_scenes={r['source_scene'] for r in old}
    anchors=[]
    for r in old:
        c,d,t=capture(r['source_scene']);anchors.append((c,d,t,'train' if r['official_split']=='train' else 'excluded_val'))
    excluded=Counter();pool=[]
    for row in inventory:
        n=row['path'];p=PurePosixPath(n);parts=p.parts
        if len(parts)<4 or parts[:2]!=('Warp-C','train_crops') or p.suffix.lower() not in ('.jpg','.jpeg','.png'):continue
        label=label_for(parts)
        if label is None:continue
        if n in old_paths:excluded['old_path']+=1;continue
        scene=scene_for(n,originals)
        if scene is None or len(originals[scene])!=1 or originals[scene][0][0]!='train':excluded['unmatched_ambiguous_split']+=1;continue
        if scene in old_scenes:excluded['old_scene']+=1;continue
        try:c,d,t=capture(scene);group=bucket(scene)
        except ValueError:excluded['unparsed_time']+=1;continue
        close=[a for a in anchors if a[0]==c and a[1]==d and abs(a[2]-t)<=600]
        if any(a[3]=='excluded_val' for a in close):excluded['old_val_temporal_embargo']+=1;continue
        split='train' if close else role(group)
        pool.append(dict(source_path=n,source_scene=scene,source_scene_path=originals[scene][0][1],
            source_class=parts[-2],label=label,official_split='train',capture_camera=c,capture_day=d,capture_second=t,
            temporal_group=group,role=split,bytes=row['bytes']))
    # If any frames from one 10-minute bucket are near old training, pin the WHOLE bucket.
    pinned={r['temporal_group'] for r in pool if any(a[0]==r['capture_camera'] and a[1]==r['capture_day'] and a[3]=='train' and abs(a[2]-r['capture_second'])<=600 for a in anchors)}
    for r in pool:
        if r['temporal_group'] in pinned:r['role']='train'
    # Reject all newly proposed frames within 10 minutes of another role, before sampling.
    by_camera_day=defaultdict(list)
    for r in pool:by_camera_day[(r['capture_camera'],r['capture_day'])].append(r)
    embargo=[]
    for rows in by_camera_day.values():
        ordered=sorted(rows,key=lambda r:r['capture_second'])
        for r in ordered:
            if any(o['role']!=r['role'] and abs(o['capture_second']-r['capture_second'])<=600 for o in ordered):
                excluded['new_cross_role_temporal_embargo']+=1
            else:embargo.append(r)
    # Fixed deterministic rank, at most one crop per source scene and three per bucket overall.
    ranked=sorted(embargo,key=lambda r:hashlib.sha256((SALT+'|'+r['source_path']).encode()).hexdigest())
    chosen=[];counts=Counter();groups=Counter();scenes=set()
    for r in ranked:
        if counts[r['label']]>=60 or groups[r['temporal_group']]>=3 or r['source_scene'] in scenes:continue
        chosen.append(r);counts[r['label']]+=1;groups[r['temporal_group']]+=1;scenes.add(r['source_scene'])
    summary=dict(status='metadata_complete',salt=SALT,max_candidates=240,max_per_class=60,max_per_bucket=3,temporal_embargo_seconds=600,
        candidate_count=len(chosen),counts=dict(counts),role_counts=dict(Counter(r['role'] for r in chosen)),
        label_role_counts=dict(Counter(r['label']+'/'+r['role'] for r in chosen)),excluded=dict(excluded),
        total_declared_candidate_bytes=sum(r['bytes'] for r in chosen),image_bytes_read=0,
        input_sha256={n:hashlib.sha256((root/n).read_bytes()).hexdigest() for n in ('warp_inventory.json','curation/candidates.jsonl')},
        limitations='Timestamp grouping is a heuristic. SHA/dHash and visual curation are pending. No independent real-product holdout claim. No features/training yet.')
    (out/'candidates.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in chosen));(out/'audit.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2))
    return summary

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root');p.add_argument('out');a=p.parse_args();audit(a.root,a.out)
