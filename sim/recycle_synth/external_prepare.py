#!/usr/bin/env python3
"""Prepare bounded, provenance-preserving WaRP candidates for manual visual review."""
from collections import Counter
import hashlib
import io
import json
from pathlib import Path,PurePosixPath
import random
import re
import warnings
import zipfile

import numpy as np
from PIL import Image,ImageDraw,ImageOps
from external_ingest import safe_inventory,sha,MAX_EXTRACT

MAX_PIXELS=12_000_000
Image.MAX_IMAGE_PIXELS=MAX_PIXELS


def decode(data):
    with warnings.catch_warnings():
        warnings.simplefilter('error',Image.DecompressionBombWarning)
        im=Image.open(io.BytesIO(data))
        if im.width*im.height>MAX_PIXELS or max(im.size)>8192 or min(im.size)<12:
            raise ValueError('image dimensions outside approved bounds')
        im.load()
        return im.convert('RGB')


def read_member(z,name,budget):
    entry=z.getinfo(name)
    if entry.file_size>25*1024**2:raise ValueError('single image byte limit')
    out=io.BytesIO();used=0
    with z.open(entry) as stream:
        while True:
            b=stream.read(65536)
            if not b:break
            used+=len(b)
            if used>entry.file_size or budget[0]+len(b)>MAX_EXTRACT:raise ValueError('actual extraction byte limit')
            budget[0]+=len(b);out.write(b)
    if used!=entry.file_size:raise ValueError('truncated member')
    return out.getvalue()


def dhash(im):
    a=np.asarray(im.convert('L').resize((9,8)),dtype=np.int16)
    bits=(a[:,1:]>a[:,:-1]).reshape(-1)
    return f'{sum(int(b)<<i for i,b in enumerate(bits)):016x}'


def scene_for(crop,scene_stems):
    stem=PurePosixPath(crop).stem
    # Crop ordinal suffix is accepted only if the resulting basename is an actual D image.
    base=re.sub(r'_\d+$','',stem)
    return base if base!=stem and base in scene_stems else None


def sheet(records,root,label):
    cols=8;w,h=200,175;rows=(len(records)+cols-1)//cols
    canvas=Image.new('RGB',(cols*w,max(1,rows)*h),'white');draw=ImageDraw.Draw(canvas)
    for i,r in enumerate(records):
        im=decode((root/r['image']).read_bytes());im.thumbnail((190,140))
        x,y=(i%cols)*w,(i//cols)*h
        canvas.paste(im,(x+(w-im.width)//2,y))
        draw.text((x+3,y+142),r['id']+' '+r['official_split'],fill='black')
        draw.text((x+3,y+157),r['source_class'][:27],fill='black')
    canvas.save(root/f'{label}_candidates.jpg',quality=95)


def prepare(root):
    root=Path(root);archive=root/'warp_v3.zip'
    rows=safe_inventory(archive);names=[r['path'] for r in rows]
    # Actual original scene stems are obtained from the D archive paths, not invented from crop names.
    originals={}
    for n in names:
        p=PurePosixPath(n)
        if n.startswith('Warp-D/') and p.suffix.lower() in ('.jpg','.jpeg','.png'):
            split='train' if 'train' in p.parts else 'test' if 'test' in p.parts else None
            if split:originals.setdefault(p.stem,[]).append((split,n))
    if not originals:raise ValueError('unexpected WaRP-D scene structure')
    pools={'can':[],'pet':[],'other':[]};quarantine=[]
    for n in names:
        p=PurePosixPath(n);parts=p.parts
        if len(parts)<4 or parts[0]!='Warp-C' or parts[1] not in ('train_crops','test_crops') or p.suffix.lower() not in ('.jpg','.png','.jpeg'):continue
        split=parts[1].removesuffix('_crops');cls=parts[-2]
        label=('can' if 'cans' in parts else 'pet' if cls in ('bottle-transp','bottle-transp-full')
               else 'other' if 'detergent' in parts or any(x.startswith('glass-') for x in parts) else None)
        if not label:continue
        scene=scene_for(n,originals)
        if scene is None or len(originals[scene])!=1 or originals[scene][0][0]!=split:
            quarantine.append(dict(path=n,reason='unmatched/ambiguous/split-conflicting original scene'));continue
        pools[label].append(dict(source_path=n,source_class=cls,official_split=split,
            source_scene=scene,source_scene_path=originals[scene][0][1],label=label))
    # Modest pilot: 30/30/20; maximum approved is 60/60/40. Include both official splits.
    rng=random.Random(20261202);selected=[]
    for label,target in [('can',30),('pet',30),('other',20)]:
        pool=sorted(pools[label],key=lambda r:r['source_path']);rng.shuffle(pool)
        seen=set();chosen=[]
        for split,limit in [('train',target*2//3),('test',target-target*2//3)]:
            group=[r for r in pool if r['official_split']==split]
            count=0
            for r in group:
                if r['source_scene'] in seen:continue
                chosen.append(r);seen.add(r['source_scene']);count+=1
                if count>=limit:break
        if not chosen:raise ValueError('no matched candidates for '+label)
        selected.extend(chosen)
    target=root/'curation';target.mkdir(exist_ok=False);(target/'images').mkdir()
    archive_sha=sha(archive);budget=[0];records=[]
    with zipfile.ZipFile(archive) as z:
        for i,r in enumerate(selected):
            data=read_member(z,r['source_path'],budget);im=decode(data)
            ident=f'w{i:03d}';relative='images/'+ident+PurePosixPath(r['source_path']).suffix.lower()
            (target/relative).write_bytes(data)
            records.append(dict(r,id=ident,image=relative,width=im.width,height=im.height,
                sha256=hashlib.sha256(data).hexdigest(),dhash=dhash(im),source_type='external_real',
                dataset='WaRP-C',version=3,license='CC0-1.0',archive_sha256=archive_sha,
                source_group='warp:'+r['source_scene'],role='train' if r['official_split']=='train' else 'external_val',
                depth=None,intrinsics=None,camera_pose=None,action=None,review='pending'))
    pairs=[]
    for i,a in enumerate(records):
        for b in records[i+1:]:
            distance=(int(a['dhash'],16)^int(b['dhash'],16)).bit_count()
            if a['sha256']==b['sha256'] or distance<=4:
                pairs.append(dict(a=a['id'],b=b['id'],sha_equal=a['sha256']==b['sha256'],dhash_distance=distance))
    for label in pools:sheet([r for r in records if r['label']==label],target,label)
    (target/'candidates.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in records))
    audit=dict(seed=20261202,candidates=len(records),counts=dict(Counter(r['label'] for r in records)),
        extracted_bytes=budget[0],unmatched_or_split_conflict_count=len(quarantine),
        unmatched_or_split_conflicts=quarantine,near_duplicate_pairs=pairs,
        source_scenes=len(originals),pool_counts={k:len(v) for k,v in pools.items()})
    (target/'audit.json').write_text(json.dumps(audit,indent=2));print(json.dumps({k:v for k,v in audit.items() if k!='unmatched_or_split_conflicts'},indent=2))

if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root');prepare(p.parse_args().root)


def extend_pack(root):
    root=Path(root);target=root/'curation';archive=root/'warp_v3.zip'
    records=[json.loads(x) for x in (target/'candidates.jsonl').read_text().splitlines()]
    if len(records)+30>160 or any(r['label']=='pack' for r in records):raise ValueError('pack extension bound/already present')
    inventory=safe_inventory(archive);names=[r['path'] for r in inventory];originals={}
    for n in names:
        p=PurePosixPath(n)
        if n.startswith('Warp-D/') and p.suffix.lower() in ('.jpg','.jpeg','.png'):
            split='train' if 'train' in p.parts else 'test' if 'test' in p.parts else None
            if split:originals.setdefault(p.stem,[]).append((split,n))
    pool=[]
    for n in names:
        p=PurePosixPath(n);parts=p.parts
        if len(parts)<4 or parts[0]!='Warp-C' or parts[1] not in ('train_crops','test_crops') or parts[-2] not in ('milk-cardboard','juice-cardboard') or p.suffix.lower() not in ('.jpg','.png','.jpeg'):continue
        split=parts[1].removesuffix('_crops');scene=scene_for(n,originals)
        if scene is None or len(originals[scene])!=1 or originals[scene][0][0]!=split:continue
        pool.append(dict(source_path=n,source_class=parts[-2],official_split=split,
            source_scene=scene,source_scene_path=originals[scene][0][1],label='pack'))
    rng=random.Random(20261204);pool.sort(key=lambda r:r['source_path']);rng.shuffle(pool)
    chosen=[];seen=set()
    for split,limit in [('train',20),('test',10)]:
        group=[r for r in pool if r['official_split']==split];count=0
        for r in group:
            if r['source_scene'] in seen:continue
            chosen.append(r);seen.add(r['source_scene']);count+=1
            if count>=limit:break
    if len(chosen)!=30:raise ValueError('insufficient independently matched pack candidates')
    audit=json.loads((target/'audit.json').read_text());budget=[audit['extracted_bytes']];archive_sha=sha(archive)
    with zipfile.ZipFile(archive) as z:
        for r in chosen:
            ident=f'w{len(records):03d}';data=read_member(z,r['source_path'],budget);im=decode(data)
            relative='images/'+ident+PurePosixPath(r['source_path']).suffix.lower();(target/relative).write_bytes(data)
            records.append(dict(r,id=ident,image=relative,width=im.width,height=im.height,
                sha256=hashlib.sha256(data).hexdigest(),dhash=dhash(im),source_type='external_real',dataset='WaRP-C',version=3,
                license='CC0-1.0',archive_sha256=archive_sha,source_group='warp:'+r['source_scene'],
                role='train' if r['official_split']=='train' else 'external_val',
                depth=None,intrinsics=None,camera_pose=None,action=None,review='pending'))
    pairs=[]
    for i,a in enumerate(records):
        for b in records[i+1:]:
            distance=(int(a['dhash'],16)^int(b['dhash'],16)).bit_count()
            if a['sha256']==b['sha256'] or distance<=4:pairs.append(dict(a=a['id'],b=b['id'],sha_equal=a['sha256']==b['sha256'],dhash_distance=distance))
    audit.update(candidates=len(records),counts=dict(Counter(r['label'] for r in records)),
        extracted_bytes=budget[0],near_duplicate_pairs=pairs,pack_extension_seed=20261204,pack_pool_count=len(pool))
    (target/'candidates.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in records));(target/'audit.json').write_text(json.dumps(audit,indent=2))
    sheet([r for r in records if r['label']=='pack'],target,'pack')
    print(json.dumps({k:v for k,v in audit.items() if k!='unmatched_or_split_conflicts'},indent=2))
