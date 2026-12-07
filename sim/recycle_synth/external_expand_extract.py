#!/usr/bin/env python3
"""Bounded extraction of metadata-approved candidates for human visual curation only."""
from collections import Counter
import io
import json
from pathlib import Path
import zipfile
from external_ingest import safe_inventory,sha
from external_prepare import decode,dhash,sheet

ARCHIVE_SHA='e06cf314e592334afb3478f61cace5f1a4cae7711f32048244ff3a9f52815682'
LIMIT=64*1024**2


def extract(root,metadata,out):
    root=Path(root);metadata=Path(metadata);out=Path(out)
    plan=json.loads((metadata/'audit.json').read_text());rows=[json.loads(x) for x in (metadata/'candidates.jsonl').read_text().splitlines()]
    if plan['candidate_count']!=240 or len(rows)!=240 or Counter(r['label'] for r in rows)!=dict(can=60,pet=60,pack=60,other=60):raise ValueError('fixed approved candidate counts changed')
    if any(r['official_split']!='train' for r in rows):raise ValueError('nontrain candidate')
    archive=root/'warp_v3.zip'
    if sha(archive)!=ARCHIVE_SHA:raise ValueError('archive integrity mismatch')
    safe_inventory(archive)
    out.mkdir(parents=True,exist_ok=False);(out/'images').mkdir()
    old=[json.loads(x) for x in (root/'curation/candidates.jsonl').read_text().splitlines()]
    records=[];used=0;seen_paths=set()
    with zipfile.ZipFile(archive) as z:
        for index,r in enumerate(rows):
            name=r['source_path'];entry=z.getinfo(name)
            if name in seen_paths or entry.file_size!=r['bytes'] or entry.file_size>25*1024**2:raise ValueError('unexpected candidate member')
            seen_paths.add(name);stream=io.BytesIO()
            with z.open(entry) as f:
                while True:
                    block=f.read(65536)
                    if not block:break
                    used+=len(block)
                    if used>LIMIT or stream.tell()+len(block)>entry.file_size:raise ValueError('actual extraction budget exceeded')
                    stream.write(block)
            data=stream.getvalue()
            if len(data)!=entry.file_size:raise ValueError('truncated candidate')
            image=decode(data);identifier=f'x{index:03d}';target=out/'images'/(identifier+'.jpg');target.write_bytes(data)
            item=dict(r,id=identifier,image=str(Path('images')/target.name),sha256=sha(target),dhash=dhash(image),width=image.width,height=image.height,
                source_type='external_real',dataset='WaRP-C',version=3,license='CC0-1.0',archive_sha256=ARCHIVE_SHA,
                review='pending',depth=None,intrinsics=None,camera_pose=None,action=None)
            records.append(item)
    duplicates=[]
    for i,a in enumerate(records):
        for b in [*old,*records[:i]]:
            distance=(int(a['dhash'],16)^int(b['dhash'],16)).bit_count()
            if a['sha256']==b['sha256'] or distance<=4:duplicates.append(dict(a=a['id'],b=b['id'],same_sha=a['sha256']==b['sha256'],dhash_distance=distance))
    quarantined={p['a'] for p in duplicates}|{p['b'] for p in duplicates if p['b'].startswith('x')}
    for r in records:
        if r['id'] in quarantined:r['review']='quarantine_duplicate_pending'
    (out/'candidates.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in records))
    summary=dict(status='curation_pending',candidate_count=len(records),extracted_bytes=used,limit=LIMIT,duplicate_pairs=duplicates,
        quarantined=sorted(quarantined),metadata_sha256={p:sha(metadata/p) for p in ('audit.json','candidates.jsonl')},
        role_label_counts=dict(Counter(r['role']+'/'+r['label'] for r in records)),training_executed=False)
    (out/'audit.json').write_text(json.dumps(summary,indent=2))
    for label in ('can','pet','pack','other'):sheet([r for r in records if r['label']==label],out,label)
    return summary

if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser(description=__doc__)
    for n in ('root','metadata','out'):p.add_argument(n)
    a=p.parse_args();r=extract(a.root,a.metadata,a.out);print(json.dumps({k:v for k,v in r.items() if k!='duplicate_pairs'},indent=2))
