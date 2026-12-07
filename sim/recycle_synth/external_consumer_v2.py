#!/usr/bin/env python3
"""Role-separated CPU crop preparation. Run against actual data only after review."""
from collections import Counter
import json
from pathlib import Path
from PIL import Image,__version__ as PIL_VERSION
from external_consumer import crop_input,digest,SPEC,CLASSES
from external_dataset_v2 import validate,ROLES

ALLOWED={'can':{'cans'},'pet':{'bottle-transp','bottle-transp-full'},'pack':{'milk-cardboard','juice-cardboard'},
         'other':{'detergent-box','detergent-color','detergent-transparent','detergent-white','glass-dark','glass-green','glass-transp'}}


def select_role(rows,role):
    if role not in ROLES:raise ValueError('explicit known role required')
    validate(rows) # metadata only; no image payload touched here
    selected=[]
    for r in rows:
        if r['role']!=role:continue
        if r['label'] not in CLASSES or r.get('source_class') not in ALLOWED[r['label']]:raise ValueError('class mapping mismatch')
        if r.get('sample_kind')!='classification_crop' or r.get('source_type')!='external_real' or r.get('license')!='CC0-1.0':raise ValueError('source contract mismatch')
        if r.get('review',{}).get('decision')!='accept' or r.get('training_candidate') is not (role=='train'):raise ValueError('review/eligibility mismatch')
        if role=='train' and r['official_split']!='train':raise ValueError('official test cannot train')
        if any(r.get(k) is not None for k in ('depth','intrinsics','camera_pose','action')):raise ValueError('unexpected 3D/action')
        selected.append(r)
    if not selected:raise ValueError('empty selected role')
    return selected


def prepare(manifest,role,allowed_roots,out):
    manifest=Path(manifest);allowed_roots=[Path(p).resolve(strict=True) for p in allowed_roots]
    rows=select_role([json.loads(x) for x in manifest.read_text().splitlines()],role)
    # Validate ONLY the selected role's image bytes. In train runs no dev/holdout/reference image is opened.
    for r in rows:
        p=Path(r['image']).resolve(strict=True)
        if not any(p.is_relative_to(root) for root in allowed_roots) or digest(p)!=r['sha256']:raise ValueError('selected image path/SHA mismatch')
        with Image.open(p) as verifier:verifier.verify()
        with Image.open(p) as im:
            if im.getexif().get(274,1)!=1 or im.width*im.height>12_000_000 or max(im.size)>8192 or min(im.size)<12 or im.size!=(r['width'],r['height']):raise ValueError('selected image metadata mismatch')
    out=Path(out);out.mkdir(parents=True,exist_ok=False);(out/'images').mkdir();prepared=[]
    for i,r in enumerate(rows):
        destination=out/'images'/f'{i:04d}.png'
        with Image.open(r['image']) as im:crop_input(im).save(destination,format='PNG')
        prepared.append(dict(r,image=str(destination.resolve()),image_sha256=digest(destination),original_image=r['image'],original_sha256=r['sha256']))
    (out/'samples.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in prepared))
    meta=dict(SPEC,pillow_version=PIL_VERSION,selected_role=role,class_order=CLASSES,input_manifest_sha256=digest(manifest),
        prepared_samples_sha256=digest(out/'samples.jsonl'),count=len(rows),class_counts=dict(Counter(r['label'] for r in rows)),
        nonselected_image_open_count=0,source='external real classification crops only',review_status='preparation only; not operational approval')
    (out/'preprocessing.json').write_text(json.dumps(meta,indent=2));return meta

if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('manifest');p.add_argument('role',choices=ROLES);p.add_argument('out');p.add_argument('--allowed-root',action='append',required=True)
    a=p.parse_args();print(json.dumps(prepare(a.manifest,a.role,a.allowed_root,a.out),indent=2))
