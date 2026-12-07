#!/usr/bin/env python3
"""Strict crop consumer. CPU image preparation only; no torch, model or training."""
import argparse
from collections import Counter,defaultdict
import hashlib
import io
import json
from pathlib import Path

from PIL import Image,ImageOps,__version__ as PIL_VERSION

CLASSES=('can','pet','pack','other')
MODEL='HuggingFaceTB/SmolVLM2-500M-Video-Instruct'
REV='4cde9d208e19519c36917aa170fffc7e381aa0ad'
PROMPT='What is this object? Answer with one word: can, bottle, carton, or other.'
SPEC=dict(version='external_crop_v1',size=512,margin=.25,pad_rgb=[0,0,0],
          resize='Pillow.BILINEAR',exif='reject nonidentity orientation',output='RGB lossless PNG',
          normalization='none in consumer; fixed processor performs its configured rescale/normalize',
          model=MODEL,encoder_revision=REV,do_image_splitting=False,longest_edge=512,
          prompt=PROMPT,feature='SmolVLMModel.last_hidden_state[0,-1], float32, 960 dims',
          use_cache=False,model_dtype='float16',batch_size=1)


def digest(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for chunk in iter(lambda:f.read(1024**2),b''):h.update(chunk)
    return h.hexdigest()


def validate_manifest(rows,allowed_images):
    allowed_images=Path(allowed_images).resolve()
    ids=set();groups=defaultdict(set);hashes=defaultdict(set);external=[];excluded=[]
    for r in rows:
        if not isinstance(r.get('id'),str) or r['id'] in ids:raise ValueError('missing/duplicate id')
        ids.add(r['id'])
        if not r.get('source_group') or not r.get('rgb_sha256'):raise ValueError('missing group or SHA')
        groups[r['source_group']].add(r.get('role'));hashes[r['rgb_sha256']].add(r.get('role'))
        if r.get('source_type')=='isaac_synthetic':
            if r.get('role')!='geometry_check_only' or r.get('training_candidate') is not False:
                raise ValueError('geometry pilot cannot enter training')
            if r.get('sample_kind')!='multi_object_scene':raise ValueError('unexpected synthetic sample type')
            excluded.append(r['id']);continue
        if r.get('source_type')!='external_real' or r.get('dataset')!='WaRP-C' or r.get('version')!=3:
            raise ValueError('unapproved source/version')
        if r.get('sample_kind')!='classification_crop':raise ValueError('expected external crop')
        if r.get('label') not in CLASSES:raise ValueError('unknown label')
        allowed_classes={'can':{'cans'},'pet':{'bottle-transp','bottle-transp-full'},
            'pack':{'milk-cardboard','juice-cardboard'},
            'other':{'detergent-box','detergent-color','detergent-transparent','detergent-white',
                     'glass-dark','glass-green','glass-transp'}}
        if r.get('source_class') not in allowed_classes[r['label']]:raise ValueError('source class/label mismatch')
        if r['source_group']!='warp:'+r.get('source_scene',''):raise ValueError('scene group mismatch')
        if r.get('label')=='pack' and r.get('source_class') not in ('milk-cardboard','juice-cardboard'):
            raise ValueError('unapproved carton mapping')
        role=r.get('role');split=r.get('official_split')
        if (role,split) not in (('train','train'),('external_val','test')):raise ValueError('role/official split mismatch')
        if r.get('training_candidate') is not (role=='train'):raise ValueError('training eligibility mismatch')
        if r.get('license')!='CC0-1.0' or not r.get('archive_sha256'):raise ValueError('missing license/provenance')
        if r.get('review',{}).get('decision')!='accept':raise ValueError('unreviewed sample')
        if any(r.get(k) is not None for k in ('depth','intrinsics','camera_pose','action')):
            raise ValueError('external 3D/action annotation must be null')
        image=Path(r['image']).resolve(strict=True)
        if not image.is_relative_to(allowed_images):raise ValueError('image outside approved source directory')
        if digest(image)!=r['rgb_sha256']:raise ValueError('image SHA mismatch')
        with Image.open(image) as check:check.verify()
        with Image.open(image) as im:
            if im.width*im.height>12_000_000 or max(im.size)>8192 or min(im.size)<12:
                raise ValueError('image size bound')
            if im.getexif().get(274,1)!=1:raise ValueError('nonidentity EXIF orientation needs separate handling')
            if im.size!=(r['width'],r['height']):raise ValueError('metadata dimensions mismatch')
            if r.get('crop_xyxy')!=[0,0,im.width,im.height]:raise ValueError('crop bounds mismatch')
            im.load()
        external.append(r)
    if any(len(v)>1 for v in groups.values()):raise ValueError('source group split leakage')
    if any(len(v)>1 for v in hashes.values()):raise ValueError('image SHA split leakage')
    if not external:raise ValueError('no eligible external samples')
    return external,excluded


def crop_input(image):
    """Full tight external crop, 25% square context padding; does not invent background detail."""
    image=image.convert('RGB');w,h=image.size
    side=max(32,int(round(max(w,h)*1.5)))
    canvas=Image.new('RGB',(side,side),(0,0,0))
    canvas.paste(image,((side-w)//2,(side-h)//2))
    return canvas.resize((512,512),Image.Resampling.BILINEAR)


def prepare(manifest,allowed_images,out):
    manifest=Path(manifest);out=Path(out)
    rows=[json.loads(line) for line in manifest.read_text().splitlines()]
    eligible,excluded=validate_manifest(rows,allowed_images)
    # All validation happens before output creation; never repair role/source/hash silently.
    out.mkdir(parents=True,exist_ok=False);(out/'images').mkdir()
    prepared=[]
    for i,r in enumerate(eligible):
        destination=out/'images'/f'{i:04d}.png'
        with Image.open(r['image']) as im:crop_input(im).save(destination,format='PNG')
        prepared.append(dict(id=r['id'],image=str(destination.resolve()),image_sha256=digest(destination),
            original_image=r['image'],original_sha256=r['rgb_sha256'],label=r['label'],role=r['role'],
            source_group=r['source_group'],source_type=r['source_type'],official_split=r['official_split'],
            training_candidate=r['training_candidate'],depth=None,intrinsics=None,camera_pose=None,action=None))
    spec=dict(SPEC,pillow_version=PIL_VERSION,input_manifest_sha256=digest(manifest),
              class_order=CLASSES,excluded_geometry_ids=excluded,
              role_counts=dict(Counter(r['role'] for r in prepared)),
              role_label_counts={role:dict(Counter(r['label'] for r in prepared if r['role']==role))
                    for role in ('train','external_val')})
    (out/'samples.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in prepared))
    spec['prepared_samples_sha256']=digest(out/'samples.jsonl')
    (out/'preprocessing.json').write_text(json.dumps(spec,indent=2))
    print(json.dumps({'prepared':len(prepared),'excluded_geometry':len(excluded),'roles':spec['role_counts']},indent=2))

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('manifest');p.add_argument('allowed_images');p.add_argument('out')
    a=p.parse_args();prepare(a.manifest,a.allowed_images,a.out)
