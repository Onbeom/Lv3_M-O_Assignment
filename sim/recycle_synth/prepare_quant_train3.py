#!/usr/bin/env python3
"""Prepare exactly three train image references and feature rows without opening val images."""
import argparse
import json
from pathlib import Path
import zipfile
import numpy as np
from PIL import Image
from external_consumer import digest,SPEC,CLASSES
from diagnose_external_features import select_train


def selected_feature_rows(path,indices):
    with zipfile.ZipFile(path) as z, z.open('x.npy') as stream:
        version=np.lib.format.read_magic(stream)
        if version!=(1,0):raise ValueError('unexpected NPY format')
        shape,fortran,dtype=np.lib.format.read_array_header_1_0(stream)
        if shape!=(93,960) or fortran or dtype!=np.dtype('float32'):raise ValueError('unexpected feature storage')
        offset=stream.tell();size=960*dtype.itemsize;rows=[]
        for index in indices:
            stream.seek(offset+index*size)
            raw=stream.read(size)
            if len(raw)!=size:raise ValueError('truncated selected feature')
            rows.append(np.frombuffer(raw,dtype=dtype).copy())
    return np.stack(rows)


def prepare(prepared,features,out):
    prepared=Path(prepared).resolve();features=Path(features).resolve();out=Path(out);out.mkdir(parents=True,exist_ok=False)
    meta=json.loads((prepared/'preprocessing.json').read_text());rows=[json.loads(x) for x in (prepared/'samples.jsonl').read_text().splitlines()]
    if meta['prepared_samples_sha256']!=digest(prepared/'samples.jsonl') or any(meta.get(k)!=v for k,v in SPEC.items()) or meta['class_order']!=list(CLASSES):raise ValueError('prepared metadata mismatch')
    chosen=select_train(rows)
    prior=json.loads((features/'extraction.json').read_text())
    if prior['status']!='complete' or prior['feature_sha256']!=digest(features/'features.npz') or prior['samples_sha256']!=digest(features/'samples.jsonl') or prior['prepared_spec_sha256']!=digest(prepared/'preprocessing.json'):raise ValueError('prior feature provenance mismatch')
    oldrows=[json.loads(x) for x in (features/'samples.jsonl').read_text().splitlines()]
    if rows!=oldrows:raise ValueError('feature sample identity mismatch')
    indices=[]
    for r in chosen:
        if r['role']!='train' or r['official_split']!='train' or r['training_candidate'] is not True:raise ValueError('nontrain input')
        p=Path(r['image']).resolve(strict=True)
        if not p.is_relative_to(prepared/'images') or digest(p)!=r['image_sha256']:raise ValueError('selected train image integrity')
        with Image.open(p) as im:
            if im.mode!='RGB' or im.size!=(512,512):raise ValueError('selected image spec')
            im.verify()
        indices.append(next(i for i,o in enumerate(oldrows) if o['id']==r['id']))
    x=selected_feature_rows(features/'features.npz',indices)
    if not np.isfinite(x).all():raise ValueError('nonfinite selected feature')
    np.savez(out/'reference.npz',x=x,ids=np.array([r['id'] for r in chosen]))
    (out/'samples.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in chosen))
    record=dict(status='complete',ids=[r['id'] for r in chosen],selected_rows=indices,image_open_count=3,val_images_opened=0,
        reference_sha256=digest(out/'reference.npz'),samples_sha256=digest(out/'samples.jsonl'),prior_feature_sha256=prior['feature_sha256'],
        note='Whole archive SHA streamed for integrity; only three x.npy rows decoded as features. ZIP seek may decompress preceding bytes without parsing other feature rows.')
    (out/'input.json').write_text(json.dumps(record,indent=2));return record


def load_input(root):
    root=Path(root).resolve();r=json.loads((root/'input.json').read_text())
    if r['status']!='complete' or r['samples_sha256']!=digest(root/'samples.jsonl') or r['reference_sha256']!=digest(root/'reference.npz'):raise ValueError('probe input changed')
    rows=[json.loads(x) for x in (root/'samples.jsonl').read_text().splitlines()]
    if len(rows)!=3 or [v['label'] for v in rows]!=['can','pet','pack'] or [v['id'] for v in rows]!=r['ids'] or any(v['role']!='train' for v in rows):raise ValueError('probe train identity mismatch')
    for v in rows:
        if digest(v['image'])!=v['image_sha256']:raise ValueError('selected image changed')
    with np.load(root/'reference.npz',allow_pickle=False) as z:
        if list(z['ids'])!=r['ids'] or z['x'].shape!=(3,960) or not np.isfinite(z['x']).all():raise ValueError('bad reference')
        reference=z['x'].copy()
    return rows,reference,r

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for n in ('prepared','features','out'):p.add_argument(n)
    a=p.parse_args();print(json.dumps(prepare(a.prepared,a.features,a.out),indent=2))
