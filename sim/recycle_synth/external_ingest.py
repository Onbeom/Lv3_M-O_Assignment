#!/usr/bin/env python3
"""Bounded WaRP acquisition/inventory. Never execute archive contents or start a model."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path, PurePosixPath
import stat
import urllib.request
import zipfile

URL='https://www.kaggle.com/api/v1/datasets/download/parohod/warp-waste-recycling-plant-dataset?datasetVersionNumber=3'
MAX_DOWNLOAD=1024**3
MAX_EXTRACT=2*1024**3


def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for b in iter(lambda:f.read(1024**2),b''):h.update(b)
    return h.hexdigest()


def copy_bounded(source,destination,limit):
    total=0
    while True:
        chunk=source.read(min(1024**2,limit-total+1))
        if not chunk:break
        total+=len(chunk)
        if total>limit:raise ValueError('download byte limit exceeded')
        destination.write(chunk)
    return total


def safe_inventory(archive):
    rows=[];seen=set();total=0
    with zipfile.ZipFile(archive) as z:
        if len(z.infolist())>50000:raise ValueError('archive file count limit')
        for i in z.infolist():
            name=i.filename;p=PurePosixPath(name)
            if (name in seen or p.is_absolute() or '..' in p.parts or '\\' in name
                    or (p.parts and ':' in p.parts[0])):
                raise ValueError('unsafe or duplicate archive path')
            seen.add(name)
            mode=i.external_attr>>16
            if stat.S_ISLNK(mode) or (stat.S_IFMT(mode) and not(stat.S_ISREG(mode) or stat.S_ISDIR(mode))):
                raise ValueError('nonregular archive member')
            total+=i.file_size
            if total>MAX_EXTRACT:raise ValueError('archive expanded size limit')
            rows.append(dict(path=name,bytes=i.file_size,compressed=i.compress_size,crc=i.CRC))
    return rows


def fetch(out):
    out=Path(out);out.mkdir(parents=True,exist_ok=True)
    archive=out/'warp_v3.zip'
    if archive.exists():raise FileExistsError('archive exists; verify manifest instead of replacing')
    part=out/'warp_v3.zip.part'
    with urllib.request.urlopen(urllib.request.Request(URL,headers={'User-Agent':'Project3-dataset-review/1.0'}),timeout=30) as f:
        length=f.headers.get('Content-Length')
        if length and int(length)>MAX_DOWNLOAD:raise ValueError('announced download too large')
        with part.open('xb') as target:size=copy_bounded(f,target,MAX_DOWNLOAD)
        final_url=f.url
    rows=safe_inventory(part)
    part.rename(archive)
    (out/'archive_manifest.json').write_text(json.dumps(dict(url=URL,final_url=final_url,version=3,
        license='CC0: Public Domain',license_evidence='metadata/warp_view.json',bytes=size,
        sha256=sha(archive),members=len(rows),expanded_bytes=sum(r['bytes'] for r in rows)),indent=2))
    (out/'warp_inventory.json').write_text(json.dumps(rows,indent=2))
    groups=Counter('/'.join(PurePosixPath(r['path']).parts[:4]) for r in rows if r['path'].startswith('Warp-C/'))
    print(json.dumps({'archive':str(archive),'bytes':size,'members':len(rows),'crop_dirs':dict(groups)},indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('out');a=p.parse_args();fetch(a.out)
