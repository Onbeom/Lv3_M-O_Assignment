#!/usr/bin/env python3
"""Install two reviewed wheels into a new project target, without dependency resolution."""
from importlib import metadata
import hashlib
import json
import os
from pathlib import Path,PurePosixPath
import stat
import subprocess
import sys
import urllib.parse
import urllib.request
import zipfile

LIMIT=500*1024**2
EXPECTED={
 'bitsandbytes':dict(version='0.50.2',filename='bitsandbytes-0.50.2-py3-none-manylinux_2_24_x86_64.whl',size=43139553,
   sha256='55348a9a4a21bfd99cf8c7b32fe67b4030ae5c2a05738e03c1747f65fa6ec283'),
 'accelerate':dict(version='1.16.0',filename='accelerate-1.16.0-py3-none-any.whl',size=389390,
   sha256='180885b6d7b05a19dc2dd6f722c5ce930f615e81e9e5f79d3ca910ddb9e6859e')}
BASELINE=('torch','transformers','numpy','packaging','psutil','huggingface-hub','safetensors','pyyaml','pip')


def environment():
    return {name:dict(version=metadata.version(name),location=str(metadata.distribution(name).locate_file('')))
            for name in BASELINE}


def wheel_manifest(meta_dir):
    rows=[]
    for name,expected in EXPECTED.items():
        data=json.loads((Path(meta_dir)/f'{name}.json').read_text())
        matches=[r for r in data['urls'] if r['filename']==expected['filename']]
        if data['info']['version']!=expected['version'] or len(matches)!=1:raise ValueError('unexpected metadata version/file')
        r=matches[0];u=urllib.parse.urlparse(r['url'])
        if r['size']!=expected['size'] or r['digests']['sha256']!=expected['sha256'] or u.scheme!='https' or u.hostname!='files.pythonhosted.org':
            raise ValueError('unexpected wheel URL/size/hash')
        rows.append(dict(name=name,url=r['url'],**expected))
    if sum(r['size'] for r in rows)>LIMIT:raise ValueError('wheel total limit')
    return rows


def stream_copy(source,target,expected_size,budget):
    h=hashlib.sha256();count=0
    while True:
        b=source.read(1024**2)
        if not b:break
        count+=len(b);budget[0]+=len(b)
        if budget[0]>LIMIT or count>expected_size:raise ValueError('stream byte limit')
        h.update(b);target.write(b)
    if count!=expected_size:raise ValueError('wheel size mismatch')
    return h.hexdigest()


def validate_wheel(path,row):
    if hashlib.sha256(Path(path).read_bytes()).hexdigest()!=row['sha256']:raise ValueError('wheel hash mismatch')
    total=0;seen=set()
    with zipfile.ZipFile(path) as z:
        if len(z.infolist())>20000:raise ValueError('wheel entry limit')
        for i in z.infolist():
            p=PurePosixPath(i.filename);name=i.filename;mode=i.external_attr>>16
            if name in seen or p.is_absolute() or '..' in p.parts or '\\' in name or stat.S_ISLNK(mode):raise ValueError('unsafe wheel path')
            seen.add(name);total+=i.file_size
            if total>LIMIT:raise ValueError('wheel expansion limit')
            first=p.parts[0] if p.parts else ''
            if first!=row['name'] and not first.startswith(f'{row["name"]}-{row["version"]}.'):
                raise ValueError('wheel contains unrelated top-level package')
        bad=z.testzip()
        if bad:raise ValueError('wheel CRC mismatch')
    return total


def install(root):
    root=Path(root).resolve();target=root/'deps'
    if target.exists():raise FileExistsError('existing target refused')
    rows=wheel_manifest(root/'metadata');before=environment();budget=[0]
    root.mkdir(parents=True,exist_ok=True);wheels=root/'wheels';wheels.mkdir(exist_ok=False)
    report=dict(status='running',pid=os.getpid(),target=str(target),before=before,wheels=rows)
    try:
        for row in rows:
            destination=wheels/row['filename'];part=destination.with_suffix('.part')
            with urllib.request.urlopen(row['url'],timeout=30) as response:
                # Redirects may not silently change the approved host.
                if urllib.parse.urlparse(response.url).hostname!='files.pythonhosted.org':raise ValueError('unapproved redirect')
                with part.open('xb') as f:actual_hash=stream_copy(response,f,row['size'],budget)
            if actual_hash!=row['sha256']:raise ValueError('download SHA mismatch')
            part.rename(destination);row['expanded_bytes']=validate_wheel(destination,row)
        command=[sys.executable,'-m','pip','install','--no-index','--no-deps','--no-cache-dir',
                 '--disable-pip-version-check','--no-compile','--target',str(target),*[str(wheels/r['filename']) for r in rows]]
        report['command']=command
        with (root/'pip_install.log').open('w') as log:subprocess.run(command,check=True,stdout=log,stderr=subprocess.STDOUT,timeout=120)
        installed={d.metadata['Name'].lower():d.version for d in metadata.distributions(path=[str(target)])}
        expected={name:r['version'] for name,r in EXPECTED.items()}
        if installed!=expected:raise ValueError('unexpected target distributions')
        after=environment()
        if before!=after:raise ValueError('existing environment changed')
        report.update(status='complete',after=after,installed=installed,total_download_bytes=budget[0],
                      files=sorted(str(p.relative_to(target)) for p in target.rglob('*') if p.is_file()))
    except BaseException as e:
        report.update(status='error',error=f'{type(e).__name__}: {e}',total_download_bytes=budget[0]);raise
    finally:(root/'install_manifest.json').write_text(json.dumps(report,indent=2))

if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root');install(p.parse_args().root)
