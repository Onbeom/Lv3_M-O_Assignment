#!/usr/bin/env python3
"""Copy actual PGM maps with unknown-preserving thresholds; no ROS or original writes."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET
from PIL import Image
import yaml

SOURCE='https://raw.githubusercontent.com/ros-navigation/navigation2/main/nav2_map_server/src/map_io.cpp'


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def classify(gray,free,occupied,negate=0):
    occ=gray/255. if negate else 1.-gray/255.
    if occ<=free:return 0
    if occ>=occupied:return 100
    return -1


def validate_map(meta,pixels):
    if meta.get('mode')!='trinary' or meta.get('negate')!=0:raise ValueError('expected exact trinary/negate0 contract')
    if not math.isclose(meta.get('resolution',0),.05,abs_tol=1e-8):raise ValueError('unexpected source resolution')
    origin=meta.get('origin')
    if not isinstance(origin,list) or len(origin)!=3 or not all(math.isfinite(x) for x in origin) or origin[2]!=0:
        raise ValueError('unexpected map origin')
    if meta.get('free_thresh')!=.25 or meta.get('occupied_thresh')!=.65:raise ValueError('source thresholds changed; review again')
    if set(pixels)!={0,205,254}:raise ValueError('source pixels changed; review again')


def prepare(source,out):
    source=Path(source).resolve(strict=True);out=Path(out);out.mkdir(parents=True,exist_ok=False)
    record=dict(status='running',source=str(source),ros_started=False,operational_verified=False,
                waypoint_verified=False,official_formula=SOURCE,free_thresh=.19,maps=[])
    package=Path('/opt/ros/lyrical/share/nav2_map_server/package.xml')
    record['installed_map_server']={'package':str(package),'version':ET.parse(package).getroot().findtext('version')} if package.exists() else {'version':None}
    record['installed_binary_formula_verified']=False
    try:
        for letter in 'ABC':
            name='p3_'+letter;yp=source/(name+'.yaml');ip=source/(name+'.pgm')
            before={str(p):sha(p) for p in (yp,ip)};meta=yaml.safe_load(yp.read_text())
            if meta.get('image')!=name+'.pgm':raise ValueError('unexpected source image reference')
            with Image.open(ip) as im:
                if im.mode!='L':raise ValueError('expected grayscale PGM')
                counts=Counter(im.getdata());size=list(im.size)
            validate_map(meta,counts)
            aftermeta=dict(meta,free_thresh=.19)
            dst=out/ip.name;shutil.copyfile(ip,dst);(out/yp.name).write_text(yaml.safe_dump(aftermeta,sort_keys=False))
            transitions={str(v):[classify(v,.25,.65),classify(v,.19,.65)] for v in counts}
            if transitions!={'0':[100,100],'205':[0,-1],'254':[0,0]}:raise ValueError('unexpected classification change')
            if before!={str(p):sha(p) for p in (yp,ip)} or sha(dst)!=before[str(ip)]:raise ValueError('map identity changed')
            record['maps'].append(dict(name=name,size=size,pixels=dict(counts),source_sha256=before,
                image_sha256=sha(dst),derived_yaml_sha256=sha(out/yp.name),resolution=meta['resolution'],origin=meta['origin'],transitions=transitions))
        record['status']='complete'
    except BaseException as e:
        record.update(status='error',error=f'{type(e).__name__}: {e}');raise
    finally:(out/'manifest.json').write_text(json.dumps(record,indent=2))
    return record

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('source');p.add_argument('out');a=p.parse_args();prepare(a.source,a.out)
