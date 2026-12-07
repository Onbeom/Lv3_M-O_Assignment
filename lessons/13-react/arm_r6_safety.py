"""Pure numeric R6 guard. Physical calibration/path approval is external and defaults false."""
import math
import re
from arm_ik import LIM_R6
from arm_frames import logical,raw_safe

REQUIRED=('home','ready','reach')
RESERVED={'open','close','stop','save','jog','left','right','forward','back','up','down','joints','grip','set_front','set_zero','clear_zero','orbit_probe','orbit_stop','orbit_joints','orbit_keepalive'}


def vector(value,n):
    if not isinstance(value,(list,tuple)) or len(value)!=n or any(type(x) not in (int,float) or not math.isfinite(x) for x in value):raise ValueError('finite numeric vector length '+str(n)+' required')
    return [float(x) for x in value]


def scalar(value):
    if type(value) not in (int,float) or not math.isfinite(value):raise ValueError('finite numeric scalar required')
    return float(value)


def within(q):
    q=vector(q,4)
    return all(lo<=v<=hi for v,(lo,hi) in zip(q,LIM_R6))


def profile(saved):
    if not isinstance(saved,dict):return dict(offsets=None,poses={},rejected={'_file':'saved profile must be an object'})
    rejected={};off=None;poses={}
    try:off=[scalar(saved['_j1_front']),*vector(saved['_offsets'],3)]
    except (KeyError,ValueError):rejected['_offsets']='missing or invalid offsets; zero fallback forbidden'
    for name,values in saved.items():
        if name.startswith('_'):continue
        try:
            if not re.fullmatch(r'[a-z][a-z0-9_]{0,31}',name) or name in RESERVED:raise ValueError('invalid/reserved pose name')
            q=vector(values,4)
            if off is None:raise ValueError('offsets unavailable')
            if not raw_safe([v+o for v,o in zip(q,off)],off):raise ValueError('saved target outside calibrated R6/motor limits')
            poses[name]=q
        except ValueError as e:rejected[name]=str(e)
    return dict(offsets=off,poses=poses,rejected=rejected)


def target(raw,current,age,hold=False,offsets=None):
    q=vector(raw,4);cur=vector(current,4);age=scalar(age)
    if not 0<=age<=.5:raise ValueError('current joints missing/stale')
    if hold:
        if any(abs(a-b)>1e-9 for a,b in zip(q,cur)):raise ValueError('stop must hold exact measured raw values')
        return q
    if not raw_safe(cur,offsets):raise ValueError('current joints outside calibrated R6/motor limits; no automatic recovery')
    if not raw_safe(q,offsets):raise ValueError('target outside calibrated R6/motor limits; no clamp')
    return q
