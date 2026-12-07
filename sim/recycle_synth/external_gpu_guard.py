"""Narrow, identity-bound exception for the reviewed RustDesk desktop process."""
import csv
import hashlib
import math
import os
from pathlib import Path


def process_identity(pid):
    p=Path('/proc')/str(pid);exe=(p/'exe').resolve(strict=True)
    start=int((p/'stat').read_text().rsplit(')',1)[1].split()[19])
    return dict(pid=pid,start_ticks=start,exe=str(exe),exe_sha256=hashlib.sha256(exe.read_bytes()).hexdigest(),uid=p.stat().st_uid)


def guard(gpu,baseline=None,probe=process_identity):
    try:
        free=float(gpu['free_mib']);total=float(gpu['total_mib']);processes=gpu['compute_processes']
        if not math.isfinite(free) or not math.isfinite(total) or not 2048<=free<=total or not isinstance(processes,list):
            raise ValueError('invalid/insufficient GPU memory data')
        if not processes:return {'mode':'idle','free_mib':free}
        if baseline is None or len(processes)!=1:raise ValueError('other GPU process present')
        # Exception is not available to another executable merely named rustdesk.
        if baseline['exe']!='/usr/share/rustdesk/rustdesk' or baseline['uid']!=os.getuid():raise ValueError('unapproved desktop identity')
        values=list(csv.reader([processes[0]],skipinitialspace=True))[0]
        if len(values)!=3:raise ValueError('incomplete compute record')
        pid=int(values[0]);memory=float(values[2])
        if pid!=baseline['pid'] or values[1].strip()!=baseline['exe'] or not math.isfinite(memory) or not 0<=memory<=256:
            raise ValueError('unapproved process or desktop memory')
        actual=probe(pid)
        for key in ('pid','start_ticks','exe','exe_sha256','uid'):
            if actual[key]!=baseline[key]:raise ValueError('desktop identity changed: '+key)
        samples=baseline['samples']
        if len(samples)!=5:raise ValueError('incomplete baseline samples')
        for sample in samples:
            stats=[float(x) for x in sample['gpu'].split(',')]
            v=list(csv.reader([sample['compute']],skipinitialspace=True))[0]
            if (len(stats)!=4 or not all(math.isfinite(x) for x in stats) or stats[0]<2048
                or len(v)!=3 or int(v[0])!=pid or v[1].strip()!=baseline['exe']
                or not math.isfinite(float(v[2])) or not 0<=float(v[2])<=256):raise ValueError('invalid baseline observation')
        return {'mode':'reviewed RustDesk coexistence','desktop':actual,'desktop_memory_mib':memory,'free_mib':free}
    except (KeyError,ValueError,TypeError,OSError,IndexError) as e:
        raise RuntimeError('GPU guard blocked: '+str(e)) from e
