"""Single-owner, monotonic leased command contract. Pure; callers serialize callbacks."""
import math
import re

class Lease:
    def __init__(self):
        self.session=None;self.seq=-1;self.deadline=None;self.closed=set();self.reason=None
    def packet(self,d,now,kind):
        session=d.get('session');seq=d.get('seq')
        if not isinstance(session,str) or not re.fullmatch(r'[a-zA-Z0-9_-]{16,80}',session):raise ValueError('invalid session')
        if type(seq) is not int or seq<0:raise ValueError('invalid seq')
        if not math.isfinite(now):raise ValueError('invalid monotonic time')
        if session in self.closed:raise ValueError('retired session')
        if kind=='probe':
            if self.session is not None:raise ValueError('session already active')
            if len(self.closed)>=1000:raise ValueError('session capacity; reviewed restart required')
            self.session=session;self.seq=seq;self.deadline=now+.3;self.reason=None;return
        if self.session!=session or seq<=self.seq:raise ValueError('wrong session/duplicate/reverse seq')
        if self.deadline is None or now>self.deadline:
            self.close('lease_expired');raise ValueError('lease expired')
        seconds=d.get('lease_s',.3)
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or not 0<seconds<=.3:raise ValueError('invalid lease')
        self.seq=seq;self.deadline=now+seconds
    def expired(self,now):return self.session is not None and (not math.isfinite(now) or now>self.deadline)
    def close(self,reason):
        if self.session is not None:self.closed.add(self.session)
        self.session=None;self.deadline=None;self.reason=reason

def speeds(d):
    v,w=d.get('vx'),d.get('wz')
    if any(type(x) not in (int,float) or not math.isfinite(x) for x in (v,w)) or not 0<=v<=.04 or abs(w)>.15:raise ValueError('orbit speed limit')
    return float(v),float(w)
