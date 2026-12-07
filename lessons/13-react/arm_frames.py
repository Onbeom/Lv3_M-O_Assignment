"""Explicit encoder/kinematic frame contract. Constants never change stored zero offsets."""
import math
from arm_ik import LIM_R6

PROFILE='r6-logical-v2'
MOTOR_LIMITS=[(-math.pi+.05,math.pi-.05)]*4 # Conservative command envelope derived from conversion ticks; NOT measured motor hard limits.

def vec(values):
    if not isinstance(values,(list,tuple)) or len(values)!=4 or any(type(v) not in (int,float) or not math.isfinite(v) for v in values):raise ValueError('four finite numeric joints/offsets required')
    return [float(v) for v in values]

def logical(raw,offsets):return [a-b for a,b in zip(vec(raw),vec(offsets))]
def motor(q,offsets):return [a+b for a,b in zip(vec(q),vec(offsets))]
def inside(q,limits):return all(lo-1e-9<=v<=hi+1e-9 for v,(lo,hi) in zip(vec(q),limits))
def raw_limits(offsets):
    return [(max(lo+o,ml),min(hi+o,mh)) for (lo,hi),o,(ml,mh) in zip(LIM_R6,vec(offsets),MOTOR_LIMITS)]
def raw_safe(raw,offsets):
    return offsets is not None and inside(raw,MOTOR_LIMITS) and inside(logical(raw,offsets),LIM_R6)
