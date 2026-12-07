"""Pure identity and continuous-stationarity records for the TEST perception pipeline."""
import hashlib
import json
import math
import numpy as np

IDENTITY=('request_id','camera_id','frame_id','world_frame','clock_id','owner_id','motion_generation')


def valid_observation(d,depth_stamp):
    if not isinstance(d,dict):return False
    if any(not isinstance(d.get(k),str) or not d[k] for k in IDENTITY[:-1]):return False
    return (type(d.get('motion_generation')) is int and d['motion_generation']>=0
            and type(d.get('sequence')) is int and d['sequence']>=0
            and isinstance(d.get('generated_t'),(int,float)) and math.isfinite(d['generated_t'])
            and abs(d['generated_t']-depth_stamp)<=1e-6)


def observation_binding(regions):
    payload=dict(observation=regions['observation'],stamp=regions['stamp'],objects=regions['objects'])
    return hashlib.sha256(json.dumps(payload,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


class StillWindow:
    """Continuous sampled positions, velocities AND owner command-generation; endpoints are insufficient.

    Physical adapters must supply real observation/generation sources; this pure record grants no motion.
    """
    def __init__(self,owner_id,generation,clock_id):
        self.owner_id,self.generation,self.clock_id=owner_id,generation,clock_id
        self.samples=[];self.valid=True;self.reason=None

    def add(self,t,sequence,base,joints,vx=0.,wz=0.,command_nonzero=False,
            owner_id=None,generation=None,clock_id=None):
        def fail(reason):self.valid=False;self.reason=reason;return False
        if not self.valid:return False
        if (owner_id!=self.owner_id or generation!=self.generation or clock_id!=self.clock_id
                or command_nonzero is not False):return fail('owner_generation_or_command_changed')
        p=np.asarray(base,float);q=np.asarray(joints,float)
        if (p.shape!=(3,) or q.shape!=(4,) or not np.isfinite(p).all() or not np.isfinite(q).all()
                or not all(math.isfinite(x) for x in (t,vx,wz)) or type(sequence) is not int):
            return fail('invalid_motion_observation')
        if abs(vx)>.005 or abs(wz)>.01:return fail('nonzero_measured_velocity')
        if self.samples:
            prev=self.samples[-1];first=self.samples[0]
            if not 0<t-prev['t']<=.2 or sequence<=prev['sequence']:return fail('motion_observation_gap_or_replay')
            if (np.linalg.norm(p[:2]-first['base'][:2])>.005
                    or abs(math.remainder(p[2]-first['base'][2],2*math.pi))>.01
                    or np.max(np.abs(q-first['joints']))>.01):return fail('moved_during_classification')
        self.samples.append(dict(t=t,sequence=sequence,base=p,joints=q))
        return True

    def covers(self,start,end,owner_id,generation,clock_id):
        return (self.valid and len(self.samples)>=2 and self.samples[0]['t']<=start<=end<=self.samples[-1]['t']
                and (owner_id,generation,clock_id)==(self.owner_id,self.generation,self.clock_id))
