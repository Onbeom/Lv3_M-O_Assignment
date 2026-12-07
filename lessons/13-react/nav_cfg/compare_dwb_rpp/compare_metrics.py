"""Pure observation accounting; command reception is not controller compute time."""
import math
import numpy as np


def intervals(times,start,end):
    values=np.asarray([t for t in times if start<=t<=end],dtype=float)
    if len(values)<2: return {'count':len(values),'p50':None,'p95':None,'max':None,'over_200ms':None}
    gaps=np.diff(values)
    return {'count':len(values),'p50':float(np.percentile(gaps,50)),
            'p95':float(np.percentile(gaps,95)),'max':float(gaps.max()),
            'over_200ms':float(np.mean(gaps>.2))}


def assess(streams,start,end):
    reasons=[]
    if not (math.isfinite(start) and math.isfinite(end) and end>start):
        return {'valid':False,'reasons':['invalid observation window']}
    for key in ('scan','tf','truth'):
        ts=[float(t) for t in streams.get(key,[]) if start<=t<=end]
        if len(ts)<2 or not all(math.isfinite(t) for t in ts):
            reasons.append(f'{key}: missing samples');continue
        if any(b<a for a,b in zip(ts,ts[1:])):
            reasons.append(f'{key}: time reversed')
        # Include coverage at both boundaries, not only gaps between received data.
        if max(np.diff([start,*ts,end]))>.5:
            reasons.append(f'{key}: coverage gap >0.5s')
    command_times=[float(t) for t in streams.get('cmd',[]) if start<=t<=end]
    first=command_times[0] if command_times else None
    if len(command_times)<2:
        reasons.append('cmd: missing samples')
    else:
        if any(b<a for a,b in zip(command_times,command_times[1:])):
            reasons.append('cmd: time reversed')
        # Keep every gap after the first received command, including recovery and end coverage.
        if max(np.diff([*command_times,end]))>.5:
            reasons.append('cmd: active coverage gap >0.5s')
    return {'schema_version':2,'valid':not reasons,'reasons':reasons,
            'action_window_s':{'start':start,'end':end,'duration':end-start},
            'first_command_delay_s':None if first is None else first-start,
            'active_command_window_s':None if first is None else {'start':first,'end':end},
            'initial_command_delay_note':'reported separately, not hidden or classified as an internal receive gap',
            'command_receive_intervals_s':intervals(streams.get('cmd',[]),start,end),
            'controller_compute_time_s':None,'recovery_count':None,
            'recovery_note':'not instrumented; unknown, never assume zero'}
