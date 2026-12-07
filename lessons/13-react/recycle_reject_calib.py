#!/usr/bin/env python3
"""Unknown/non-target rejection calibration path (L3-21 C1~C4). CPU only; no model, ROS or robot.

calibrate(): fixed-sequence threshold test on a calibration-only role.
  - Primary rule fixed before calibration (C2); the other rule is recorded only, never used by the gate.
  - Grid is pre-recorded and strictly decreasing (strict -> loose); stop at the first failure and keep the
    previous value; first value failing -> insufficient_calibration (C1).
  - Independent unit = non-target object x run (unit_id), not frames; a unit is a false accept if ANY of its
    frames is accepted as a target (C3).
  - Pass condition: one-sided Clopper-Pearson upper bound (1-alpha) of unit false-accept rate <= epsilon.
  - Target-vs-target confusion is recorded separately; this calibration does not control it (C4).
calibrated_gate(): decides only if calibration.json SHA, a separate approval record, and the score path
  (freeze SHA, preprocessing spec SHA, model revision) all match (C4); otherwise hold.
"""
import argparse
from collections import defaultdict
import hashlib
import json
import math
from pathlib import Path

from scipy.stats import beta

CLASSES=('can','pet','pack','other')
TARGETS=('can','pet','pack')
NONTARGET_TRUTH=('other','distractor')
RULES=('top1','margin')
DEFAULTS=dict(epsilon=.05,alpha=.05,unit='non-target object x run (unit_id); unit false accept if any frame accepted')


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def cp_upper(k,n,alpha):
    """One-sided Clopper-Pearson upper bound."""
    if n<=0 or not 0<=k<=n:raise ValueError('invalid binomial count')
    return 1. if k==n else float(beta.ppf(1-alpha,k+1,n-k))


def predict(raw,rule):
    """Returns (predicted class, rule score) or None when the scores are invalid."""
    try:
        s=[float(v) for v in raw]
    except (TypeError,ValueError):return None
    if len(s)!=4 or not all(math.isfinite(v) for v in s) or rule not in RULES:return None
    order=sorted(range(4),key=lambda i:(-s[i],i));c=order[0]
    return CLASSES[c],(s[c] if rule=='top1' else s[c]-s[order[1]])


def accepted(raw,rule,threshold):
    p=predict(raw,rule)
    return p is not None and p[0] in TARGETS and p[1]>=threshold


def check_disjoint(rows,excluded_rows):
    """Calibration role must not share id, source_group or image SHA with train/holdout/eval rows."""
    keys=('id','source_group','sha256')
    used={k:{r.get(k) for r in excluded_rows if r.get(k) is not None} for k in keys}
    for r in rows:
        if r.get('role')!='calibration':raise ValueError('calibration role required')
        for k in keys:
            if r.get(k) is None:raise ValueError('missing '+k)
            if r[k] in used[k]:raise ValueError('calibration overlaps another role: '+k)


def units(rows):
    out=defaultdict(list)
    for r in rows:
        if r['truth'] not in TARGETS+NONTARGET_TRUTH:raise ValueError('unknown truth label')
        out[r['unit_id']].append(r)
    for uid,frames in out.items():
        if len({f['truth'] for f in frames})!=1:raise ValueError('unit mixes truth labels: '+uid)
    return out


def evaluate(rows,rule,threshold):
    u=units(rows);non=[f for f in u.values() if f[0]['truth'] in NONTARGET_TRUTH];tgt=[f for f in u.values() if f[0]['truth'] in TARGETS]
    fa=sum(any(accepted(x['raw_scores'],rule,threshold) for x in f) for f in non)
    keep=[sum(accepted(x['raw_scores'],rule,threshold) for x in f)/len(f) for f in tgt]
    confused=sum(any(accepted(x['raw_scores'],rule,threshold) and predict(x['raw_scores'],rule)[0]!=x['truth'] for x in f) for f in tgt)
    return dict(threshold=threshold,nontarget_units=len(non),nontarget_unit_false_accepts=fa,target_units=len(tgt),
                target_mean_frame_retention=sum(keep)/len(keep) if keep else None,
                target_units_with_cross_target_confusion=confused)


def fixed_sequence(rows,rule,grid,epsilon,alpha):
    if len(grid)<1 or any(not math.isfinite(g) for g in grid) or any(b>=a for a,b in zip(grid,grid[1:])):
        raise ValueError('grid must be finite and strictly decreasing (strict -> loose)')
    steps=[];chosen=None
    for t in grid:
        e=evaluate(rows,rule,t)
        if e['nontarget_units']==0:raise ValueError('no non-target units')
        e['cp_upper']=cp_upper(e['nontarget_unit_false_accepts'],e['nontarget_units'],alpha);e['pass']=e['cp_upper']<=epsilon
        steps.append(e)
        if not e['pass']:break  # C1: stop at first failure, never look further down the grid
        chosen=e
    return chosen,steps


def calibrate(rows,excluded_rows,primary,grid,score_path,input_sha256,epsilon=DEFAULTS['epsilon'],alpha=DEFAULTS['alpha']):
    if primary not in RULES:raise ValueError('primary rule must be fixed before calibration')
    if not 0<epsilon<1 or not 0<alpha<.5:raise ValueError('invalid epsilon/alpha')
    if set(score_path)!={'freeze_sha256','preprocessing_spec_sha256','model_revision'} or not all(isinstance(v,str) and v for v in score_path.values()):
        raise ValueError('score path identity required')
    check_disjoint(rows,excluded_rows)
    chosen,steps=fixed_sequence(rows,primary,list(grid),epsilon,alpha)
    secondary=[r for r in RULES if r!=primary][0]
    _,secondary_steps=fixed_sequence(rows,secondary,list(grid),epsilon,alpha)
    return dict(status='calibrated' if chosen else 'insufficient_calibration',approved=False,
        primary_rule=primary,threshold=chosen['threshold'] if chosen else None,epsilon=epsilon,alpha=alpha,
        bound='one-sided Clopper-Pearson upper of unit false-accept rate',grid=list(grid),procedure='fixed sequence strict->loose, stop at first failure',
        unit_definition=DEFAULTS['unit'],frames=len(rows),units=len(units(rows)),steps=steps,
        secondary_rule_record_only=dict(rule=secondary,steps=secondary_steps,used_by_gate=False),
        score_path=score_path,input_sha256=input_sha256,
        limitations=['does not control target-vs-target confusion (recorded per step only)',
                     'non-target runs require separate capture; orbit plan items are targets only',
                     'scores are not probabilities'])


def calibrated_gate(raw,calibration_path,approval_path,score_path):
    """Hold unless calibration, separate approval and score path all match."""
    try:
        cal_sha=digest(calibration_path);cal=json.loads(Path(calibration_path).read_text())
        approval=json.loads(Path(approval_path).read_text())
    except (OSError,ValueError,TypeError):return {'decision':'hold','reason':'missing_calibration_or_approval'}
    if approval.get('approved') is not True or approval.get('calibration_sha256')!=cal_sha:return {'decision':'hold','reason':'calibration_not_approved'}
    if cal.get('status')!='calibrated' or cal.get('primary_rule') not in RULES or not isinstance(cal.get('threshold'),(int,float)):
        return {'decision':'hold','reason':'insufficient_calibration'}
    if cal.get('score_path')!=score_path:return {'decision':'hold','reason':'score_path_changed'}
    p=predict(raw,cal['primary_rule'])
    if p is None:return {'decision':'hold','reason':'invalid_scores'}
    if p[0]=='other':return {'decision':'reject','reason':'non_target','label':'other'}
    if p[1]>=cal['threshold']:return {'decision':'accept','reason':'calibrated_gate_pass','label':p[0]}
    return {'decision':'reobserve','reason':'below_calibrated_threshold','label':p[0]}


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('scores_jsonl');ap.add_argument('excluded_jsonl',nargs='+');ap.add_argument('--primary',required=True,choices=RULES)
    ap.add_argument('--grid',required=True,help='comma separated, strictly decreasing');ap.add_argument('--score-path',required=True,help='json file')
    ap.add_argument('--out',required=True)
    a=ap.parse_args();out=Path(a.out)
    if out.exists():raise SystemExit('output exists')
    rows=[json.loads(x) for x in Path(a.scores_jsonl).read_text().splitlines()]
    excl=[json.loads(x) for p in a.excluded_jsonl for x in Path(p).read_text().splitlines()]
    res=calibrate(rows,excl,a.primary,[float(x) for x in a.grid.split(',')],json.loads(Path(a.score_path).read_text()),
                  {p:digest(p) for p in [a.scores_jsonl,*a.excluded_jsonl,a.score_path]})
    out.write_text(json.dumps(res,indent=2));print(json.dumps({k:res[k] for k in ('status','threshold','units','frames')},indent=2))
