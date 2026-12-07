#!/usr/bin/env python3
"""Index v1c = index_v1b + user-reviewed boxes + auto box v2 + coarse view-angle stratum. Inputs are only read.

    python3 lessons/13-react/orbit_train_index_v1c.py

Inputs: artifacts/orbit_train_v1/index_v1b.jsonl (4d88ab37), boxes_v2.jsonl (orbit_box_v2.py),
review/events.jsonl (orbit_box_review.py, last event per frame wins) and review/lap_ref.json (user face-on frame per lap).
Output: index_v1c.jsonl + INDEX_v1c.json (sha of every input, correction table, stratum counts per split).

- box_rev = the user's box (status ok) or None (status unusable). box_auto = boxes_v2 (what a robot would have).
- view = coarse stratum from odom lap angle relative to the user's face-on frame (Lv3: NOT a training target, only for
  per-stratum scores and split checks; odom angle error is several degrees). Symmetry period: carton 90, pentagonal
  prism standing 72, lying cylinder/bottle 180, coke standing = round (no stratum).
  period 90/72: face |d|<=15, corner |d|>=p/2-15, else oblique. period 180: side |d|<=20, end >=70, else oblique.
- No crushed items in this data (none captured yet).
"""
import hashlib, json, sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
D = REPO / 'artifacts/orbit_train_v1'
sha = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()


def period(item, orient):
    if orient.startswith('lying'):
        return 90 if item.startswith('chocoemong') else 180
    return {'coke250': 0, 'pokeball_soda220_label': 72, 'pokeball_soda220_nolabel': 72}.get(item, 90)


def view(item, orient, angle, ref):
    p = period(item, orient)
    if not p:
        return 'round', None
    d = ((angle - ref) % p + p) % p
    if d > p / 2:
        d -= p
    a = abs(d)
    if p == 180:
        return ('side' if a <= 20 else 'end' if a >= 70 else 'oblique'), round(d, 1)
    return ('face' if a <= 15 else 'corner' if a >= p / 2 - 15 else 'oblique'), round(d, 1)


def main():
    src = {k: D / k for k in ('index_v1b.jsonl', 'boxes_v2.jsonl', 'review/events.jsonl', 'review/lap_ref.json')}
    idx = [json.loads(x) for x in src['index_v1b.jsonl'].read_text().splitlines()]
    v2 = {(b['lap'], b['i']): b for b in map(json.loads, src['boxes_v2.jsonl'].read_text().splitlines())}
    ev = {}
    for s in src['review/events.jsonl'].read_text().splitlines():
        e = json.loads(s)
        ev[e['key']] = e
    ref = json.loads(src['review/lap_ref.json'].read_text())
    rows, corr, strata = [], {}, {}
    for r in idx:
        b = v2[(r['lap'], r['i'])]
        r = dict(r, box_auto=b['box_v2'], box_auto_src=b['src'], box_rev=None, review=None, box_edited=None,
                 occluded=None, view=None, view_deg=None, crushed=False)
        if r['split'] != 'excluded':
            e = ev.get(f"{r['lap']}/{r['i']}")
            if e is None:
                sys.exit(f"not reviewed: {r['lap']}/{r['i']}")
            r.update(review=e['status'], box_rev=e['box'] if e['status'] == 'ok' else None,
                     box_edited=bool(e['status'] == 'ok' and e['box'] != b['box_v2']), occluded=bool(e.get('occluded')))
            r['view'], r['view_deg'] = view(r['item'], r['orientation'], r['angle_deg'] % 360., ref[r['lap']]['angle'])
            c = corr.setdefault(r['label'], dict(n=0, edited=0, unusable=0, occluded=0))
            c['n'] += 1
            c['edited'] += r['box_edited']
            c['unusable'] += r['review'] == 'unusable'
            c['occluded'] += r['occluded']
            k = f"{r['label']}|{r['split']}"
            strata.setdefault(k, {})
            strata[k][r['view']] = strata[k].get(r['view'], 0) + 1
        rows.append(r)
    out = D / 'index_v1c.jsonl'
    out.write_text(''.join(json.dumps(x, ensure_ascii=False) + '\n' for x in rows))
    n = sum(c['n'] for c in corr.values())
    summary = dict(schema='orbit_train_index_v1c', frames=len(rows), reviewed=n, sha256=sha(out),
                   inputs={k: sha(p) for k, p in src.items()}, lap_ref=ref,
                   edited_total=sum(c['edited'] for c in corr.values()),
                   unusable_total=sum(c['unusable'] for c in corr.values()), correction_by_label=corr,
                   view_counts=strata, crushed='none captured: every row crushed=false',
                   note='view = odom angle stratum for scoring/split checks only, not a target or pose truth')
    (D / 'INDEX_v1c.json').write_text(json.dumps(summary, indent=1, ensure_ascii=False))
    print(len(rows), n, summary['edited_total'], summary['unusable_total'], summary['sha256'][:8])


if __name__ == '__main__':
    main()
