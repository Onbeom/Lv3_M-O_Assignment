#!/usr/bin/env python3
"""L3-13 R5 summary of the TACO visual review (reads decisions.json 'final'; writes nothing unless --out).

  python3 sim/recycle_synth/taco_review_r5.py <index_v3 manifest.jsonl> <decisions.json> [--out summary.json]

Reports label x role accept/reject, reject-reason buckets, accepted class counts per role (small cells flagged),
and the S4 merge/cross-pair judgments recorded below. Reason buckets are keyword groupings of the reasons the
reviewer wrote while looking at the sheets; they summarise, they do not decide anything.
"""
import json, sys
from collections import Counter, defaultdict

BUCKETS = [  # first match wins
    ('sleeved_or_opaque_not_clear_pet', ('sleeved', 'opaque', 'not visibly clear', 'clear pet not evident')),
    ('torn_flattened_fragment', ('torn', 'fragment', 'flattened', 'crumpled', 'crushed', 'rolled', 'cut/deformed')),
    ('occlusion_or_sliver', ('occlu', 'clutter', 'hidden', 'sliver', 'behind', 'buried', 'only a thin', 'mostly')),
    ('blur_dark_lowres', ('blur', 'dark', 'low-res', 'too small', 'overexposed', 'low contrast', 'grey')),
    ('multi_object_or_other_item', ('multiple', 'two ', 'dominated', 'mixed', 'overlapp')),
    ('type_unclear', ('unclear', 'not evident', 'not identifiable', 'may be', 'vs ', 'ambiguous', 'jar', 'end only')),
]

# S4_00.jpg judgments made by looking at the sheet (pairs as listed by taco_regroup.json / cross check)
S4 = [
    dict(pair='taco:batch_6/000085.JPG a3275 | taco:batch_6/000010.JPG a3564', judgment='same',
         note='same crumpled evian (Mickey label) bottle on the same white table; merge is correct'),
    dict(pair='taco:batch_11/000095.jpg a893 | taco:batch_13/000045.jpg a1577,a1579', judgment='different',
         note='HAYAT bottle in roadside grass vs two Tiger cans between rocks; crop-dHash d=6 is a false positive. '
              'The merge only makes grouping stricter (no leak), so it is reported, not undone'),
    dict(pair='cross pair taco a4087 | warp_expand x048', judgment='different',
         note='different bottles (red-label crushed PET vs plain bottle on dark cloth)'),
]


def bucket(reason):
    r = reason.lower()
    for name, keys in BUCKETS:
        if any(k in r for k in keys):
            return name
    return 'other'


def main(manifest, decisions, out=None):
    rows = {r['annotation_id']: r for r in map(json.loads, open(manifest)) if 'annotation_id' in r}
    final = {int(k): v for k, v in json.load(open(decisions))['final'].items()}
    assert set(final) == set(rows)
    lr = defaultdict(Counter)
    reasons = Counter()
    reasons_by_label = defaultdict(Counter)
    for a, f in final.items():
        key = f"{rows[a]['label']}/{rows[a]['role']}"
        lr[key][f['decision']] += 1
        if f['decision'] == 'reject':
            b = bucket(f['reason'])
            reasons[b] += 1
            reasons_by_label[rows[a]['label']][b] += 1
    labels, roles = ['can', 'pet', 'pack', 'other'], ['train', 'dev', 'holdout']
    accepted = {lab: {ro: lr[f'{lab}/{ro}']['accept'] for ro in roles} for lab in labels}
    before = {lab: {ro: sum(lr[f'{lab}/{ro}'].values()) for ro in roles} for lab in labels}
    small = [f'{lab}/{ro} {before[lab][ro]}->{accepted[lab][ro]}' for lab in labels for ro in ('dev', 'holdout')
             if accepted[lab][ro] < 10]
    doc = dict(n=len(final), accept=sum(c['accept'] for c in lr.values()),
               reject=sum(c['reject'] for c in lr.values()),
               label_role={k: dict(v) for k, v in sorted(lr.items())},
               before=before, accepted=accepted, small_eval_cells=small,
               reject_reason_buckets=dict(reasons.most_common()),
               reject_reason_by_label={k: dict(v.most_common()) for k, v in reasons_by_label.items()},
               s4=S4, reviewer=json.load(open(decisions))['reviewer'],
               product_identity_verified=json.load(open(decisions))['product_identity_verified'])
    s = json.dumps(doc, indent=1, ensure_ascii=False)
    if out:
        open(out, 'w').write(s + '\n')
    print(s)


if __name__ == '__main__':
    a = sys.argv[1:]
    out = a[a.index('--out') + 1] if '--out' in a else None
    main(a[0], a[1], out)
