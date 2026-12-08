"""C2 R2: 640x480 (r1_after.json) vs converted 640x360 (r2_after_360.json), same frames. Criterion (C2 table):
ROI centre at x'=.75x+80, y'=.75y within +-max(3 px, PAD 360 = 6) and the same ok / reason per frame.
Reports mismatched frames with reasons only; no constant is tuned."""
import json, collections, sys
a = json.load(open('r1_after.json')); b = json.load(open('r2_after_360.json'))
TOL = max(3, 6)
out = dict(n=0, same_ok=0, same_reason=0, roi_both=0, roi_within=0, mism=[], combine=[], view=collections.Counter(), pick=collections.Counter())
def ctr(r): return (r[0] + r[2] / 2, r[1] + r[3] / 2)
for x, y in zip(a['find_roi'], b['find_roi']):
    assert (x['lap'], x['i']) == (y['lap'], y['i'])
    p, q = x['res'], y['res']; out['n'] += 1
    ok = p.get('ok') == q.get('ok'); rs = p.get('reason') == q.get('reason')
    out['same_ok'] += ok; out['same_reason'] += rs
    why = []
    if not ok: why.append('ok %s->%s' % (p.get('ok'), q.get('ok')))
    if not rs: why.append('reason %r->%r' % (p.get('reason'), q.get('reason')))
    if p.get('roi') and q.get('roi'):
        out['roi_both'] += 1
        (u, v), (u2, v2) = ctr(p['roi']), ctr(q['roi'])
        d = max(abs(.75 * u + 80 - u2), abs(.75 * v - v2))
        if d <= TOL: out['roi_within'] += 1
        else: why.append('roi centre off %.1f px' % d)
    if why:
        out['mism'].append(dict(lap=x['lap'], i=x['i'], why=why, n_cand=(len(p.get('candidates', [])), len(q.get('candidates', [])))))
for x, y in zip(a['combine'], b['combine']):   # combine -> [roi or None, text]
    (ra, ta), (rb, tb) = x['res'], y['res']
    d = None
    if ra and rb:
        (u, v), (u2, v2) = ctr(ra), ctr(rb); d = round(max(abs(.75 * u + 80 - u2), abs(.75 * v - v2)), 1)
    out['combine'].append(dict(lap=x['lap'], same_found=(ra is None) == (rb is None), same_text=ta == tb, centre_off_px=d, a=ta, b=tb))
for x, y in zip(a['view_extremes'], b['view_extremes']):
    out['view'][('same' if (isinstance(x['res'], str)) == (isinstance(y['res'], str)) else 'diff_refusal')] += 1
for x, y in zip(a['pick'], b['pick']):
    for k in x['res']:
        out['pick'][('none' if x['res'][k] is None else 'val') + '->' + ('none' if y['res'][k] is None else 'val')] += 1
out['view'] = dict(out['view']); out['pick'] = dict(out['pick'])
json.dump(out, open('r2_compare.json', 'w'), indent=1, ensure_ascii=False)
print({k: v for k, v in out.items() if k not in ('mism', 'combine')}, 'mismatched frames', len(out['mism']))
c = collections.Counter(w.split(' ')[0] + (' ' + w.split("'")[1] if "reason" in w and "'" in w else '') for m in out['mism'] for w in m['why'])
print(c.most_common(12))
for m in out['mism'][:12]: print(m)
print([(c['lap'][:22], c['same_found'], c['same_text'], c['centre_off_px']) for c in out['combine']])
