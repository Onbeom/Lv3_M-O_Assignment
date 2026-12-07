#!/usr/bin/env python3
"""run6 (Lv3 L3-41 Y2): bin-pose robustness of the run5 look pose + swing. Calculation only, operational=False.
RULE FILE of run6: its SHA goes into RUN6/prereg.json before `run`. Editing it after the prereg closes run6.

Subject: run5 pack F rows (chocoemong190_50y g0.8 = the only strict pack path; other pack rows reference) at their
nominal drop stance (front .069, psi 0, e 0). For J3 level L (run3 levels in order: .02 m / 3 deg, .015 / .05 rad,
.01 / .025 rad) the 8 surrounding grid points (psi in {-L,0,+L}) x (e in {-L,0,+L}) minus the centre are tested.
At each point (= the bin pose the robot re-estimates from the tag after docking):
  1 drop solve + full drop-sequence FCL (C2.solve, C2.fcl_eval: run3 J3 rule) -> q_in and footprint;
  2 look pose re-picked by the run5 prereg order (d5_drop_look_v1.order, dj4 0 and +.05, up to LOOK_FCL_MAX FCL tries):
    floor 4 corners visible with robot + carried-item mask AND look/swing FCL (centre -> look -> q_in, <= .05 rad)
    gated categories >= .01 (d5_drop_look_v1.GATED, item + tutor bin + lidar 75/83/91);
  3 recorded too: whether the NOMINAL row's look pose (fixed dj1/dj4) still passes at that point.
A level passes when all 8 points pass (1 and 2). The row's robust tolerance is the largest passing level; None if
none. Report per row: nominal look kept or re-picked, worst gated distance per category, Y1 flag (any dj4 != 0 used).
Run: python3 d5_drop_look_robust_v1.py prereg RUN5_DIR RUN6_DIR
     python3 d5_drop_look_robust_v1.py run RUN6_DIR
"""
import hashlib, json, math, sys, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE / 'nav_cfg/real_maps'))
import d5_drop_contract_v1 as C1
import d5_drop_contract_v2 as C2
import d5_drop_look_v1 as L
import drive_pose_contract_v2 as D2

LEVELS = [dict(e=.02, psi=math.radians(3.)), dict(e=.015, psi=.05), dict(e=.01, psi=.025)]
SUBJECT = 'chocoemong190_50y/lying/g0.8'
RULE = dict(schema='d5_drop_look_robust_rule_v1', levels=LEVELS, points='3x3 grid around the nominal stance minus centre',
            subject=SUBJECT, reference='other run5 pack F rows', look_rule='d5_drop_look_v1 order/GATED/LOOK_FCL_MAX',
            drop_rule='C2.solve + C2.fcl_eval (run3 J3)', pass_rule='all 8 points pass drop + look', y1='flag dj4 != 0')


def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def point(c, k, nominal_look):
    import drive_pose_v2_search as V1
    st = C1.stance('F', **k); best, _ = C2.solve(c, 'F', k)
    if not best: return dict(stance=k, passed=False, reason='drop_solve')
    fe = C2.fcl_eval(c, 'F', k, best['x_c'], best['y_c'])
    if not fe.get('passed'): return dict(stance=k, passed=False, reason='drop_fcl')
    ok, why, res = C2.seq_for(c, 'F', st, best['x_c'], best['y_c']); q_in = list(res['q_in'])
    fp = fe['footprint']; xy = (fp['xmin'], fp['xmax'], fp['ymin'], fp['ymax'])
    vis = L.Vis(c); c0 = list(D2.CENTER_LOGICAL); lo4, hi4 = D2.LIM_OMX[3]
    out = dict(stance=k, x_c=best['x_c'], y_c=best['y_c'])
    if vis.floor(c0, st, xy)['ok']:
        out.update(passed=True, look='centre'); return out
    nl = None
    if nominal_look:
        q = [c0[0] + nominal_look['dj1'], c0[1], c0[2], c0[3] + nominal_look['dj4']]
        f = vis.floor(q, st, xy)
        nl = dict(vis=f['ok'])
        if f['ok']: nl.update(L.swing_fcl(c, 'F', st, q, q_in)); nl['worst'] = {kk: v['min_m'] for kk, v in nl['worst'].items()}
    out['nominal_look'] = nl
    tried = 0
    for d1, d4 in L.order():
        q = [c0[0] + d1, c0[1], c0[2], c0[3] + d4]
        if not lo4 <= q[3] <= hi4 or not vis.floor(q, st, xy)['ok']: continue
        if tried >= L.LOOK_FCL_MAX: break
        tried += 1
        if V1.current(q)[0] * 1.5 > L.CURRENT_CAP_MA: continue
        sw = L.swing_fcl(c, 'F', st, q, q_in)
        if sw['passed']:
            out.update(passed=True, look=dict(dj1=d1, dj4=d4), worst={kk: v['min_m'] for kk, v in sw['worst'].items()}); return out
    out.update(passed=False, reason='look', tried=tried); return out


def _job(a):
    row, lvl, sp, se = a
    c = L.combo_dict(row['combo']); k = dict(row['stance'])
    kk = dict(k, psi=round(k['psi'] + sp * lvl['psi'], 5), e=round(k['e'] + se * lvl['e'], 5))
    r = point(c, kk, row['look'])
    return dict(r, combo=row['combo'], d=k['d'], level=lvl, sp=sp, se=se)


def prereg(run5, run6):
    run5 = Path(run5).resolve(); run6 = Path(run6); run6.mkdir(parents=True, exist_ok=True); p = run6 / 'prereg.json'
    if p.exists(): raise SystemExit('prereg.json exists (new folder for changes)')
    files = {'run5/look/look.json': run5 / 'look/look.json', 'run5/prereg.json': run5 / 'prereg.json', 'd5_drop_look_v1': Path(L.__file__),
             'd5_drop_contract_v1': Path(C1.__file__), 'd5_drop_contract_v2': Path(C2.__file__), 'drive_pose_contract_v2': Path(D2.__file__)}
    doc = dict(schema='d5_drop_look_robust_v1_prereg', source='Lv3 L3-41 Y2 (N1 condition), N3', rule=RULE, rule_file=str(Path(__file__).resolve()),
               rule_sha256=sha(__file__), run5=str(run5), inputs={k: dict(path=str(v.resolve()), sha256=sha(v)) for k, v in files.items()},
               decision='robust tolerance per row = largest level whose 8 points pass; if the subject rows get a smaller level than '
                        'run3 J3, the strict path condition uses that smaller level (conservative); None -> the row is not strict-robust',
               written_unix=time.time())
    p.write_text(json.dumps(doc, indent=1)); print(p, sha(p))


def run(run6):
    run6 = Path(run6).resolve(); pre = json.loads((run6 / 'prereg.json').read_text())
    if pre['rule_sha256'] != sha(__file__): raise SystemExit('rule file changed after prereg: close run6')
    for k, v in pre['inputs'].items():
        if sha(v['path']) != v['sha256']: raise SystemExit(f'input {k} changed after prereg')
    look = json.loads((Path(pre['run5']) / 'look/look.json').read_text())
    rows = [r for r in look['rows'] if r['cand'] == 'F' and r['combo'].startswith('chocoemong') and r['look'] is not None]
    t0 = time.time(); results = {}
    pts = [(sp, se) for sp in (-1, 0, 1) for se in (-1, 0, 1) if (sp, se) != (0, 0)]
    pending = {(r['combo'], r['stance']['d']): r for r in rows}
    for li, lvl in enumerate(LEVELS):
        if not pending: break
        jobs = [(r, lvl, sp, se) for r in pending.values() for sp, se in pts]
        with ProcessPoolExecutor(20) as ex: out = list(ex.map(_job, jobs))
        for key, r in list(pending.items()):
            mine = [o for o in out if (o['combo'], o['d']) == key]
            results.setdefault(key, []).append(dict(level=lvl, passed=all(o['passed'] for o in mine), points=mine))
            if all(o['passed'] for o in mine): pending.pop(key)
        print('level', li, 'done', round(time.time() - t0), 'pending', len(pending), flush=True)
    summ = {}
    for (combo, d), lv in results.items():
        tol = next((x['level'] for x in lv if x['passed']), None)
        last = next((x for x in lv if x['passed']), lv[-1])
        worst = {}
        for o in last['points']:
            for kk, v in (o.get('worst') or {}).items(): worst[kk] = min(worst.get(kk, 9), v)
        summ[f'{combo}|{d:.2f}'] = dict(subject=combo == SUBJECT, robust_tol=tol,
            nominal_look_kept=all((o.get('nominal_look') or {}).get('passed', o.get('look') == 'centre') for o in last['points']),
            dj4_nonzero_used=any(isinstance(o.get('look'), dict) and o['look']['dj4'] != 0 for o in last['points']),
            fail_reasons=sorted({o.get('reason') for x in lv for o in x['points'] if not o['passed']} - {None}),
            worst_gated={kk: v for kk, v in worst.items() if kk in L.GATED})
    (run6 / 'robust.json').write_text(json.dumps(dict(schema='d5_drop_look_robust_v1', operational=False, prereg_sha256=sha(run6 / 'prereg.json'),
        summary=summ, results={f'{k[0]}|{k[1]:.2f}': v for k, v in results.items()}, elapsed_s=round(time.time() - t0, 1),
        limitations=['nominal URDF / tutor bin / item hull; static FCL samples', 'bin pose varied only in psi and e (J3 box), d fixed']), indent=1))
    print(json.dumps(summ, indent=1))


if __name__ == '__main__':
    a = sys.argv
    if a[1] == 'prereg': prereg(a[2], a[3])
    elif a[1] == 'run': run(a[2])
    else: raise SystemExit(__doc__)
