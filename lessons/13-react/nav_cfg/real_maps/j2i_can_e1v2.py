#!/usr/bin/env python3
"""L3-31 K3 (ii-0) quick check: J2(i) can-bin drop reachability with E1v2 (envelopes_v2.json), baseline / widened drop
definition / 26 robust_03 fit perturbations, maps A/B/C. Reuses j2i_can_decompose.job unchanged. Calculation only.
Run: python3 j2i_can_e1v2.py MAPS_DIR ENVELOPES_V2_JSON OUT_DIR"""
import hashlib, json, sys, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import j2i_can_decompose as J
import se2_fixture_v2 as F


def main(maps_dir, env_json, out):
    out = Path(out); out.mkdir(parents=True, exist_ok=False)
    maps_dir, env_json = str(Path(maps_dir).resolve()), str(Path(env_json).resolve())
    layout = json.loads(F.LAYOUT_PATH.read_text()); jobs = []
    for L in 'ABC':
        b = dict(maps_dir=maps_dir, env_json=env_json, letter=L, env='E1v2', raster='base')
        for bin_ in ('can', 'pet', 'pack'):
            jobs.append({**b, 'bin': bin_, 'variant': f'base_{bin_}', 'def': J.DEF0})
        jobs.append({**b, 'bin': 'can', 'variant': 'def_wide', 'def': J.DEF_WIDE})
        for k, p in enumerate(F.perturbations(layout['fit_perturbations']['robust_03'])):
            if p != (0., 0., 0.):
                jobs.append({**b, 'bin': 'can', 'variant': f'fit_r03_{k}', 'pert': list(p), 'def': J.DEF0})
                jobs.append({**b, 'bin': 'can', 'variant': f'fit_r03_{k}_wide', 'pert': list(p), 'def': J.DEF_WIDE})
    sha = lambda p: hashlib.sha256(Path(p).read_bytes()).hexdigest()
    (out / 'prereg.json').write_text(json.dumps(dict(schema='j2i_can_e1v2_prereg', n_jobs=len(jobs), env='E1v2', envelopes_sha256=sha(env_json),
                                                     script_sha256=sha(__file__), decompose_sha256=sha(J.__file__)), indent=1))
    t0 = time.monotonic(); F.reach_table()
    with ProcessPoolExecutor(12) as ex:
        rows = list(ex.map(J.job, jobs))
    summ = {}
    for L in 'ABC':
        r = [x for x in rows if x['letter'] == L]; g = {x['variant']: x for x in r}
        summ[L] = dict({k: dict(reached=g[k]['reached'], pose_free=g[k]['pose_free']) for k in ('base_can', 'base_pet', 'base_pack', 'def_wide')},
                       fit_r03=sum(x['reached'] > 0 for x in r if x['variant'].startswith('fit') and not x['variant'].endswith('wide')),
                       fit_r03_wide=sum(x['reached'] > 0 for x in r if x['variant'].endswith('wide') and x['variant'].startswith('fit')))
    (out / 'result.json').write_text(json.dumps(dict(schema='j2i_can_e1v2_v1', operational=False, summary=summ, rows=rows,
                                                    elapsed_s=round(time.monotonic() - t0, 1)), indent=1))
    print(json.dumps(summ, indent=1))


if __name__ == '__main__':
    main(*sys.argv[1:4])
