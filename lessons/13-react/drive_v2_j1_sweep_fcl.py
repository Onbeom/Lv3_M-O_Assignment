"""Lv3 L3-30 F1: FCL over the whole look sweep of drive_v2 (joint1 centre-theta .. centre+theta, step <= .05 rad),
lidar housing 75/83/91 mm. Model only (nominal URDF + existing FCL binary); no device. Output folder must be new.
Run: python3 drive_v2_j1_sweep_fcl.py ../../artifacts/drive_v2_j1_sweep_fcl_v1"""
import hashlib, json, math, sys, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import drive_pose_v2_search as V1
import drive_pose_contract_v2 as D2

STEP_MAX = .05


def main(out):
    out = Path(out)
    if out.exists(): raise SystemExit('output folder exists')
    out.mkdir(parents=True)
    import capture_lidar_measured as LM
    for mm in V1.PREREG['lidar_cases_mm']:
        p = out / f'robot_lidar_{int(mm)}mm.urdf'; LM.make_urdf(p, mm / 1000); V1.LIDAR_URDFS[f'lidar_{int(mm)}mm'] = p
    c = list(D2.CENTER_LOGICAL); th = D2.LOOK_THETA_RAD
    n = math.ceil(2 * th / STEP_MAX)
    qs = [[c[0] - th + 2 * th * i / n] + c[1:] for i in range(n + 1)]
    t0 = time.time()
    with ProcessPoolExecutor(12) as ex:
        rows = list(ex.map(V1.fcl, [[q] for q in qs]))
    per = [dict(j1=round(q[0], 5), **{k: dict(min_m=round(r[k]['min_m'], 5), lidar_min_m=round(r[k]['lidar_min_m'], 5), contacts=r[k]['contacts'])
                                      for k in r}) for q, r in zip(qs, rows)]
    worst = {k: min(per, key=lambda x: min(x[k]['min_m'], x[k]['lidar_min_m'])) for k in V1.LIDAR_URDFS}
    summ = {k: dict(min_m=min(x[k]['min_m'] for x in per), lidar_min_m=min(x[k]['lidar_min_m'] for x in per),
                    contacts=sorted({cc for x in per for cc in x[k]['contacts']}), worst_j1=worst[k]['j1']) for k in V1.LIDAR_URDFS}
    ok = all(v['min_m'] >= V1.PREREG['fcl_pass_m'] and v['lidar_min_m'] >= V1.PREREG['fcl_pass_m'] and not v['contacts'] for v in summ.values())
    rep = dict(schema='drive_v2_j1_sweep_fcl_v1', contract_id=D2.CONTRACT_ID, contract_sha=D2.contract_sha(), centre=c, theta=th,
               n_samples=len(qs), step_rad=round(2 * th / n, 5), pass_m=V1.PREREG['fcl_pass_m'], all_pass=ok, summary=summ, samples=per,
               script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(), elapsed_s=round(time.time() - t0, 1),
               limitations=['centre j2..j4 only (no hold corners along the sweep)', 'nominal URDF; real cable/sag not modelled'])
    (out / 'sweep.json').write_text(json.dumps(rep, indent=1))
    print(json.dumps(dict(all_pass=ok, n=len(qs), step=rep['step_rad'], summary=summ), indent=1))


if __name__ == '__main__':
    main(sys.argv[1])
