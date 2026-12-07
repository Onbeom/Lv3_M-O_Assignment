"""L3-14 C2 (Lv3 12-04 follow-up): arm-vs-lidar FCL at 83 +- 8 mm with the actual read6 record (model only, no device).

Changes vs capture_lidar_measured.py (v1 script and its output folder are kept unchanged):
- cases 75 / 83 / 91 mm (user eyeball estimate 83 mm, centre to centre; Lv3 asked +-8 mm). 68 mm excluded by Lv3 (user answer).
- read6 = actual snapshot file (3 samples, logical = raw - saved offsets, recomputed here and checked against the file).
- B envelope = 32 box edges at 1 deg + 3^4 interior grid; per-j1 worst gap table for the j1 window decision (C2 d).
Pass rule (Lv3): every case B envelope >= 10 mm. Housing/cable rules as v1 (square of the larger side +3 mm, cable ignored).
Run: python3 capture_lidar_measured_v2.py <new out_dir>
"""
import hashlib, itertools, json, math, sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import capture_limits as CL
import capture_lidar_measured as V1
from capture_limits_fcl import REPO

READ6_FILE = REPO / 'artifacts/pi_readonly_v1/user_v12_snapshot_20261203T095527Z.json'
CASES_MM = (75., 83., 91.)
B = V1.B
J1_HALF, JR_HALF = math.radians(15), math.radians(5)
PASS_M = .010


def read6_logical():
    d = json.loads(READ6_FILE.read_text())
    off = d['offsets']
    out = []
    for s, c in zip(d['read']['samples'], d['classification']['samples']):
        lg = [r - o for r, o in zip(s['raw_joints'], off)]
        if max(abs(a - b) for a, b in zip(lg, c['logical_joints'])) > 1e-9:
            raise SystemExit('read6 logical mismatch with file classification')
        out.append(lg)
    return dict(file=str(READ6_FILE.relative_to(REPO)), sha256=hashlib.sha256(READ6_FILE.read_bytes()).hexdigest(),
                boot_id=d['boot_id'], offsets=off, logical=out)


def envelope():
    lim = [(B[0] - J1_HALF, B[0] + J1_HALF)] + [(v - JR_HALF, v + JR_HALF) for v in B[1:]]
    poses = [B] + CL.edge_samples(lim, step_deg=1.)
    grid = [[(a + b) / 2 + (b - a) / 2 * s for (a, b), s in zip(lim, ss)] for ss in itertools.product((-.5, 0., .5), repeat=4)]
    return lim, poses + grid


def main():
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=False)
    r6 = read6_logical()
    lim, env = envelope()
    rep = dict(schema='capture_lidar_measured_v2', execution_allowed=False, measurement=V1.MEAS, margin_m=V1.MARGIN,
               pass_rule_m=PASS_M, B=B, envelope_limits=lim, read6=r6, cases={})
    with ProcessPoolExecutor(6) as ex:
        for mm in CASES_MM:
            name = f'lidar_{int(mm)}mm'
            urdf = out / f'robot_{name}.urdf'
            geo = V1.make_urdf(urdf, mm / 1000)
            res = {}
            for part, poses in (('B_envelope', env), ('read6_actual', r6['logical']),
                                ('j1_sweep_at_B', V1.sweep_j1(B[1:], B[0] + J1_HALF))):
                rows = list(ex.map(V1.lidar_gap, [(urdf, q) for q in poses], chunksize=8))
                w = min(rows, key=lambda r: r['lidar_min_m'])
                res[part] = dict(n=len(rows), min_m=w['lidar_min_m'], at=w['q'], pair=w['pair'],
                                 below_10mm=sum(r['lidar_min_m'] < PASS_M for r in rows))
                if part == 'B_envelope':
                    by = {}
                    for r in rows:
                        k = round(math.degrees(r['q'][0] - B[0]))
                        by[k] = min(by.get(k, 9), r['lidar_min_m'])
                    res[part]['worst_by_dj1_deg'] = {str(k): by[k] for k in sorted(by)}
                if part == 'read6_actual':
                    res[part]['rows'] = rows
            res['pass'] = res['B_envelope']['min_m'] >= PASS_M
            rep['cases'][name] = dict(dist_mm=mm, geometry=geo, urdf_sha256=hashlib.sha256(urdf.read_bytes()).hexdigest(), **res)
            print(name, json.dumps({k: (v['min_m'], v['pair'], v['below_10mm']) for k, v in res.items() if isinstance(v, dict)}), 'pass', res['pass'])
    rep['all_pass'] = all(c['pass'] for c in rep['cases'].values())
    rep['limitations'] = ['lidar centre assumed on the URDF x line through joint1 (user eyeball, centre to centre); housing as square of the larger side +3 mm',
                          'lidar pairs only (base_scan vs arm links); folded self-contact not evaluated here',
                          'read6 is a past observation (2026-12-03 boot), not a fresh current state',
                          'envelope = edges at 1 deg + 3^4 interior grid, not a continuous proof']
    (out / 'report.json').write_text(json.dumps(rep, indent=1))


if __name__ == '__main__':
    main()
