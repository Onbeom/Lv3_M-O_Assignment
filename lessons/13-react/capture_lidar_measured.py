"""L3-14 C2 b): arm-vs-lidar FCL with the user-measured lidar housing (model only, no device).

User measurement 2026-12-04 (mm): housing 37.5 x 38.5, height 41; lidar centre to joint1 (motor 1) centre ~83
(nominal URDF has 68). Cable bundle: user says very thin, ignore. The lidar collision box is replaced by
max(37.5, 38.5) square + MARGIN on every side, height 41 + MARGIN top/bottom, bottom kept at the URDF box bottom,
centre placed DIST from the joint1 axis along -x->+x (same line as the URDF). Sensitivity: DIST - 5 mm.
Writes a modified URDF copy under artifacts/capture_pose_v2/ and a JSON report. Only base_scan~arm pairs count.
Run: python3 capture_lidar_measured.py <new out_dir>
"""
import hashlib, json, math, re, subprocess, sys, tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import capture_limits as CL
from camera_surface_audit import export_geometry
from capture_limits_fcl import ARM, URDF, REPO, BIN

MEAS = dict(housing_mm=[37.5, 38.5], height_mm=41., dist_j1_mm=83., source='user ruler 2026-12-04')
MARGIN = .003
J1_X = -.092          # joint1 axis x in base_footprint (URDF link1 origin)
B = [1.333, -0.27303, 1.10982, -0.80752]
READ6_LOGICAL = [0.0076, -2.1045, 1.658, 0.681]   # ticks [2546,692,3536,2510] - saved offsets (approx, folded)


def make_urdf(out, dist):
    s = URDF.read_text()
    side = max(MEAS['housing_mm']) / 1000 + 2 * MARGIN
    h = MEAS['height_mm'] / 1000 + 2 * MARGIN
    m = re.search(r'(<joint name="scan_joint" type="fixed">.*?<origin rpy="0 0 0" xyz=")([^"]+)(")', s, re.S)
    x0, y0, z0 = (float(v) for v in m.group(2).split())
    base_x = J1_X  # base_link and base_footprint share x/y in this URDF
    new_x = base_x + dist
    s = s[:m.start(2)] + f'{new_x:.4f} {y0} {z0}' + s[m.end(2):]
    blk = re.search(r'(<link name="base_scan">.*?<collision>\s*<origin rpy="0 0 0" xyz=")([^"]+)("/>\s*<geometry>\s*<box size=")([^"]+)(")', s, re.S)
    old = [float(v) for v in blk.group(4).split()]
    bottom = -old[2] / 2                            # keep housing bottom at the URDF box bottom
    zc = bottom - MARGIN + h / 2
    s = s[:blk.start(2)] + f'0 0 {zc:.4f}' + s[blk.end(2):blk.start(4)] + f'{side:.4f} {side:.4f} {h:.4f}' + s[blk.end(4):]
    out.write_text(s)
    return dict(scan_joint_x=new_x, box=[side, side, h], box_center_z_rel=zc, urdf_x_was=x0)


def lidar_gap(args):
    urdf, q = args
    data, _ = export_geometry(str(urdf), str(REPO), q, .01)
    with tempfile.TemporaryDirectory(prefix='p3-lid-') as t:
        p = Path(t) / 'g.txt'; p.write_text(data)
        r = subprocess.run([str(BIN), str(p)], text=True, capture_output=True, timeout=60, check=True)
    best = None
    for x in json.loads(r.stdout)['pairs']:
        a, b = x['a'][0], x['b'][0]
        if 'base_scan' in (a, b) and (a in ARM or b in ARM or 'link1' in (a, b)):
            if best is None or x['min_distance_m'] < best[0]:
                best = (x['min_distance_m'], f'{a}~{b}')
    return dict(q=[round(v, 5) for v in q], lidar_min_m=round(best[0], 5), pair=best[1])


def sweep_j1(rest, j1_to, step_deg=1.):
    n = max(1, math.ceil(abs(math.degrees(j1_to)) / step_deg))
    return [[j1_to * k / n, *rest] for k in range(n + 1)]


def main():
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=False)
    lim = [(B[0] - math.radians(15), B[0] + math.radians(15))] + [(v - math.radians(5), v + math.radians(5)) for v in B[1:]]
    envelope = [B] + CL.edge_samples(lim, step_deg=1.)
    rep = dict(schema='capture_lidar_measured_v1', execution_allowed=False, measurement=MEAS, margin_m=MARGIN, cases={})
    with ProcessPoolExecutor(6) as ex:
        for name, dist in (('measured_83', MEAS['dist_j1_mm'] / 1000), ('closer_78', MEAS['dist_j1_mm'] / 1000 - .005), ('urdf_68', None)):
            if dist is None:
                urdf, geo = URDF, dict(note='original nominal URDF box')
            else:
                urdf = out / f'robot_lidar_{name}.urdf'; geo = make_urdf(urdf, dist)
            res = {}
            for part, poses in (('B_envelope', envelope), ('j1_sweep_folded_read6', sweep_j1(READ6_LOGICAL[1:], B[0] + math.radians(15))),
                                ('j1_sweep_at_B', sweep_j1(B[1:], B[0] + math.radians(15)))):
                rows = list(ex.map(lidar_gap, [(urdf, q) for q in poses], chunksize=8))
                w = min(rows, key=lambda r: r['lidar_min_m'])
                res[part] = dict(n=len(rows), min_m=w['lidar_min_m'], at=w['q'], pair=w['pair'],
                                 below_10mm=sum(r['lidar_min_m'] < .010 for r in rows))
            rep['cases'][name] = dict(geometry=geo, urdf_sha256=hashlib.sha256(Path(urdf).read_bytes()).hexdigest(), **res)
            print(name, json.dumps({k: (v['min_m'], v['pair'], v['below_10mm']) for k, v in res.items()}))
    rep['limitations'] = ['lidar centre assumed on the URDF x line through joint1; housing orientation unknown -> square of the larger side',
                          'read6 logical approximated from saved ticks; folded arm self-contact pairs are ignored here (lidar pairs only)',
                          'j1 sweeps are straight joint1 rotations at fixed j2..j4 (the real C5 path unfolds first)']
    (out / 'report.json').write_text(json.dumps(rep, indent=1))


if __name__ == '__main__':
    main()
