"""L3-24 C4 nominal study for drive_read3_v1 (model only, no ROS/device).

(a) FCL with the user-measured lidar housing at 75/83/91 mm (centre to joint1): all non-adjacent arm pairs
    (capture_limits_fcl.relevant) and the lidar pair separately, over STUDY_LIMITS = centre +/- 10 deg (edges at
    1 deg + 3^4 interior grid + centre) and over the hold box (centre +/- .03 rad corners + centre).
    Values below 10 mm are reported as they are; the contract is not narrowed.
(b) Nominal floor view of camera_color_optical_frame (nominal URDF, nominal K from camera_pose_search) at the
    centre and at the 16 hold-box corners: image border (40 px inset) rays intersected with the floor.
Run: python3 drive_pose_study.py ../../artifacts/drive_pose_v1
"""
import hashlib, itertools, json, math, subprocess, sys, tempfile, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np
import drive_pose_contract as D
import capture_limits as CL                     # edge_samples() reused as a calculation only
import capture_lidar_measured as LM             # make_urdf() reused (housing model)
from capture_limits_fcl import URDF, REPO, BIN, ARM, relevant
from camera_surface_audit import export_geometry
from camera_pose_search import K
from nominal_urdf_fk import Tree, floor_intersection

CASES_MM = (75., 83., 91.)
PASS_M = .010
BASE_FRONT_X = .069        # nominal base collision box front (camera_view_coverage note), not a measured footprint
INSET = 40


def gaps(args):
    urdf, q = args
    data, _ = export_geometry(str(urdf), str(REPO), q, .01)
    with tempfile.TemporaryDirectory(prefix='p3-drv-') as t:
        p = Path(t) / 'g.txt'; p.write_text(data)
        r = subprocess.run([str(BIN), str(p)], text=True, capture_output=True, timeout=60, check=True)
    rel, lid = [], []
    for x in json.loads(r.stdout)['pairs']:
        a, b, d = x['a'][0], x['b'][0], x['min_distance_m']
        if relevant(a, b):
            rel.append((d, f'{a}~{b}'))
        if 'base_scan' in (a, b) and (a in ARM or b in ARM or 'link1' in (a, b)):
            lid.append((d, f'{a}~{b}'))
    w, wl = min(rel), min(lid)
    return dict(q=[round(v, 5) for v in q], min_m=round(w[0], 5), pair=w[1], contacts=sorted({p for d, p in rel if d <= 0}),
                lidar_min_m=round(wl[0], 5), lidar_pair=wl[1])


def study_poses():
    lim = list(D.STUDY_LIMITS)
    grid = [[(a + b) / 2 + (b - a) / 2 * s for (a, b), s in zip(lim, ss)] for ss in itertools.product((-.5, 0., .5), repeat=4)]
    return [list(D.CENTER_LOGICAL)] + CL.edge_samples(lim, step_deg=1.) + grid


def hold_poses():
    c, t = D.CENTER_LOGICAL, D.HOLD_TOL_RAD
    return [list(c)] + [[v + t * s for v, s in zip(c, ss)] for ss in itertools.product((-1, 1), repeat=4)]


def summary(rows):
    w = min(rows, key=lambda r: r['min_m']); wl = min(rows, key=lambda r: r['lidar_min_m'])
    return dict(n=len(rows), min_m=w['min_m'], pair=w['pair'], at=w['q'], contacts=sum(bool(r['contacts']) for r in rows),
                below_10mm=sum(r['min_m'] < PASS_M for r in rows), lidar_min_m=wl['lidar_min_m'], lidar_pair=wl['lidar_pair'],
                lidar_at=wl['q'], lidar_below_10mm=sum(r['lidar_min_m'] < PASS_M for r in rows))


def floor_view(tree, q):
    pos = dict(zip(('joint1', 'joint2', 'joint3', 'joint4'), q))
    t = tree.transform('camera_color_optical_frame', pos, root='base_footprint')
    W, H = 640, 480
    border = ([(u, H - INSET) for u in range(INSET, W - INSET + 1, 40)] + [(W - INSET, v) for v in range(H - INSET, INSET - 1, -40)]
              + [(u, INSET) for u in range(W - INSET, INSET - 1, -40)] + [(INSET, v) for v in range(INSET, H - INSET + 1, 40)])
    hits = [floor_intersection(t, p, K) for p in border]
    bottom = [floor_intersection(t, (u, H - INSET), K) for u in (INSET, W // 2, W - INSET)]
    top_mid = floor_intersection(t, (W // 2, INSET), K)
    centre = floor_intersection(t, (W // 2, H // 2), K)
    pts = [h for h in hits if h is not None]
    return dict(logical=[round(v, 5) for v in q], camera_xyz=[round(v, 4) for v in t[:3, 3]],
                optical_axis=[round(v, 4) for v in t[:3, 2]],
                nearest_floor_x_bottom_centre_m=None if bottom[1] is None else round(bottom[1][0], 4),
                bottom_row_y_span_m=None if None in bottom else [round(bottom[0][1], 4), round(bottom[2][1], 4)],
                image_centre_floor_xy_m=None if centre is None else [round(centre[0], 4), round(centre[1], 4)],
                top_centre_hits_floor=top_mid is not None,
                top_centre_floor_x_m=None if top_mid is None else round(top_mid[0], 4),
                blind_gap_from_base_front_m=None if bottom[1] is None else round(bottom[1][0] - BASE_FRONT_X, 4),
                border_floor_polygon_xy=[[round(h[0], 4), round(h[1], 4)] for h in pts], border_rays_above_horizon=len(hits) - len(pts))


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def main():
    out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
    for name in ('fcl_lidar.json', 'floor_view.json'):
        if (out / name).exists():
            raise SystemExit(f'{name} exists; use a new folder')
    t0 = time.time()
    env, hold = study_poses(), hold_poses()
    rep = dict(schema='drive_pose_study_v1', contract_id=D.CONTRACT_ID, contract_sha256=D.contract_sha(), execution_allowed=False,
               physical_pose_certified=False, center_logical=list(D.CENTER_LOGICAL), hold_tol_rad=D.HOLD_TOL_RAD,
               study_limits=[list(x) for x in D.STUDY_LIMITS], pass_rule_m=PASS_M, lidar_measurement=LM.MEAS, lidar_margin_m=LM.MARGIN,
               sampling='study: centre + 32 edges at <=1 deg + 3^4 grid; hold: centre + 16 corners', cases={})
    with ProcessPoolExecutor(6) as ex:
        for mm in CASES_MM:
            name = f'lidar_{int(mm)}mm'
            urdf = out / f'robot_{name}.urdf'
            geo = LM.make_urdf(urdf, mm / 1000)
            res = {}
            for part, poses in (('hold_box', hold), ('study_range', env)):
                res[part] = summary(list(ex.map(gaps, [(urdf, q) for q in poses], chunksize=8)))
            rep['cases'][name] = dict(dist_mm=mm, geometry=geo, urdf_sha256=sha(urdf), **res)
            print(name, {k: (v['min_m'], v['pair'], v['lidar_min_m'], v['lidar_pair']) for k, v in res.items()}, flush=True)
    rep['hold_box_all_ge_10mm'] = all(c['hold_box']['min_m'] >= PASS_M and c['hold_box']['contacts'] == 0 for c in rep['cases'].values())
    rep['study_range_all_ge_10mm'] = all(c['study_range']['min_m'] >= PASS_M and c['study_range']['contacts'] == 0 for c in rep['cases'].values())
    rep['elapsed_s'] = round(time.time() - t0, 1)
    rep['sources'] = dict(urdf_sha256=sha(URDF), fcl_binary_sha256=sha(BIN), study_sha256=sha(__file__), contract_module_sha256=sha(D.__file__))
    rep['limitations'] = ['nominal URDF meshes; cables, real tolerances, payload and sag not modelled',
                          'lidar centre on the URDF x line (user eyeball centre to centre, 75/83/91 mm); housing square of larger side + 3 mm',
                          'gripper fixed 0.01 m; study range sampled on edges/grid, not a continuous proof',
                          'moving the arm into the drive pose (path) is not checked here']
    (out / 'fcl_lidar.json').write_text(json.dumps(rep, indent=1))
    tree = Tree(str(URDF))
    fv = dict(schema='drive_pose_floor_view_v1', contract_id=D.CONTRACT_ID, contract_sha256=D.contract_sha(), urdf_sha256=sha(URDF),
              K=K.tolist(), inset_px=INSET, base_front_x_nominal_m=BASE_FRONT_X, centre=floor_view(tree, list(D.CENTER_LOGICAL)),
              hold_corners=[floor_view(tree, q) for q in hold_poses()[1:]],
              limitations=['nominal URDF camera chain and nominal K; actual D435 extrinsics/intrinsics unverified',
                           'flat floor z=0, no occlusion by robot body or objects',
                           'base_front_x .069 is the nominal collision box, not a measured footprint'])
    xs = [v['nearest_floor_x_bottom_centre_m'] for v in fv['hold_corners'] if v['nearest_floor_x_bottom_centre_m'] is not None]
    fv['hold_corners_nearest_floor_x_range_m'] = [min(xs), max(xs)] if xs else None
    (out / 'floor_view.json').write_text(json.dumps(fv, indent=1))
    print(json.dumps(dict(hold=rep['hold_box_all_ge_10mm'], study=rep['study_range_all_ge_10mm'], centre=fv['centre'], elapsed=rep['elapsed_s']))[:1500])


if __name__ == '__main__':
    main()
