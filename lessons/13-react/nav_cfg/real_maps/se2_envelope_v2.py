#!/usr/bin/env python3
"""L3-31 K3 (ii-0): carry envelope E1v2 for drive_v2. Pure calculation, no ROS/device, operational=False.

E1v2 = hull(E0 Nav2 footprint + nominal URDF collision geometry (export_geometry, same as se2_envelope E1)
            + carried-item geometry) over every sample, + PAD (.01, same as E1). Never replaced by E0, pad never removed.
Samples: drive_v2 centre j2..j4 with every hold-box corner (+-HOLD_TOL_RAD) and the centre, times joint1 over the WHOLE
look range centre +/- (LOOK_THETA + HOLD_TOL) at <= .01 rad steps (Lv3 K3: whole sweep, not only the ends).
Items: f4_lidar_occlusion.ITEMS (coke250, pokeball_soda220 circumscribed, chocoemong 50/37 across the fingers) x
standing/lying x grip depth 0 / -.02 m toward the palm (deeper hits link5 = impossible grasp, f4_item_clearance).
se2_envelope.py, envelopes.json (v1) and fixture/dpolicy stay unchanged. Both E0 and E1v2 are nominal until the D4
front-end measurement. Run: python3 se2_envelope_v2.py OUT_DIR   (OUT_DIR must be new; prereg.json written first)
"""
import hashlib, json, math, sys, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
LESSON = HERE.parents[1]
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(LESSON))
import se2_envelope as V1

PAD = V1.PAD
J1_STEP_MAX = .01
DEPTHS = (0., -.02)


def samples():
    import drive_pose_contract_v2 as D2
    c = list(D2.CENTER_LOGICAL); th = D2.LOOK_THETA_RAD + D2.HOLD_TOL_RAD; t = D2.HOLD_TOL_RAD
    n = math.ceil(2 * th / J1_STEP_MAX)
    j1s = [c[0] - th + 2 * th * i / n for i in range(n + 1)]
    rest = [c[1:]] + [[c[1] + a * t, c[2] + b * t, c[3] + d * t] for a in (-1, 1) for b in (-1, 1) for d in (-1, 1)]
    return [[j1] + list(r) for j1 in j1s for r in rest]


def _job(q):
    import f4_lidar_occlusion as F
    from camera_surface_audit import export_geometry
    from capture_limits_fcl import URDF, REPO
    from nominal_urdf_fk import Tree
    text, _ = export_geometry(str(URDF), str(REPO), q, .01)
    xy, _ = V1.parse_geometry_xy(text)
    pos = dict(zip(('joint1', 'joint2', 'joint3', 'joint4'), q)); pos.update(gripper_left_joint=.01, gripper_right_joint=.01)
    ee = Tree(str(URDF)).transform('end_effector_link', pos, root='base_footprint')
    arm = V1.convex_hull(xy.tolist())
    items = []
    for it in F.ITEMS:
        for gr in F.GRASPS:
            for dx in DEPTHS:
                t = ee.copy(); t[:3, 3] = ee[:3, 3] + ee[:3, 0] * dx
                items += F.item_tris(F.ITEMS[it], gr, t).reshape(-1, 3)[:, :2].tolist()
    return dict(arm=arm, item=V1.convex_hull(items), ee_xy=[float(ee[0, 3]), float(ee[1, 3])])


def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def main(out):
    out = Path(out)
    if out.exists(): raise SystemExit('output folder exists')
    out.mkdir(parents=True)
    import drive_pose_contract_v2 as D2
    import f4_lidar_occlusion as F
    from capture_limits_fcl import URDF
    qs = samples()
    (out / 'prereg.json').write_text(json.dumps(dict(
        schema='se2_envelope_v2_prereg', contract_id=D2.CONTRACT_ID, contract_sha=D2.contract_sha(), n_samples=len(qs),
        j1_step_max=J1_STEP_MAX, j1_range=[min(q[0] for q in qs), max(q[0] for q in qs)], hold_tol=D2.HOLD_TOL_RAD, pad_m=PAD,
        items=F.ITEMS, grasps=F.GRASPS, depths_m=DEPTHS, e0=V1.NAV2_FOOTPRINT, script_sha256=sha(__file__),
        v1_envelope_script_sha256=sha(V1.__file__), f4_sha256=sha(F.__file__), urdf_sha256=sha(URDF)), indent=1))
    t0 = time.time()
    with ProcessPoolExecutor(16) as ex:
        rows = list(ex.map(_job, qs, chunksize=16))
    e0 = [list(map(float, p)) for p in V1.NAV2_FOOTPRINT]
    arm = [p for r in rows for p in r['arm']]; item = [p for r in rows for p in r['item']]
    e1v2 = V1.offset_polygon(V1.convex_hull(e0 + arm + item), PAD)
    e1v2_noitem = V1.offset_polygon(V1.convex_hull(e0 + arm), PAD)
    v1 = json.loads((LESSON.parents[1] / 'artifacts/p3_se2_fixture_v2/envelopes.json').read_text())
    ext = lambda P: dict(x=[min(p[0] for p in P), max(p[0] for p in P)], y=[min(p[1] for p in P), max(p[1] for p in P)])
    env = dict(schema='p3_se2_envelope_v2', contract_id=D2.CONTRACT_ID, contract_sha=D2.contract_sha(), n_poses=len(qs), pad_m=PAD,
               E0=dict(poly=e0, disk_radius_m=V1.max_radius(e0), label='Nav2 footprint (not measured)'),
               E1v2=dict(poly=e1v2, disk_radius_m=V1.max_radius(e1v2), extent=ext(e1v2),
                         label='E0 + nominal URDF geometry + carried items over drive_v2 (hold corners, whole look sweep) + pad'),
               E1v2_arm_only=dict(poly=e1v2_noitem, disk_radius_m=V1.max_radius(e1v2_noitem), label='reference: without items'),
               arm_extent=ext(arm), item_extent=ext(item),
               v1_E1_reference=dict(disk_radius_m=v1['E1']['disk_radius_m'], extent=ext(v1['E1']['poly'])),
               operational=False, real_envelope_verified=False, elapsed_s=round(time.time() - t0, 1),
               limitations=['nominal URDF geometry; robot front (D4) and Nav2 footprint E0 unmeasured',
                            'items rigid, centred on the end effector (depth 0 / -.02); deformation, slip and cables not modelled',
                            'base geometry (base_link, wheels) included as in v1 E1'])
    (out / 'envelopes_v2.json').write_text(json.dumps(env, indent=1))
    print(json.dumps({k: env[k] for k in ('n_poses', 'arm_extent', 'item_extent', 'v1_E1_reference')}, indent=1),
          'E1v2', round(env['E1v2']['disk_radius_m'], 4), env['E1v2']['extent'], 'E0', round(env['E0']['disk_radius_m'], 4))


if __name__ == '__main__':
    main(sys.argv[1])
