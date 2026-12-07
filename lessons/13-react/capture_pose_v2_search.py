"""Orbit capture pose v2 search: side-looking joint1, target-centred view. Model/file only (no ROS, no device).

Why: read3 (hand-set driving view, 0-BG) looks forward-down at ~0.19 m and the orbit controller needs joint1 to
turn ~90 deg toward the target while the base drives tangentially. This designs the capture pose from kinematics,
view and collision, not from read3.

For joint1 = side * 90 deg and a grid over joint2..4 (original OM-X limits shrunk by M), a pose is kept when:
  * the optical axis hits the target centre height H_T at base radius R_T inside [R_MIN, R_MAX]
  * R_T >= arm swept radius (joint1 side*90 +/- J1_HALF) + body clearance + scan padding + object radius
  * optical depth to the target in [DEPTH_MIN, DEPTH_MAX] (D435 usable range with margin)
  * standing (0..0.17 m) and lying products at R_T +/- 0.07 m all project inside the colour image with margin
  * camera and wrist above FLOOR_MIN, expected static current <= CURRENT_LIMIT_MA (capture_move_plan.gravity)
Then the best candidates get the nominal FCL arm-vs-robot check (capture_limits_fcl.check, >= 10 mm).
Writes JSON with execution_allowed=false. Nominal URDF only: cables, tolerances and the real camera TF are not
certified; the final pose still needs the profile measurement step (make_capture_profile) on the real robot.
Run: python3 capture_pose_v2_search.py <new out.json> [--steps 25] [--fcl 40] [--workers 6]
"""
import argparse, hashlib, json, math, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np
from nominal_urdf_fk import Tree
import capture_limits as CL

HERE = Path(__file__).resolve().parent
URDF = HERE.parents[1] / 'artifacts/r6_nominal_v1/robot.urdf'
CAM = 'camera_color_optical_frame'
K = np.array([[605.850769, 0, 324.365814], [0, 605.679871, 245.139175], [0, 0, 1.]])
W, H, PIX_MARGIN = 640, 480, 40
H_T = .06                       # target centre height (standing products 118~170 mm tall, lying ~50 mm)
R_MIN, R_MAX = .35, .70
DEPTH_MIN, DEPTH_MAX = .25, .55
J1_HALF = math.radians(15)      # joint1 correction range around side*90 deg used for the swept radius
BODY_CLEAR, SCAN_PAD, OBJ_R = .03, .052, .035   # Orbit body clearance, R6Rig.swept_clear padding at .04 m/s, product
FLOOR_MIN = .10
CURRENT_LIMIT_MA = 540.
ARM_FRAMES = ('link3', 'link4', 'link5', 'wrist_bracket', 'camera_link', CAM, 'gripper_left_link', 'gripper_right_link')
MESH_PAD = .05                  # frame origins -> outer surface allowance for the swept radius estimate
_T = None


def tree():
    global _T
    if _T is None:
        _T = Tree(str(URDF))
    return _T


def fk(q, frame):
    pos = dict(zip(('joint1', 'joint2', 'joint3', 'joint4'), q))
    pos.update(gripper_left_joint=.01, gripper_right_joint=.01)
    return tree().transform(frame, pos, root='base_footprint')


def swept_radius(q, side):
    r = 0.
    for j1 in np.linspace(side * math.pi / 2 - J1_HALF, side * math.pi / 2 + J1_HALF, 7):
        qq = [float(j1)] + list(q[1:])
        for f in ARM_FRAMES:
            r = max(r, float(np.linalg.norm(fk(qq, f)[:2, 3])))
    return r + MESH_PAD


def view_points(target_xy, radial):
    """Standing product (0..0.17 m) and lying product (+/-0.07 m along the radius, 0..0.05 m) around the target."""
    t = np.array([*target_xy, 0.])
    tang = np.array([-radial[1], radial[0], 0.])
    pts = [t + d * tang + np.array([0, 0, z]) for d in (-.035, .035) for z in (0., .17)]
    pts += [t + a * np.array([*radial, 0.]) + np.array([0, 0, z]) for a in (-.07, .07) for z in (0., .05)]
    return np.array(pts)


def evaluate(q, side):
    T = fk(q, CAM)
    p, f = T[:3, 3], T[:3, 2]
    if f[2] >= -.05 or p[2] < FLOOR_MIN:
        return None
    t = (H_T - p[2]) / f[2]
    if not DEPTH_MIN <= t <= DEPTH_MAX:
        return None
    hit = p + t * f
    R = float(np.linalg.norm(hit[:2]))
    if not R_MIN <= R <= R_MAX:
        return None
    radial = hit[:2] / R
    local = (T[:3, :3].T @ (view_points(hit[:2], radial) - p).T).T
    if np.any(local[:, 2] <= .1):
        return None
    pix = (K @ local.T).T
    pix = pix[:, :2] / pix[:, 2:]
    if not (np.all(pix[:, 0] >= PIX_MARGIN) and np.all(pix[:, 0] <= W - PIX_MARGIN)
            and np.all(pix[:, 1] >= PIX_MARGIN) and np.all(pix[:, 1] <= H - PIX_MARGIN)):
        return None
    wrist_z = min(float(fk(q, fr)[2, 3]) for fr in ('link5', 'camera_link', 'gripper_left_link', 'gripper_right_link'))
    if wrist_z < FLOOR_MIN:
        return None
    sr = swept_radius(q, side)
    need = sr + BODY_CLEAR + SCAN_PAD + OBJ_R
    if R < need:
        return None
    from capture_move_plan import gravity
    _, cur = gravity(q)
    imax = max(cur.values())
    if imax > CURRENT_LIMIT_MA:
        return None
    # bearing of the hit point vs the arm direction: Orbit corrects this with joint1 (should be small)
    bearing = math.degrees(math.atan2(hit[1], hit[0]))
    return dict(q=[round(v, 5) for v in q], side=side, camera_xyz=[round(v, 3) for v in p], camera_pitch_down_deg=round(math.degrees(math.asin(-f[2])), 1),
                target_radius_m=round(R, 3), target_bearing_deg=round(bearing, 1), depth_m=round(float(t), 3),
                swept_radius_m=round(sr, 3), radius_margin_m=round(R - need, 3), wrist_min_z_m=round(wrist_z, 3),
                expected_current_ma={j: round(v) for j, v in cur.items()}, max_current_ma=round(imax),
                pix_span=[round(float(pix[:, 0].min())), round(float(pix[:, 0].max())), round(float(pix[:, 1].min())), round(float(pix[:, 1].max()))])


def _grid_job(args):
    side, j2 = args
    lo = [a + CL.M for a, _ in CL.LIM_OMX]
    hi = [b - CL.M for _, b in CL.LIM_OMX]
    out = []
    for j3 in np.linspace(lo[2], hi[2], STEPS):
        for j4 in np.linspace(lo[3], hi[3], STEPS):
            r = evaluate([side * math.pi / 2, float(j2), float(j3), float(j4)], side)
            if r:
                out.append(r)
    return out


STEPS = 25


def score(r):
    # prefer: low holding current, comfortable radius margin, mid depth, camera not too steep
    return r['max_current_ma'] / 540 + abs(r['depth_m'] - .35) * 2 - min(r['radius_margin_m'], .1) * 3


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def main():
    global STEPS
    ap = argparse.ArgumentParser()
    ap.add_argument('out'); ap.add_argument('--steps', type=int, default=25); ap.add_argument('--fcl', type=int, default=40)
    ap.add_argument('--workers', type=int, default=6)
    a = ap.parse_args()
    out = Path(a.out)
    if out.exists():
        raise SystemExit(f'{out} exists')
    STEPS = a.steps
    t0 = time.time()
    lo2, hi2 = CL.LIM_OMX[1][0] + CL.M, CL.LIM_OMX[1][1] - CL.M
    jobs = [(s, float(j2)) for s in (1, -1) for j2 in np.linspace(lo2, hi2, STEPS)]
    with ProcessPoolExecutor(a.workers) as ex:
        cands = [r for part in ex.map(_grid_job, jobs) for r in part]
    cands.sort(key=score)
    from capture_limits_fcl import check
    top = {1: [c for c in cands if c['side'] == 1][:a.fcl], -1: [c for c in cands if c['side'] == -1][:a.fcl]}
    checked = {}
    with ProcessPoolExecutor(a.workers) as ex:
        for side, rows in top.items():
            res = list(ex.map(check, [r['q'] for r in rows]))
            for r, f in zip(rows, res):
                r['fcl'] = dict(min_distance_m=f['min_distance_m'], worst_pair=f['worst_pair'], contacts=f['contacts'])
            checked[side] = [r for r in rows if not r['fcl']['contacts'] and r['fcl']['min_distance_m'] >= CL.MIN_CLEAR_M]
    doc = dict(schema='capture_pose_v2_search_v1', execution_allowed=False, physical_pose_certified=False,
               grid_steps=STEPS, n_candidates=len(cands), elapsed_s=round(time.time() - t0, 1),
               constraints=dict(h_t=H_T, r_range=[R_MIN, R_MAX], depth=[DEPTH_MIN, DEPTH_MAX], j1_half_deg=15, body_clear=BODY_CLEAR,
                                scan_pad=SCAN_PAD, obj_r=OBJ_R, floor_min=FLOOR_MIN, current_limit_ma=CURRENT_LIMIT_MA,
                                pix_margin=PIX_MARGIN, mesh_pad=MESH_PAD, min_clear_m=CL.MIN_CLEAR_M),
               best={str(s): (v[0] if v else None) for s, v in checked.items()},
               fcl_passed={str(s): v for s, v in checked.items()},
               fcl_failed={str(s): [r for r in top[s] if r not in checked[s]][:10] for s in top},
               urdf_sha256=sha(URDF), source_sha256=sha(__file__),
               limitations=['nominal URDF; real camera TF, cables, payload and tolerances not certified',
                            'swept radius = arm frame origins + 5 cm allowance over joint1 side*90+/-15 deg, not a mesh hull',
                            'current = static gravity estimate (capture_move_plan.gravity), not measured'])
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(doc, indent=1))
    print(json.dumps(dict(n=len(cands), elapsed=doc['elapsed_s'], best=doc['best'], n_pass={s: len(v) for s, v in checked.items()}), indent=1))


if __name__ == '__main__':
    main()
