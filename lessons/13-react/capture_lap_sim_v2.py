"""L3-14 C4 / C2 d): one-lap orbit re-simulation for capture pose B-left with odometry drift (model only, no ROS/device).

Differences from capture_lap_sim.py (v1, kept byte-identical for test_capture_lap):
- swept radius = mesh value .2607 m (geometry_B_v1.json), joint limits = LIM_CAPTURE_V2 (j1 B +-15 deg).
- the target is placed at start radius d (target centre to base centre) on the camera's horizontal viewing line,
  exactly as capture_pose_v2_distance_table.py (j2~j4 stay fixed, so the vertical gaze changes with d).
- the start heading is rotated by `heading_deg` (target fixed in the world) -> joint1 must absorb it.
- odometry drift: the TRUE base follows the commanded (v, w); the ODOM estimate integrates
  (v*(1+lin_scale), w*(1+yaw_scale) + yaw_bias). The controller only sees odom: base, camera origin/rotation (TF chain
  odom->base->camera). The depth/ROI point in the camera frame comes from the TRUE geometry, so drift shows up as the
  target moving in the odom frame (target_position_jump) or as a lap that never closes in odom.
Recorded from the TRUE geometry: min/max base-to-target radius vs the R condition, true orbit angle swept, vertical
gaze, image margin of the product view points (standing 17 cm + lying +-7 cm, K nominal), joint1 span.
Not modelled: depth/ROI noise, wheel slip transients, latency, lidar obstacles, real camera TF / cable.
Run: python3 capture_lap_sim_v2.py <new out.json> [--workers N] [--distances ...] [--headings ...]
"""
import argparse, hashlib, json, math, sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np
from orbit_capture_model import Orbit, Snapshot, wrap
from orbit_r6_rig import R6Rig
from arm_frames import motor
import capture_limits_v2 as CL2
import capture_pose_v2_search as S
import test_orbit_capture_v4 as V

OFF = V.OFF
SWEPT = .2607                                   # geometry_B_v1.json swept_radius_mesh_m
R_COND = SWEPT + S.BODY_CLEAR + S.SCAN_PAD + S.OBJ_R   # .3777: target radius must stay above this
DISTANCES = (.43, .468, .57)
HEADINGS_DEG = (-5., 0., 5.)
# (name, lin_scale, yaw_scale, yaw_bias rad/s). Assumed levels, NOT measured on the real TB3 (Lv3: real drift unknown).
DRIFTS = (('none', 0., 0., 0.),
          ('lin+2%', .02, 0., 0.), ('lin-2%', -.02, 0., 0.),
          ('yaw+2%', 0., .02, 0.), ('yaw-2%', 0., -.02, 0.),
          ('bias+.001', 0., 0., .001), ('bias-.001', 0., 0., -.001),
          ('all+', .02, .02, .001), ('all-', -.02, -.02, -.001))


def make_rig():
    rig = R6Rig(V.RT.URDF, V.v4_profile())
    rig.present_drift = None
    rig.capture_contract.pose = list(CL2.B_LEFT_LOGICAL)
    rig.limits = [(lo + o, hi + o) for (lo, hi), o in zip(CL2.LIM_CAPTURE_V2, OFF)]
    rig.body_radius = SWEPT
    return rig


def place_target(rig, d, q):
    """Point on the horizontal viewing line from the eye with |p| = d (base at origin, yaw 0), centre height H_T."""
    eye, r, _, _ = rig.pose((0., 0., 0.), q)
    fh = r[:2, 2] / np.linalg.norm(r[:2, 2])
    b = float(eye[:2] @ fh); c = float(eye[:2] @ eye[:2]) - d * d
    s = -b + math.sqrt(b * b - c)
    xy = eye[:2] + s * fh
    return np.array([*xy, S.H_T])


def step(base, v, w, dt):
    x, y, yaw = base
    if abs(w) > 1e-9:
        return (x + v / w * (math.sin(yaw + w * dt) - math.sin(yaw)), y - v / w * (math.cos(yaw + w * dt) - math.cos(yaw)), wrap(yaw + w * dt))
    return (x + v * dt * math.cos(yaw), y + v * dt * math.sin(yaw), yaw)


def image_margin(eye, r, pts):
    loc = (np.asarray(pts) - eye) @ r
    if np.any(loc[:, 2] <= .05):
        return -1e9
    pix = (S.K @ loc.T).T
    pix = pix[:, :2] / pix[:, 2:]
    return float(min(pix[:, 0].min(), S.W - pix[:, 0].max(), pix[:, 1].min(), S.H - pix[:, 1].max()))


def run_case(d, heading_deg, drift, dt=.1, max_s=300.):
    name, ls, ys, yb = drift
    rig = make_rig()
    q = tuple(motor(list(CL2.B_LEFT_LOGICAL), OFF))
    tgt = place_target(rig, d, q)
    radial0 = tgt[:2] / np.linalg.norm(tgt[:2])
    view = S.view_points(tgt[:2], radial0)
    true = odom = (0., 0., math.radians(heading_deg))
    o = Orbit(rig, direction=CL2.CAPTURE_SIDES_V2['left'], calibration_verified=True)
    j1 = [q[0]]
    vert = 0.; margins = []; radii = []
    a0 = math.atan2(-tgt[1], -tgt[0]); a_prev = a0; true_sweep = 0.
    res = None
    for i in range(int(max_s / dt)):
        eye_t, r_t, _, _ = rig.pose(true, q)            # true camera pose -> what the depth/ROI measures
        pt = (tgt - eye_t) @ r_t
        vert = max(vert, abs(math.atan2(pt[1], pt[2])))
        margins.append(image_margin(eye_t, r_t, view))
        radii.append(float(np.linalg.norm(np.array(true[:2]) - tgt[:2])))
        a = math.atan2(true[1] - tgt[1], true[0] - tgt[0]); true_sweep += wrap(a - a_prev); a_prev = a
        eye_o, r_o, _, _ = rig.pose(odom, q)            # TF chain in the odom frame
        ages = dict.fromkeys(['target', 'depth', 'tf', 'odom', 'scan'], 0)
        res = o.update(Snapshot(i * dt, odom, q, eye_o, r_o, pt, 'x', ages, np.empty((0, 2))))
        if res['state'] == 'stop':
            break
        v, w = res['vx'], res['wz']
        true = step(true, v, w, dt)
        odom = step(odom, v * (1 + ls), w * (1 + ys) + yb, dt)
        q = tuple(res['joints'])
        j1.append(q[0])
    m = np.array(margins)
    lo = CL2.LIM_CAPTURE_V2[0]
    return dict(d=d, heading_deg=heading_deg, drift=name, reason=res['reason'], seconds=round(i * dt, 1),
                odom_progress_deg=round(math.degrees(o.progress), 1), true_sweep_deg=round(math.degrees(true_sweep), 1),
                true_radius_min_m=round(min(radii), 4), true_radius_max_m=round(max(radii), 4),
                r_condition_m=round(R_COND, 4), r_condition_ok=min(radii) >= R_COND,
                odom_end_error_m=round(float(np.linalg.norm(np.array(odom[:2]) - np.array(true[:2]))), 4),
                j1_logical_span=[round(min(j1) - OFF[0], 4), round(max(j1) - OFF[0], 4)],
                j1_inside_window=bool(min(j1) - OFF[0] >= lo[0] - 1e-6 and max(j1) - OFF[0] <= lo[1] + 1e-6),
                max_vertical_gaze_rad=round(vert, 4),
                image_margin_px_min=round(float(m.min()), 1),
                frames_all_view_points_40px_pct=round(100. * float(np.mean(m >= S.PIX_MARGIN)), 1))


def _job(args):
    return run_case(*args)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--workers', type=int, default=8)
    ap.add_argument('--distances', type=float, nargs='+', default=list(DISTANCES))
    ap.add_argument('--headings', type=float, nargs='+', default=list(HEADINGS_DEG))
    a = ap.parse_args()
    out = Path(a.out)
    if out.exists():
        raise SystemExit('output exists; use a new path')
    jobs = [(d, h, dr) for d in a.distances for h in a.headings for dr in DRIFTS]
    with ProcessPoolExecutor(a.workers) as ex:
        rows = list(ex.map(_job, jobs))
    here = Path(__file__).resolve().parent
    src = {f: hashlib.sha256((here / f).read_bytes()).hexdigest() for f in
           ('capture_lap_sim_v2.py', 'orbit_capture_model.py', 'orbit_r6_rig.py', 'capture_limits_v2.py')}
    doc = dict(schema='capture_lap_sim_v2', execution_allowed=False, pose=list(CL2.B_LEFT_LOGICAL),
               swept_radius_m=SWEPT, r_condition_m=round(R_COND, 4), distances=a.distances, headings_deg=a.headings,
               drifts=[dict(name=n, lin_scale=l, yaw_scale=y, yaw_bias_rad_s=b) for n, l, y, b in DRIFTS],
               source_sha256=src, rows=rows,
               limitations=['nominal URDF/K, no depth or ROI noise, no wheel-slip transients or latency, no lidar obstacles',
                            'drift levels are assumptions, not measured on the real robot',
                            'lap_complete is judged in odom; true_sweep_deg is the real angle covered around the target'])
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(doc, indent=1))
    for r in rows:
        print(f"d={r['d']:.3f} h={r['heading_deg']:+.0f} {r['drift']:<10} {r['reason']:<26} t={r['seconds']:6.1f} "
              f"odom={r['odom_progress_deg']:6.1f} true={r['true_sweep_deg']:6.1f} R=[{r['true_radius_min_m']:.3f},{r['true_radius_max_m']:.3f}] "
              f"Rok={r['r_condition_ok']} j1={r['j1_logical_span']} in={r['j1_inside_window']} vert={r['max_vertical_gaze_rad']:.3f} "
              f"img_min={r['image_margin_px_min']} img40%={r['frames_all_view_points_40px_pct']} end_err={r['odom_end_error_m']}")


if __name__ == '__main__':
    sys.exit(main())
