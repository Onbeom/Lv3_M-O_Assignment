"""One-lap orbit simulation with the real R6 FK rig and a fixed capture pose (model only, no ROS/device).

R6Rig is built from the existing v4 test profile, then its capture pose / joint limits / swept radius are replaced
by the candidate under test (simulation override, NOT a certified profile). The base follows the controller's
(vx, wz) exactly; the target is the optical-axis hit point at height h_t. Returns the stop reason, progress,
joint1 span and the worst vertical gaze angle, so a pose that cannot finish a lap is caught before any profile,
envelope or release work (0-BG: read3 stopped after 1.2 s with gaze_joint_limit).
"""
import math
import numpy as np
from orbit_capture_model import Orbit, Snapshot, wrap
from orbit_r6_rig import R6Rig
from arm_frames import motor
import test_orbit_capture_v4 as V

OFF = V.OFF


def make_rig(pose, j1_range, swept_radius):
    rig = R6Rig(V.RT.URDF, V.v4_profile())
    rig.present_drift = None
    rig.capture_contract.pose = list(pose)
    rig.limits = [(-math.pi + .05, math.pi - .05)] * 4
    rig.limits[0] = (j1_range[0] + OFF[0], j1_range[1] + OFF[0])
    rig.body_radius = float(swept_radius)
    return rig


def run_lap(pose, j1_range, swept_radius, direction, h_t=.06, dt=.1, max_s=900.):
    rig = make_rig(pose, j1_range, swept_radius)
    q = tuple(motor(list(pose), OFF))
    eye, r, _, _ = rig.pose((0., 0., 0.), q)
    f = r[:, 2]
    t = (h_t - eye[2]) / f[2]
    tgt = eye + t * f
    base = (0., 0., 0.)
    o = Orbit(rig, direction=direction, calibration_verified=True)
    j1 = [q[0]]
    vert = 0.
    res = None
    for i in range(int(max_s / dt)):
        eye, r, _, _ = rig.pose(base, q)
        pt = (tgt - eye) @ r
        vert = max(vert, abs(math.atan2(pt[1], pt[2])))
        ages = dict.fromkeys(['target', 'depth', 'tf', 'odom', 'scan'], 0)
        res = o.update(Snapshot(i * dt, base, q, eye, r, pt, 'x', ages, np.empty((0, 2))))
        if res['state'] == 'stop':
            break
        x, y, yaw = base
        v, w = res['vx'], res['wz']
        if abs(w) > 1e-9:
            base = (x + v / w * (math.sin(yaw + w * dt) - math.sin(yaw)), y - v / w * (math.cos(yaw + w * dt) - math.cos(yaw)), wrap(yaw + w * dt))
        else:
            base = (x + v * dt * math.cos(yaw), y + v * dt * math.sin(yaw), yaw)
        q = tuple(res['joints'])
        j1.append(q[0])
    return dict(reason=res['reason'], seconds=round(i * dt, 1), progress_deg=round(math.degrees(o.progress), 1),
                target_radius_m=round(float(np.linalg.norm(tgt[:2])), 3), initial_depth_m=round(float(t), 3),
                j1_logical_span=[round(min(j1) - OFF[0], 3), round(max(j1) - OFF[0], 3)],
                j1_steady_logical=round(float(np.median(j1[len(j1) // 2:])) - OFF[0], 4),
                max_vertical_gaze_rad=round(vert, 3))
