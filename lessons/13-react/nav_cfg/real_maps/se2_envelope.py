#!/usr/bin/env python3
"""L3-26 B: horizontal envelopes (convex polygons in base_footprint) for the SE2 fixture. Pure, no ROS/device.

E0 base  = current Nav2 footprint [-.205,.125]x[-.16,.16] (front .125 > URDF base box .069; neither is measured).
E1 drive = hull(E0 + nominal URDF collision geometry projected to the floor) over drive_read3_v1 STUDY_LIMITS
           samples (drive_pose_study.study_poses, centre +/-10 deg), + PAD.
E2 carry = hull(E1 + payload disk at the end_effector_link xy of every sample), radius .170 + .02.
           HYPOTHETICAL: no carry pose is defined (carry_pose_defined=False); never use operationally.
Run: python3 se2_envelope.py OUT.json   (reads ../../drive_pose_study etc. as calculation only)
"""
import hashlib
import json
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
LESSON = HERE.parents[1]
NAV2_FOOTPRINT = [[-.205, -.16], [.125, -.16], [.125, .16], [-.205, .16]]
URDF_BASE_FRONT_X = .069          # approach_r6.BASE_FRONT_X (URDF base box front)
PAD = .01
PAYLOAD_R = .170 + .02            # Lv3 L3-26 Q3: conservative, largest measured item length + .02
DISK_SIDES = 32


def convex_hull(points):
    pts = sorted({(round(float(x), 9), round(float(y), 9)) for x, y in points})
    if len(pts) <= 2:
        return [list(p) for p in pts]

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return [list(p) for p in lower[:-1] + upper[:-1]]   # counter-clockwise


def offset_polygon(poly, pad, sides=DISK_SIDES):
    """Conservative outward offset: hull of each vertex + circumscribed regular polygon of radius pad."""
    if pad <= 0:
        return [list(map(float, p)) for p in poly]
    r = pad / math.cos(math.pi / sides)
    pts = [(x + r * math.cos(2 * math.pi * k / sides), y + r * math.sin(2 * math.pi * k / sides)) for x, y in poly for k in range(sides)]
    return convex_hull(pts)


def disk(cx, cy, r, sides=DISK_SIDES):
    rr = r / math.cos(math.pi / sides)           # circumscribed: contains the true disk
    return [(cx + rr * math.cos(2 * math.pi * k / sides), cy + rr * math.sin(2 * math.pi * k / sides)) for k in range(sides)]


def parse_geometry_xy(text):
    """Floor projection points of export_geometry() text (already in base_footprint)."""
    lines = text.split('\n')
    n = int(lines[0]); i = 1; pts = []; names = []
    for _ in range(n):
        head = lines[i].split(); body = np.array(lines[i + 1].split(), float); i += 2
        name, kind = head[0], head[2]; names.append(name)
        if kind == 'M':
            v = body.reshape(-1, 3); pts.append(v[:, :2])
        elif kind == 'B':
            sx, sy, sz = map(float, head[3:6]); t = body.reshape(3, 4)
            c = np.array([[a * sx / 2, b * sy / 2, d * sz / 2] for a in (-1, 1) for b in (-1, 1) for d in (-1, 1)])
            pts.append((c @ t[:, :3].T + t[:, 3])[:, :2])
        elif kind == 'C':
            r, length = float(head[3]), float(head[4]); t = body.reshape(3, 4)
            ang = np.linspace(0, 2 * math.pi, 24, endpoint=False); rr = r / math.cos(math.pi / 24)
            c = np.array([[rr * math.cos(a), rr * math.sin(a), z] for a in ang for z in (-length / 2, length / 2)])
            pts.append((c @ t[:, :3].T + t[:, 3])[:, :2])
        else:
            raise ValueError('unsupported geometry kind')
    return np.vstack(pts), names


def _pose_job(q):
    sys.path.insert(0, str(LESSON))
    from camera_surface_audit import export_geometry
    from capture_limits_fcl import URDF, REPO
    from nominal_urdf_fk import Tree
    text, _ = export_geometry(str(URDF), str(REPO), q, .01)
    xy, names = parse_geometry_xy(text)
    hull = convex_hull(xy.tolist())
    eef = Tree(str(URDF)).transform('end_effector_link', dict(zip(('joint1', 'joint2', 'joint3', 'joint4'), q)), root='base_footprint')[:3, 3]
    return dict(q=list(q), hull=hull, eef_xy=[float(eef[0]), float(eef[1])], links=sorted(set(names)))


def max_radius(poly):
    return float(max(math.hypot(x, y) for x, y in poly))


def build(workers=20):
    sys.path.insert(0, str(LESSON))
    import drive_pose_study as S
    import drive_pose_contract as D
    from capture_limits_fcl import URDF
    poses = S.study_poses()
    with ProcessPoolExecutor(workers) as ex:
        rows = list(ex.map(_pose_job, poses, chunksize=8))
    arm_pts = [p for r in rows for p in r['hull']]
    e0 = [list(map(float, p)) for p in NAV2_FOOTPRINT]
    e1 = offset_polygon(convex_hull(e0 + arm_pts), PAD)
    payload = [p for r in rows for p in disk(*r['eef_xy'], PAYLOAD_R)]
    e2 = offset_polygon(convex_hull(e1 + payload), 0.)
    xs = [p[0] for p in arm_pts]; ys = [p[1] for p in arm_pts]
    eef = np.array([r['eef_xy'] for r in rows])
    env = {
        'schema': 'p3_se2_envelope_v1',
        'contract_id': D.CONTRACT_ID if hasattr(D, 'CONTRACT_ID') else 'drive_read3_v1',
        'urdf_sha256': hashlib.sha256(Path(URDF).read_bytes()).hexdigest(),
        'n_poses': len(poses),
        'pad_m': PAD,
        'urdf_geometry_xy_extent': {'x': [min(xs), max(xs)], 'y': [min(ys), max(ys)]},
        'eef_xy_extent': {'x': [float(eef[:, 0].min()), float(eef[:, 0].max())], 'y': [float(eef[:, 1].min()), float(eef[:, 1].max())]},
        'base_front_x': {'nav2': .125, 'urdf_base_box': URDF_BASE_FRONT_X, 'used': .125, 'measured': None},
        'E0': {'poly': e0, 'disk_radius_m': max_radius(e0), 'label': 'Nav2 footprint (not measured)'},
        'E1': {'poly': e1, 'disk_radius_m': max_radius(e1), 'label': 'E0 + nominal URDF geometry over drive_read3_v1 STUDY_LIMITS + pad'},
        'E2': {'poly': e2, 'disk_radius_m': max_radius(e2), 'label': 'HYPOTHETICAL carry: E1 + payload disk r=.19 at EEF', 'carry_pose_defined': False, 'payload_radius_m': PAYLOAD_R},
        'operational': False, 'real_envelope_verified': False,
        'limitations': ['Nominal URDF meshes/boxes only; no measured robot outline, cables or tolerance',
                        'Drive-pose samples are the L3-24 study set (finite samples of centre +/-10 deg)',
                        'E2 assumes the payload stays within .19 m of the EEF xy in a drive-like pose; no carry pose exists'],
    }
    return env


if __name__ == '__main__':
    out = Path(sys.argv[1])
    if out.exists():
        raise SystemExit('refusing to overwrite ' + str(out))
    env = build()
    out.write_text(json.dumps(env, indent=1))
    print({k: (env[k]['disk_radius_m'], len(env[k]['poly'])) for k in ('E0', 'E1', 'E2')}, env['urdf_geometry_xy_extent'], env['eef_xy_extent'])
