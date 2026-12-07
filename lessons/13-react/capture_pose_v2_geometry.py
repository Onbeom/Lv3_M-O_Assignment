"""L3-14 C2/C3/C4 geometry checks for a capture envelope, from URDF collision meshes (model only).

C4  swept radius = max horizontal distance of any arm collision-mesh vertex from base_footprint over the envelope
    (the convex hull's farthest point is always a vertex), sampled at all corners + edges <= 1 deg.
C3  arm vertices inside the lidar scan band (base_scan z +/- BAND) -> bearing/range intervals as seen from the lidar,
    compared with pi_exec_cont front/rear sectors (+/-20 deg) and its self_filter (0.22 m); product in the scan plane.
C2  at the FCL-worst pose: nearest link2 vertex to the base_scan box, gap split into vertical / horizontal parts.
Run: python3 capture_pose_v2_geometry.py <new out.json> --pose j1 j2 j3 j4 [--j1-half 15] [--other-half 5] [--j2-lo -5]
"""
import argparse, hashlib, json, math, xml.etree.ElementTree as ET
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np
import capture_limits as CL
from camera_surface_audit import Tree, origin, stl_vertices

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
URDF = REPO / 'artifacts/r6_nominal_v1/robot.urdf'
ARM = ('link2', 'link3', 'link4', 'link5', 'gripper_left_link', 'gripper_right_link', 'wrist_bracket', 'camera_link')
BAND = .015                 # scan-plane half thickness allowance (beam height + mount tolerance)
SECTOR_HALF, SELF_FILTER, STOP = 20., .22, .30   # pi_exec_cont defaults (front_offset 0)
_C = None


def _cache():
    global _C
    if _C is None:
        tree = Tree(str(URDF))
        meshes = {}
        for link in ET.parse(URDF).getroot().findall('link'):
            n = link.attrib['name']
            if n not in ARM:
                continue
            for c in link.findall('collision'):
                g = c.find('geometry')
                m = g.find('mesh')
                b = g.find('box')
                if m is None and b is not None:   # box -> its 8 corners (hull vertices)
                    sz = np.array([float(x) for x in b.attrib['size'].split()]) / 2
                    v = np.array([[sx, sy, sz_] for sx in (-sz[0], sz[0]) for sy in (-sz[1], sz[1]) for sz_ in (-sz[2], sz[2])])
                    meshes.setdefault(n, []).append((origin(c.find('origin')), v))
                    continue
                if m is None:
                    raise ValueError('unsupported arm collision geometry: ' + n)
                f = REPO / 'turtlebot3_manipulation_description' / m.attrib['filename'].split('turtlebot3_manipulation_description/', 1)[1]
                v = stl_vertices(f) * np.array([float(x) for x in m.get('scale', '1 1 1').split()])
                meshes.setdefault(n, []).append((origin(c.find('origin')), np.unique(v.round(6), axis=0)))
        scan = tree.transform('base_scan', dict(joint1=0, joint2=0, joint3=0, joint4=0, gripper_left_joint=.01, gripper_right_joint=.01,
                                                 wheel_left_joint=0., wheel_right_joint=0.), root='base_footprint')
        box = [float(x) for x in ET.parse(URDF).getroot().find("link[@name='base_scan']/collision/geometry/box").attrib['size'].split()]
        _C = (tree, meshes, scan, np.array(box))
    return _C


def arm_vertices(q):
    tree, meshes, _, _ = _cache()
    pos = dict(zip(('joint1', 'joint2', 'joint3', 'joint4'), q))
    pos.update(gripper_left_joint=.01, gripper_right_joint=.01, wheel_left_joint=0., wheel_right_joint=0.)
    out = {}
    for n, parts in meshes.items():
        t = tree.transform(n, pos, root='base_footprint')
        out[n] = np.vstack([v @ (t @ o)[:3, :3].T + (t @ o)[:3, 3] for o, v in parts])
    return out


def pose_facts(q):
    _, _, scan, box = _cache()
    v = arm_vertices(q)
    allv = np.vstack(list(v.values()))
    rmax = float(np.max(np.linalg.norm(allv[:, :2], axis=1)))
    c = scan[:3, 3]
    band = allv[np.abs(allv[:, 2] - c[2]) <= BAND]
    rel = band[:, :2] - c[:2]
    ang = np.degrees(np.arctan2(rel[:, 1], rel[:, 0])) if len(band) else np.array([])
    rng = np.linalg.norm(rel, axis=1) if len(band) else np.array([])
    # link2 vertex -> lidar box (axis aligned, base_scan rpy 0)
    d = np.abs(v['link2'] - c) - box / 2
    gap = np.linalg.norm(np.maximum(d, 0), axis=1)
    k = int(np.argmin(gap))
    dd = np.maximum(d[k], 0)
    return dict(q=[round(x, 5) for x in q], swept_radius_m=round(rmax, 4),
                scan_band_bins=sorted({int(math.floor(a)) for a in ang}), scan_band_range=[round(float(rng.min()), 3), round(float(rng.max()), 3)] if len(rng) else None,
                link2_lidar=dict(gap_m=round(float(gap[k]), 4), vertical_m=round(float(dd[2]), 4), horizontal_m=round(float(np.hypot(dd[0], dd[1])), 4),
                                 vertex=[round(float(x), 4) for x in v['link2'][k]]))


def merge_bins(bins):
    out = []
    for b in sorted(bins):
        if out and b <= out[-1][1] + 1:
            out[-1][1] = b
        else:
            out.append([b, b])
    return [[a, b + 1] for a, b in out]


def in_sector(lo, hi, center):
    return any(abs(((a - center + 180) % 360) - 180) <= SECTOR_HALF for a in range(lo, hi + 1))


def product_in_scan(pose, height=.17, radius=.035):
    import capture_pose_v2_search as S
    t = S.fk(pose, S.CAM)
    e, f = t[:3, 3], t[:3, 2]
    hit = e + (S.H_T - e[2]) / f[2] * f
    _, _, scan, _ = _cache()
    c = scan[:3, 3]
    rel = hit[:2] - c[:2]
    rng = float(np.linalg.norm(rel)) - radius
    bearing = math.degrees(math.atan2(rel[1], rel[0]))
    half = math.degrees(math.asin(min(1, radius / max(rng + radius, 1e-6))))
    return dict(target_xy=[round(float(x), 3) for x in hit[:2]], lidar_height_m=round(float(c[2]), 3), product_height_m=height,
                crosses_scan_plane=height >= c[2] - BAND, nearest_range_m=round(rng, 3), bearing_deg=[round(bearing - half, 1), round(bearing + half, 1)],
                in_front_sector=abs(bearing) <= SECTOR_HALF + half, in_rear_sector=abs(abs(bearing) - 180) <= SECTOR_HALF + half,
                inside_self_filter=rng <= SELF_FILTER)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out'); ap.add_argument('--pose', type=float, nargs=4, required=True)
    ap.add_argument('--j1-half', type=float, default=15.); ap.add_argument('--other-half', type=float, default=5.)
    ap.add_argument('--j2-lo', type=float, default=None, help='deg below pose j2 (default -other-half)')
    ap.add_argument('--j2-hi', type=float, default=None)
    ap.add_argument('--workers', type=int, default=6)
    a = ap.parse_args()
    out = Path(a.out)
    if out.exists():
        raise SystemExit(f'{out} exists')
    p = a.pose
    r = math.radians
    lim = [(p[0] - r(a.j1_half), p[0] + r(a.j1_half)),
           (p[1] + r(a.j2_lo if a.j2_lo is not None else -a.other_half), p[1] + r(a.j2_hi if a.j2_hi is not None else a.other_half)),
           (p[2] - r(a.other_half), p[2] + r(a.other_half)), (p[3] - r(a.other_half), p[3] + r(a.other_half))]
    poses = [list(p)] + CL.edge_samples(lim, step_deg=1.)
    with ProcessPoolExecutor(a.workers) as ex:
        rows = list(ex.map(pose_facts, poses, chunksize=8))
    from capture_limits_fcl import check
    with ProcessPoolExecutor(a.workers) as ex:
        fcl = list(ex.map(check, poses, chunksize=8))
    worst_i = int(np.argmin([f['min_distance_m'] for f in fcl]))
    bins = set().union(*[set(x['scan_band_bins']) for x in rows])
    iv = merge_bins(bins)
    ranges = [x['scan_band_range'] for x in rows if x['scan_band_range']]
    doc = dict(schema='capture_pose_v2_geometry_v1', execution_allowed=False, pose=p, limits=lim, n_poses=len(poses),
               swept_radius_mesh_m=max(x['swept_radius_m'] for x in rows),
               fcl=dict(min_distance_m=fcl[worst_i]['min_distance_m'], worst_pair=fcl[worst_i]['worst_pair'], worst_q=fcl[worst_i]['q'],
                        contacts=sum(bool(f['contacts']) for f in fcl), center_min_m=fcl[0]['min_distance_m']),
               link2_lidar_at_fcl_worst=rows[worst_i]['link2_lidar'], link2_lidar_center=rows[0]['link2_lidar'],
               link2_lidar_min_vertex_gap_m=min(x['link2_lidar']['gap_m'] for x in rows),
               scan_self=dict(band_m=BAND, intervals_deg=iv, range_m=[min(x[0] for x in ranges), max(x[1] for x in ranges)] if ranges else None,
                              in_front_sector=any(in_sector(lo, hi, 0) for lo, hi in iv), in_rear_sector=any(in_sector(lo, hi, 180) for lo, hi in iv),
                              all_inside_self_filter=(max(x[1] for x in ranges) <= SELF_FILTER) if ranges else True),
               product_monster_standing=product_in_scan(p), product_lying=product_in_scan(p, height=.053),
               urdf_sha256=hashlib.sha256(URDF.read_bytes()).hexdigest(), source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
               limitations=['nominal URDF collision meshes; base_scan collision is a 39.7x54.7x34 mm box (real lidar head/cover may differ)',
                            'cables not modelled', 'scan band +/-15 mm is an allowance, not a measured beam profile',
                            'vertex-to-box gap is an upper bound on the true mesh distance (FCL value is the authority)'])
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(doc, indent=1, default=lambda o: o.item() if hasattr(o, "item") else str(o)))
    print(json.dumps(default=lambda o: o.item() if hasattr(o, "item") else str(o), obj={k: doc[k] for k in ('swept_radius_mesh_m', 'fcl', 'link2_lidar_at_fcl_worst', 'link2_lidar_center', 'scan_self', 'product_monster_standing')}, indent=1))


if __name__ == '__main__':
    main()
