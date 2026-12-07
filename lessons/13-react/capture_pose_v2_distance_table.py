"""L3-14 C3 / follow-up (1): per-initial-distance table for capture pose B-left (model only, no ROS/device).

The orbit keeps the user's first distance, so for each start radius d (target centre to base centre) the fixed pose B
must still: keep the target centre within the vertical gaze limit (Orbit: |atan2(y,z)| <= .20 rad), keep standing and
lying products inside the image (40 px margin), and the product must not trip the lidar sectors / self filter.
Target placement: on the camera's horizontal viewing line (joint1 corrects horizontal bearing; vertical cannot change).
Lidar: nominal URDF base_scan and the user-measured centre (83 mm from joint1, i.e. +15 mm in x).
Clear radius = d + swept mesh radius (.2607, geometry_B_v1) + .10 (Lv3 follow-up (1)).
Run: python3 capture_pose_v2_distance_table.py <new out.json>
"""
import json, math, sys
from pathlib import Path
import numpy as np
import capture_limits_v2 as CL2
import capture_pose_v2_search as S
from capture_pose_v2_geometry import _cache, SECTOR_HALF, SELF_FILTER, STOP, BAND

SWEPT = .2607
VERT_LIMIT = .20
PRODUCTS = {'coke250': (.133, .02625), 'monster220': (.170, .0264), 'chocoemong190': (.118, .025)}  # height, half width (TRACK_ITEMS_MEASURED)
DISTANCES = (.35, .38, .388, .40, .43, .468, .50, .55, .60, .65, .70, .75)
LIDAR_SHIFT_X = {'nominal_68mm': 0., 'measured_83mm': .015}


def project(T, pts):
    loc = (T[:3, :3].T @ (np.asarray(pts) - T[:3, 3]).T).T
    if np.any(loc[:, 2] <= .05):
        return None, loc
    pix = (S.K @ loc.T).T
    return pix[:, :2] / pix[:, 2:], loc


def row(T, d, scan_c):
    e, f = T[:3, 3], T[:3, 2]
    fh = f[:2] / np.linalg.norm(f[:2])
    # point on the horizontal viewing line from the eye with |p| = d (base centre at origin)
    b = float(e[:2] @ fh); c = float(e[:2] @ e[:2]) - d * d
    s = -b + math.sqrt(b * b - c)
    tgt = e[:2] + s * fh
    radial = tgt / np.linalg.norm(tgt)
    centre = np.array([*tgt, S.H_T])
    pix_c, loc_c = project(T, [centre])
    vert = math.atan2(loc_c[0, 1], loc_c[0, 2])
    out = dict(d=d, target_xy=[round(float(v), 3) for v in tgt], depth_m=round(float(loc_c[0, 2]), 3),
               vertical_gaze_rad=round(vert, 3), vertical_ok=abs(vert) <= VERT_LIMIT, clear_radius_m=round(d + SWEPT + .10, 3))
    pix, _ = project(T, S.view_points(tgt, radial))
    out['view_points_in_image_40px'] = bool(pix is not None and np.all(pix[:, 0] >= S.PIX_MARGIN) and np.all(pix[:, 0] <= S.W - S.PIX_MARGIN)
                                            and np.all(pix[:, 1] >= S.PIX_MARGIN) and np.all(pix[:, 1] <= S.H - S.PIX_MARGIN))
    sizes = {}
    for name, (h, w) in PRODUCTS.items():
        p, _ = project(T, [[*tgt, 0.], [*tgt, h]])
        sizes[name + '_standing_px'] = None if p is None else round(float(abs(p[1, 1] - p[0, 1])))
    out['standing_height_px'] = sizes
    scan = {}
    for k, dx in LIDAR_SHIFT_X.items():
        rel = tgt - (scan_c[:2] + np.array([dx, 0.]))
        rng = float(np.linalg.norm(rel)) - .035
        bearing = math.degrees(math.atan2(rel[1], rel[0]))
        half = math.degrees(math.asin(min(1, .035 / max(rng + .035, 1e-6))))
        scan[k] = dict(nearest_range_m=round(rng, 3), bearing_deg=[round(bearing - half, 1), round(bearing + half, 1)],
                       in_front_sector=abs(bearing) <= SECTOR_HALF + half, in_rear_sector=abs(abs(bearing) - 180) <= SECTOR_HALF + half,
                       inside_self_filter=rng <= SELF_FILTER, within_stop_distance=rng <= STOP)
    out['standing_product_in_scan'] = scan
    out['admitted_by_contract'] = CL2.INITIAL_RADIUS_RANGE_V2[0] <= d <= CL2.INITIAL_RADIUS_RANGE_V2[1]
    return out


def main():
    out = Path(sys.argv[1])
    if out.exists():
        raise SystemExit('output exists; use a new path')
    T = S.fk(list(CL2.B_LEFT_LOGICAL), S.CAM)
    _, _, scan, _ = _cache()
    rows = [row(T, d, scan[:3, 3]) for d in DISTANCES]
    doc = dict(schema='capture_pose_v2_distance_table_v1', execution_allowed=False, pose=list(CL2.B_LEFT_LOGICAL),
               lidar_height_m=round(float(scan[2, 3]), 3), standing_crosses_scan=all(h >= scan[2, 3] - BAND for h, _ in [PRODUCTS['monster220']]),
               contract_initial_radius_range_m=list(CL2.INITIAL_RADIUS_RANGE_V2), K='capture_pose_v2_search.K (D435 colour nominal)', rows=rows,
               limitations=['fixed pose B with joint1 at its design value; the real orbit corrects joint1 by up to +-15 deg',
                            'nominal URDF camera TF and K; product as a 35 mm radius cylinder for the scan check',
                            'lidar measured case shifts only x (+15 mm); housing height not changed here'])
    out.write_text(json.dumps(doc, indent=1))
    for r in rows:
        sc = r['standing_product_in_scan']['measured_83mm']
        print(f"d={r['d']:.3f} depth={r['depth_m']:.3f} vert={r['vertical_gaze_rad']:+.3f} ok={r['vertical_ok']} img={r['view_points_in_image_40px']} "
              f"px={r['standing_height_px']} scan={sc['nearest_range_m']}@{sc['bearing_deg']} front={sc['in_front_sector']} "
              f"rear={sc['in_rear_sector']} self={sc['inside_self_filter']} clear={r['clear_radius_m']} admit={r['admitted_by_contract']}")


if __name__ == '__main__':
    main()
