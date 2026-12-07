"""Lv3 L3-30 F4: does drive_v2 (+ 5 carried items, standing / lying grasp) occlude the lidar scan plane?
Model only (nominal URDF r6_nominal_v1 + user lidar housing at 75/83/91 mm from joint1); no device, no ROS.

Geometry
- Scan plane: base_scan origin z in base_footprint (URDF .132 m). Beam thickness is NOT measured -> slab half-thickness
  cases 0 (ideal plane), 5, 10, 15 mm (nominal sensitivity). A ray at azimuth a is blocked if any arm / gripper /
  camera / item surface crosses the slab along it (range > 0). Ranges below the lidar minimum (LDS-01 .12 m,
  LDS-02 .16 m) are reported separately: there the return is invalid, which carry_rules_v2 D2 also treats as blocked.
- Exact per-triangle clip of every collision mesh / box / cylinder with the slab, projected to the floor, azimuth span
  seen from the lidar centre. Body links that do not move with the arm (base_link, wheels, casters, imu, link1,
  pi_camera) are reported as a pose-independent baseline, not as arm occlusion. pi_camera_link is skipped (user: no
  chassis Pi camera), as in camera_surface_audit.export_geometry.
- Items (TRACK_ITEMS_MEASURED.md): coke250 cylinder d52.5 h133; pokeball_soda220 pentagonal prism width 52.8 h170 ->
  circumscribed cylinder r=.0292 (conservative); chocoemong190 box 118x50x37 (both cross-section orientations).
  The item axis is the gripper z axis for both grasps (approach x, fingers close along y). The grip point is the
  end_effector_link origin (link5 + .126 x). Standing grasp: grip at BODY_Q=.80 of the height (recycle_grasp_candidate)
  -> item spans z in [-.80 H, +.20 H]. Lying grasp: grip at the middle -> [-H/2, +H/2]. Grip depth along x is not
  modelled beyond centring the item on the end-effector point (+/- x sensitivity listed as a limitation).
- Poses: drive_v2 centre, and the look sweep j1 = centre +/- LOOK_THETA (41 samples) for the empty gripper and items.

Run: python3 f4_lidar_occlusion.py <new out_dir>
"""
import hashlib, json, math, sys, time
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from camera_mesh_audit import stl_vertices
from nominal_urdf_fk import Tree, origin
import drive_pose_contract_v2 as D2
from capture_limits_fcl import URDF, REPO

LIDAR_CASES_MM = (75., 83., 91.)
SLAB_HALF_MM = (0., 5., 10., 15.)
LIDAR_MIN_RANGE = dict(lds01=.12, lds02=.16)
BODY_Q = .80
BASELINE_LINKS = {'base_footprint', 'base_link', 'wheel_left_link', 'wheel_right_link', 'caster_back_right_link',
                  'caster_back_left_link', 'imu_link', 'link1', 'pi_camera_link', 'base_scan'}
ITEMS = {
    'coke250': dict(kind='cyl', r=.0525 / 2, h=.133),
    'pokeball_soda220': dict(kind='cyl', r=.0528 / (1 + math.cos(math.radians(36))), h=.170),
    'chocoemong190_50y': dict(kind='box', a=.050, b=.037, h=.118),     # 50 mm across the fingers (gripper y)
    'chocoemong190_37y': dict(kind='box', a=.037, b=.050, h=.118),     # 37 mm across the fingers
}
GRASPS = {'standing': (-BODY_Q, 1 - BODY_Q), 'lying': (-.5, .5)}


def box_tris(sx, sy, sz):
    v = np.array([[x, y, z] for x in (-sx / 2, sx / 2) for y in (-sy / 2, sy / 2) for z in (-sz / 2, sz / 2)])
    f = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1), (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    return np.array([[v[a], v[b], v[c]] for a, b, c in f])


def cyl_tris(r, z0, z1, n=48):
    t = [2 * math.pi * i / n for i in range(n)]
    ring = lambda z: [np.array([r * math.cos(a), r * math.sin(a), z]) for a in t]
    lo, hi = ring(z0), ring(z1); out = []
    for i in range(n):
        j = (i + 1) % n
        out += [[lo[i], lo[j], hi[j]], [lo[i], hi[j], hi[i]],
                [np.array([0, 0, z0]), lo[j], lo[i]], [np.array([0, 0, z1]), hi[i], hi[j]]]
    return np.array(out)


def link_tris(urdf, q, grip=.01):
    """{link: triangles (N,3,3) in base_footprint}"""
    tree = Tree(urdf); pos = dict(zip(('joint1', 'joint2', 'joint3', 'joint4'), q))
    pos.update(gripper_left_joint=grip, gripper_right_joint=grip, wheel_left_joint=0., wheel_right_joint=0.)
    out = {}
    for link in ET.parse(urdf).getroot().findall('link'):
        name = link.attrib['name']
        if name == 'pi_camera_link': continue      # user: no chassis Pi camera (same skip as export_geometry)
        for c in link.findall('collision'):
            t = tree.transform(name, pos, root='base_footprint') @ origin(c.find('origin')); g = c.find('geometry')
            mesh, box, cyl = g.find('mesh'), g.find('box'), g.find('cylinder')
            if mesh is not None:
                uri = mesh.attrib['filename']; pre = 'package://turtlebot3_manipulation_description/'
                v = stl_vertices(Path(REPO) / 'turtlebot3_manipulation_description' / uri[len(pre):]) * np.array([float(x) for x in mesh.get('scale', '1 1 1').split()])
                tri = v.reshape(-1, 3, 3)
            elif box is not None:
                tri = box_tris(*[float(x) for x in box.attrib['size'].split()])
            elif cyl is not None:
                r, L = float(cyl.attrib['radius']), float(cyl.attrib['length']); tri = cyl_tris(r, -L / 2, L / 2)
            else:
                raise ValueError('unsupported geometry')
            w = tri @ t[:3, :3].T + t[:3, 3]
            out[name] = np.concatenate([out[name], w]) if name in out else w
    return out, tree, pos


def item_tris(item, grasp, t_ee):
    z0f, z1f = GRASPS[grasp]; h = item['h']
    if item['kind'] == 'cyl':
        tri = cyl_tris(item['r'], z0f * h, z1f * h)
    else:
        tri = box_tris(item['b'], item['a'], h) + np.array([0, 0, (z0f + z1f) / 2 * h])   # x: b, y (across fingers): a
    return tri @ t_ee[:3, :3].T + t_ee[:3, 3]


def clip_slab(tri, z0, z1):
    """Polygon (list of xy) of triangle ∩ {z0 <= z <= z1}; None if empty."""
    poly = [p for p in tri]
    for zc, keep_above in ((z0, True), (z1, False)):
        out = []
        for i in range(len(poly)):
            a, b = poly[i], poly[(i + 1) % len(poly)]
            ina, inb = (a[2] >= zc) == keep_above, (b[2] >= zc) == keep_above
            if ina: out.append(a)
            if ina != inb:
                s = (zc - a[2]) / (b[2] - a[2]); out.append(a + s * (b - a))
        poly = out
        if not poly: return None
    return [(p[0], p[1]) for p in poly]


def spans(tris, centre, z0, z1, rmin_list):
    """Azimuth intervals (deg, unwrapped around each polygon) and min range of the slab crossing."""
    iv, rmin = [], math.inf
    cx, cy = centre
    lo_z, hi_z = tris[:, :, 2].min(1), tris[:, :, 2].max(1)
    for tri in tris[(hi_z >= z0) & (lo_z <= z1)]:
        poly = clip_slab(tri, z0, z1)
        if not poly: continue
        rel = [(x - cx, y - cy) for x, y in poly]
        r = [math.hypot(*p) for p in rel]
        if min(r) < 1e-6: return [(-180., 180.)], 0.
        rmin = min(rmin, min(r))
        a = [math.degrees(math.atan2(p[1], p[0])) for p in rel]
        ref = a[0]; u = [ref + ((x - ref + 180) % 360 - 180) for x in a]
        iv.append((min(u), max(u)))
    return iv, rmin


def union_deg(iv):
    """Union of intervals on the circle -> (total degrees, merged list in [-180,180))."""
    segs = []
    for a, b in iv:
        if b - a >= 360: return 360., [(-180., 180.)]
        a2 = (a + 180) % 360 - 180; b2 = a2 + (b - a)
        if b2 > 180: segs += [(a2, 180.), (-180., b2 - 360)]
        else: segs.append((a2, b2))
    segs.sort(); out = []
    for a, b in segs:
        if out and a <= out[-1][1] + 1e-9: out[-1] = (out[-1][0], max(out[-1][1], b))
        else: out.append((a, b))
    return round(sum(b - a for a, b in out), 3), [(round(a, 2), round(b, 2)) for a, b in out]


def evaluate(urdf, q, slab_half, item=None, grasp=None):
    lt, tree, pos = link_tris(urdf, q)
    sc = tree.transform('base_scan', pos, root='base_footprint'); centre = (sc[0, 3], sc[1, 3]); zs = sc[2, 3]
    z0, z1 = zs - slab_half, zs + slab_half
    groups = {'arm': [], 'baseline': []}
    for k, tri in lt.items():
        groups['baseline' if k in BASELINE_LINKS else 'arm'].append(tri)
    res = dict(scan_z=round(zs, 4), lidar_xy=[round(centre[0], 4), round(centre[1], 4)])
    ee = tree.transform('end_effector_link', pos, root='base_footprint')
    res['ee_xyz'] = [round(v, 4) for v in ee[:3, 3]]
    if item is not None:
        it = item_tris(ITEMS[item], grasp, ee); groups['item'] = [it]
        res['item_z_range'] = [round(float(it[:, :, 2].min()), 4), round(float(it[:, :, 2].max()), 4)]
    for g, tl in groups.items():
        if g == 'baseline': continue
        iv, rmin = spans(np.concatenate(tl), centre, z0, z1, None) if tl else ([], math.inf)
        deg, merged = union_deg(iv)
        res[g] = dict(occluded_deg=deg, sectors=merged, min_range_m=None if not math.isfinite(rmin) else round(rmin, 4),
                      below_min_range={k: (math.isfinite(rmin) and rmin < v) for k, v in LIDAR_MIN_RANGE.items()})
        res[g]['z_range'] = [round(float(np.concatenate(tl)[:, :, 2].min()), 4), round(float(np.concatenate(tl)[:, :, 2].max()), 4)]
    return res


def baseline(urdf, slab_half):
    lt, tree, pos = link_tris(urdf, list(D2.CENTER_LOGICAL))
    sc = tree.transform('base_scan', pos, root='base_footprint'); centre = (sc[0, 3], sc[1, 3]); zs = sc[2, 3]
    tl = [v for k, v in lt.items() if k in BASELINE_LINKS and k != 'base_scan']
    iv, rmin = spans(np.concatenate(tl), centre, zs - slab_half, zs + slab_half, None)
    deg, merged = union_deg(iv)
    return dict(occluded_deg=deg, sectors=merged, min_range_m=round(rmin, 4) if math.isfinite(rmin) else None)


def main(out):
    out = Path(out)
    if out.exists(): raise SystemExit('output folder exists')
    out.mkdir(parents=True)
    import capture_lidar_measured as LM
    t0 = time.time()
    c = list(D2.CENTER_LOGICAL); th = D2.LOOK_THETA_RAD
    sweep = [[c[0] - th + 2 * th * i / 40] + c[1:] for i in range(41)]
    rep = dict(schema='f4_lidar_occlusion_v1', contract_id=D2.CONTRACT_ID, contract_sha=D2.contract_sha(), centre=c, look_theta=th,
               slab_half_mm=SLAB_HALF_MM, lidar_min_range=LIDAR_MIN_RANGE, items=ITEMS, grasps=GRASPS, cases={})
    for mm in LIDAR_CASES_MM:
        urdf = out / f'robot_lidar_{int(mm)}mm.urdf'; LM.make_urdf(urdf, mm / 1000)
        case = dict(baseline={}, centre={}, sweep_max={})
        for sh in SLAB_HALF_MM:
            k = f'slab_{int(sh)}mm'; h = sh / 1000
            case['baseline'][k] = baseline(urdf, h)
            rows = {'empty': evaluate(urdf, c, h)}
            for it in ITEMS:
                for gr in GRASPS:
                    rows[f'{it}/{gr}'] = evaluate(urdf, c, h, it, gr)
            case['centre'][k] = rows
            sm = {}
            for name in rows:
                it, gr = (name.split('/') + [None])[:2] if name != 'empty' else (None, None)
                worst = None
                for q in sweep:
                    r = evaluate(urdf, q, h, it, gr)
                    tot = r['arm']['occluded_deg'] + (r['item']['occluded_deg'] if 'item' in r else 0.)
                    if worst is None or tot > worst[0]: worst = (tot, q[0], r)
                sm[name] = dict(max_total_deg=round(worst[0], 3), at_j1=round(worst[1], 4),
                                arm_deg=worst[2]['arm']['occluded_deg'], item_deg=worst[2].get('item', {}).get('occluded_deg', 0.))
            case['sweep_max'][k] = sm
        rep['cases'][f'lidar_{int(mm)}mm'] = case
        print(mm, 'done', round(time.time() - t0, 1), flush=True)
    rep['elapsed_s'] = round(time.time() - t0, 1)
    rep['script_sha256'] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    rep['limitations'] = ['nominal URDF collision meshes; real cable / sag / item deformation not modelled',
                          'beam thickness unmeasured: slab half 0/5/10/15 mm are sensitivity cases',
                          'item centred on end_effector_link origin; real grip depth along x and slip not modelled',
                          'pentagonal prism replaced by circumscribed cylinder (conservative)',
                          'scan plane from URDF scan_joint z (.132 m); real optical height unmeasured']
    (out / 'occlusion.json').write_text(json.dumps(rep, indent=1, default=float))
    return rep


if __name__ == '__main__':
    main(sys.argv[1])
