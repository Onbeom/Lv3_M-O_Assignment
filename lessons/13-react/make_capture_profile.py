#!/usr/bin/env python3
"""Real R6 orbit-capture profile (schema v5, side pose B-left, LIM_CAPTURE_V2) from MEASUREMENTS only. Never guesses a verified flag.

Two steps (ORBIT_CAPTURE_PLAN §4):
  measure  (Pi, capture launch running with arm_motion_enabled:=false; subscribe-only, 0 publishers)
      python3 make_capture_profile.py measure --out ~/p3_capture_measure_<time> --roi x,y,w,h
      Records camera_info K, raw /joint_states (+gripper), TF base_footprint->camera_color_optical_frame per frame,
      aligned depth frames (.npy), /scan, /odom, /arm_status. Robot and arm stay still; one product in the ROI;
      nothing else within about 1.5 m of the product.
  build    (PC or Pi; pure computation, no ROS)
      python3 make_capture_profile.py build <measure_dir> --urdf r6.urdf --poses ~/arm_poses.json --out capture_profile.json
      Writes the profile ONLY if every check passes, plus <out>.evidence.json (metrics, failures, limitations).

Default: operator observes the surroundings (user decision 2026-12-04).
Calibration, camera/FK, swept geometry and target depth remain required.
Lidar scene diagnostics are recorded, not a profile-generation gate; no self
mask is certified in this mode. Scene clearance is operator-assessed at runtime
too; scan coverage/freshness, motor limits and other stopping rules still apply.
--require-clear-scene reproduces the older strict six-flag checks below.

Flag -> what is checked in strict mode:
  calibration_verified          Pi /arm_status offsets == saved arm_poses.json offsets, R6 frame contract strings.
  motor_to_urdf_verified        RSP TF (from /joint_states_urdf) == URDF FK(raw - offsets) per frame (2 mm / 1 deg).
  camera_tf_verified            floor plane from aligned depth, moved by that TF into base_footprint: tilt <= 6 deg,
                                height |z| <= 15 mm (checks height/pitch/roll only; camera yaw/x/y not observable).
  full_swept_envelope_verified  max horizontal reach of ALL URDF collision geometry over the whole contract
                                (joint1 range x +-tol corners x gripper) + cable margin; moving parts >= 30 mm above floor.
  scan_self_intervals_verified  beams with stable returns inside the swept radius while the robot is still and the
                                surroundings are clear; every measured scan, masked, leaves no point inside
                                radius + 0.04 m (so the orbit start check passes); flickering near returns refuse.
  single_target_scene_verified  ROI depth target consistent over frames; no other scan return within
                                r0 + radius + 0.15 m of the target (target itself <= 0.10 m allowed); r0 >= radius + 0.03.
Fail-safe note: self intervals are measured at one joint1 value. If a yaw-dependent self return appears during the
orbit, it is an unmasked near obstacle and the orbit STOPS (swept_body_or_arm_obstacle); it cannot hide an obstacle.
"""
import argparse
import hashlib
import json
import math
import time
import xml.etree.ElementTree as ET
from datetime import datetime, timezone
from pathlib import Path

import numpy as np

from arm_frames import PROFILE, logical
import capture_limits as CL
import capture_limits_v2 as CL2
from camera_mesh_audit import stl_vertices, corners
from nominal_urdf_fk import Tree, origin

SCHEMA_MEASURE = 'r6_capture_measure_v1'
ARM = ('joint1', 'joint2', 'joint3', 'joint4')
GRIP = 'gripper_left_joint'
OPTICAL = 'camera_color_optical_frame'
MOVING = ('link1', 'link2', 'link3', 'link4', 'link5', 'wrist_bracket', 'camera_link', 'gripper_left_link', 'gripper_right_link')
TOL = dict(fk_trans_m=.002, fk_rot_deg=1., floor_tilt_deg=6., floor_height_m=.015, joint_spread_rad=.005,
           grip_spread_m=.001, still_v=.005, still_w=.02, target_spread_m=.01, scene_pad_m=.15, target_self_m=.10,
           moving_floor_m=.03, start_pad_m=.04)
MIN = dict(joint_samples=20, frames=3, scans=20, odom=10, floor_inliers=500, floor_fraction=.3)


def sha(data):
    return hashlib.sha256(data).hexdigest()


# ---------------------------------------------------------------- measure (ROS, subscribe-only)
def measure(out, roi, seconds=8., frames=5):
    from orbit_capture_ros import Runtime
    from capture_products import pair, stamp, decode
    out = Path(out).expanduser()
    if out.exists():
        raise SystemExit('measure dir exists; use a new path (no overwrite)')
    out.mkdir(parents=True)
    rt = Runtime()
    data = dict(schema=SCHEMA_MEASURE, created=datetime.now(timezone.utc).isoformat(), roi=list(roi), seconds=seconds,
                arm_status=None, camera_info=[], frames=[], joints=[], scans=[], odom=[], tf_base_scan=None,
                actuator_publications=0)
    seen = dict(scan=set(), odom=set(), joints=set(), info=set())
    try:
        rt.start()
        end = time.monotonic() + seconds
        next_frame = time.monotonic() + 1.
        while time.monotonic() < end and rt.alive():
            ex = rt.get_extra(); cache = rt.snapshot()
            if 'arm' in ex:
                data['arm_status'] = json.loads(ex['arm'][0].data)
            if 'scan' in ex and stamp(ex['scan'][0]) not in seen['scan']:
                s = ex['scan'][0]; seen['scan'].add(stamp(s))
                data['scans'].append(dict(stamp=stamp(s), frame_id=s.header.frame_id, angle_min=s.angle_min,
                                          angle_increment=s.angle_increment, range_min=s.range_min, range_max=s.range_max,
                                          ranges=[float(r) if math.isfinite(r) else (None if math.isnan(r) else ('inf' if r > 0 else '-inf')) for r in s.ranges]))
                if data['tf_base_scan'] is None:
                    try:
                        data['tf_base_scan'] = rt.tf('base_footprint', s.header.frame_id, s.header.stamp).tolist()
                    except Exception:
                        pass
            if 'odom' in ex and stamp(ex['odom'][0]) not in seen['odom']:
                o = ex['odom'][0]; seen['odom'].add(stamp(o)); t = o.twist.twist
                data['odom'].append(dict(stamp=stamp(o), v=math.hypot(t.linear.x, t.linear.y), w=t.angular.z))
            for j in cache['joints']:
                if stamp(j) in seen['joints']:
                    continue
                seen['joints'].add(stamp(j)); d = dict(zip(j.name, j.position))
                if all(n in d for n in ARM):
                    data['joints'].append(dict(stamp=stamp(j), raw=[float(d[n]) for n in ARM], gripper=d.get(GRIP)))
            for info in cache['info']:
                key = tuple(info.k)
                if key not in seen['info']:
                    seen['info'].add(key)
                    data['camera_info'].append(dict(K=list(info.k), width=info.width, height=info.height, frame_id=info.header.frame_id))
            if time.monotonic() >= next_frame and len(data['frames']) < frames and cache['color']:
                color = cache['color'][-1]
                paired, error = pair(color, cache['depth'], cache['info'], cache['joints'], .08)
                if not error and paired[2]['joints_status'] == 'matched':
                    color, depth, meta = paired
                    try:
                        tf = rt.tf('base_footprint', color.header.frame_id, color.header.stamp)
                    except Exception:
                        tf = None
                    if tf is not None:
                        arr = decode(depth); name = 'depth_%d.npy' % len(data['frames'])
                        np.save(out / name, arr)
                        data['frames'].append(dict(stamp=stamp(color), frame_id=color.header.frame_id, depth_frame_id=depth.header.frame_id,
                                                   depth_file=name, depth_sha256=sha((out / name).read_bytes()), depth_encoding=depth.encoding,
                                                   K=meta['K'], joints={k: float(v) for k, v in meta['joints'].items()},
                                                   joints_stamp=meta['joints_stamp'], tf_base_optical=tf.tolist()))
                        next_frame = time.monotonic() + 1.
            time.sleep(.02)
        data['actuator_publications'] = len(rt.publishers)
        data['cache'] = rt.counters()
    finally:
        errors = rt.close() or []
    data['cleanup_errors'] = errors
    raw = json.dumps(data, indent=1).encode()
    (out / 'measure.json').write_bytes(raw)
    print(json.dumps(dict(event='measure_done', dir=str(out), measure_sha256=sha(raw), frames=len(data['frames']),
                          scans=len(data['scans']), joints=len(data['joints']), odom=len(data['odom']),
                          arm_status=data['arm_status'] is not None, actuator_publications=data['actuator_publications'],
                          cleanup_errors=errors), ensure_ascii=False), flush=True)
    return 0 if data['actuator_publications'] == 0 and not errors else 2


# ---------------------------------------------------------------- build (pure)
def load_measure(path):
    path = Path(path).expanduser()
    raw = (path / 'measure.json').read_bytes(); data = json.loads(raw)
    if data.get('schema') != SCHEMA_MEASURE:
        raise ValueError('unknown measurement schema')
    depths = []
    for f in data['frames']:
        file = path / f['depth_file']
        if Path(f['depth_file']).name != f['depth_file'] or sha(file.read_bytes()) != f['depth_sha256']:
            raise ValueError('depth file missing/changed: ' + f['depth_file'])
        depths.append(np.load(file, allow_pickle=False))
    return data, depths, sha(raw)


def ranges_array(scan):
    conv = {None: math.nan, 'inf': math.inf, '-inf': -math.inf}
    return np.array([conv[r] if r in conv else float(r) for r in scan['ranges']], float)


def rot_deg(a, b):
    c = (np.trace(np.asarray(a)[:3, :3].T @ np.asarray(b)[:3, :3]) - 1) / 2
    return math.degrees(math.acos(float(np.clip(c, -1, 1))))


def collision_geometry(urdf, repo):
    """[(link, local vertices incl. collision origin)] for every collision element; missing mesh raises."""
    out = []
    prefix = 'package://turtlebot3_manipulation_description/'
    for link in ET.parse(urdf).getroot().findall('link'):
        for c in link.findall('collision'):
            g = c.find('geometry'); mesh, box, cyl = g.find('mesh'), g.find('box'), g.find('cylinder')
            if mesh is not None:
                uri = mesh.attrib['filename']
                if not uri.startswith(prefix):
                    raise ValueError('unknown geometry URI')
                v = stl_vertices(Path(repo) / 'turtlebot3_manipulation_description' / uri[len(prefix):])
                v = np.unique(v * np.array([float(x) for x in mesh.get('scale', '1 1 1').split()]), axis=0)
            elif box is not None:
                h = np.array([float(x) for x in box.attrib['size'].split()]) / 2; v = corners(-h, h)
            elif cyl is not None:
                h = np.array([float(cyl.attrib['radius'])] * 2 + [float(cyl.attrib['length']) / 2]); v = corners(-h, h)
            else:
                raise ValueError('unsupported geometry')
            t = origin(c.find('origin'))
            out.append((link.attrib['name'], (t[:3, :3] @ v.T).T + t[:3, 3]))
    return out


def swept(urdf, repo, pose, yaw_range, tol, grip, cable_margin):
    tree = Tree(urdf); geom = collision_geometry(urdf, repo)
    yaws = np.linspace(yaw_range[0], yaw_range[1], max(2, int(math.ceil(math.degrees(yaw_range[1] - yaw_range[0]))) + 1))
    reach = 0.; moving_min_z = math.inf; arm_reach = 0.
    for yaw in yaws:
        for k in range(8):
            q = [yaw] + [pose[j + 1] + (tol if (k >> j) & 1 else -tol) for j in range(3)]
            for g in (grip - .001, grip + .001):
                pos = dict(zip(ARM, q), gripper_left_joint=g, gripper_right_joint=g, wheel_left_joint=0., wheel_right_joint=0.)
                cache = {}
                for name, v in geom:
                    if name not in cache:
                        cache[name] = tree.transform(name, pos, root='base_footprint')
                    t = cache[name]; w = (t[:3, :3] @ v.T).T + t[:3, 3]
                    r = float(np.hypot(w[:, 0], w[:, 1]).max()); reach = max(reach, r)
                    if name in MOVING:
                        arm_reach = max(arm_reach, r); moving_min_z = min(moving_min_z, float(w[:, 2].min()))
    return dict(radius=max(.265, reach + cable_margin), geometry_reach_m=reach, arm_reach_m=arm_reach,
                moving_min_z_m=moving_min_z, yaw_samples=len(yaws), cable_margin_m=cable_margin)


def floor_check(depth, k, tf, encoding, stride=4, seed=0):
    k = np.asarray(k, float).reshape(3, 3); d = depth[::stride, ::stride].astype(float)
    d = d * (1e-3 if encoding.lower() == '16uc1' else 1.)
    vv, uu = np.mgrid[0:depth.shape[0]:stride, 0:depth.shape[1]:stride]
    good = np.isfinite(d) & (d > .12) & (d < 3.)
    z = d[good]; pix = np.stack([uu[good] * z, vv[good] * z, z])
    pts = np.linalg.solve(k, pix).T
    tf = np.asarray(tf, float); pts = pts @ tf[:3, :3].T + tf[:3, 3]
    if len(pts) < MIN['floor_inliers']:
        return dict(ok=False, reason='too few depth points', points=len(pts))
    rng = np.random.default_rng(seed); best = None
    for _ in range(300):
        a, b, c = pts[rng.choice(len(pts), 3, replace=False)]
        n = np.cross(b - a, c - a); norm = np.linalg.norm(n)
        if norm < 1e-9:
            continue
        n /= norm; inl = np.abs((pts - a) @ n) < .01
        if best is None or inl.sum() > best.sum():
            best = inl
    p = pts[best]; centroid = p.mean(axis=0); n = np.linalg.svd(p - centroid)[2][2]
    n = n if n[2] >= 0 else -n
    tilt = math.degrees(math.acos(float(np.clip(n[2], -1, 1))))
    height = float(n @ centroid / n[2])  # floor z at base origin (x=y=0)
    frac = float(best.mean())
    ok = best.sum() >= MIN['floor_inliers'] and frac >= MIN['floor_fraction'] and tilt <= TOL['floor_tilt_deg'] and abs(height) <= TOL['floor_height_m']
    return dict(ok=bool(ok), tilt_deg=tilt, floor_z_at_base_m=height, inliers=int(best.sum()), inlier_fraction=frac, points=len(pts))


def roi_target(depth, k, tf, encoding, roi):
    x, y, w, h = roi
    if min(x, y) < 0 or min(w, h) < 5 or x + w > depth.shape[1] or y + h > depth.shape[0]:
        raise ValueError('ROI outside image')
    patch = depth[y:y + h, x:x + w].astype(float) * (1e-3 if encoding.lower() == '16uc1' else 1.)
    good = np.isfinite(patch) & (patch > .12) & (patch < 3.)
    if good.sum() < 25:
        raise ValueError('insufficient target depth')
    z = float(np.median(patch[good])); sel = good & (np.abs(patch - z) < .025)
    if sel.sum() < 25 or sel.mean() < .25:
        raise ValueError('target depth inconsistent')
    yy, xx = np.where(sel); u, v = x + float(np.median(xx)), y + float(np.median(yy))
    p = np.linalg.solve(np.asarray(k, float).reshape(3, 3), [u, v, 1.]) * z
    tf = np.asarray(tf, float)
    return tf[:3, :3] @ p + tf[:3, 3]


def scan_valid_params(s):
    n = len(s['ranges'])
    return (n >= 180 and s['angle_increment'] > 0 and s['range_max'] >= 2
            and abs(n * s['angle_increment'] - 2 * math.pi) <= .1)


def align_scans(scans):
    """Align full-turn scans by physical angle, never by beam index.

    Use the nearest ray, without smoothing ranges. Also retain the minimum of
    every original ray assigned to a bin, so a narrow close return is not lost.
    Original scans still drive the clearance and scene checks.
    """
    n = int(np.median([len(s['ranges']) for s in scans]))
    step = 2 * math.pi / n
    grid = -math.pi + np.arange(n) * step
    out = []
    for s in scans:
        rr = ranges_array(s)
        angles = s['angle_min'] + np.arange(len(rr)) * s['angle_increment']
        angles = (angles + math.pi) % (2 * math.pi) - math.pi
        order = np.argsort(angles); aa = angles[order]; values = rr[order]
        extended = np.r_[aa[-1] - 2 * math.pi, aa, aa[0] + 2 * math.pi]
        vv = np.r_[values[-1], values, values[0]]
        hi = np.clip(np.searchsorted(extended, grid), 1, len(extended) - 1)
        idx = np.where(grid - extended[hi - 1] <= extended[hi] - grid, hi - 1, hi)
        aligned = vv[idx].copy()
        bins = np.floor((angles + math.pi) / step + .5).astype(int) % n
        np.minimum.at(aligned, bins, rr)
        out.append(dict(s, angle_min=-math.pi, angle_increment=step,
                        ranges=[float(r) if math.isfinite(r) else 'inf' for r in aligned]))
    return out


def self_intervals(scans, radius, min_fraction=.2):
    rr = np.array([ranges_array(s) for s in scans]); s0 = scans[0]
    angles = s0['angle_min'] + np.arange(rr.shape[1]) * s0['angle_increment']
    angles = np.arctan2(np.sin(angles), np.cos(angles))
    near = np.isfinite(rr) & (rr > s0['range_min']) & (rr <= radius)
    frac = near.mean(axis=0)
    flicker = np.where((frac > 0) & (frac < min_fraction))[0]
    beams = frac >= min_fraction
    dil = beams | np.roll(beams, 1) | np.roll(beams, -1)
    out = []
    order = np.argsort(angles); a_sorted = angles[order]; m_sorted = dil[order]
    i = 0
    while i < len(order):
        if not m_sorted[i]:
            i += 1; continue
        j = i
        while j + 1 < len(order) and m_sorted[j + 1]:
            j += 1
        idx = order[i:j + 1]; hit = rr[:, idx][near[:, idx]]
        lo_r = max(float(hit.min()) - .02, s0['range_min'] + 1e-3) if hit.size else s0['range_min'] + 1e-3
        hi_r = min(float(hit.max()) + .02, radius) if hit.size else radius
        half = s0['angle_increment'] / 2
        out.append([max(-math.pi, float(a_sorted[i]) - half), min(math.pi, float(a_sorted[j]) + half), lo_r, hi_r])
        i = j + 1
    return out, [int(b) for b in flicker]


def scan_world(scan, tf, intervals):
    rr = ranges_array(scan)
    angles = scan['angle_min'] + np.arange(len(rr)) * scan['angle_increment']
    angles = np.arctan2(np.sin(angles), np.cos(angles)); mask = np.zeros(len(rr), bool)
    for lo, hi, a, b in intervals:
        mask |= (angles >= lo) & (angles <= hi) & (rr >= a) & (rr <= b)
    valid = np.isfinite(rr) & (rr <= scan['range_max']) & ~mask
    pts = np.stack([rr[valid] * np.cos(angles[valid]), rr[valid] * np.sin(angles[valid]), np.zeros(valid.sum()), np.ones(valid.sum())])
    return (np.asarray(tf, float) @ pts)[:2].T


def build(measure_dir, urdf, poses, repo, yaw_margin=.15, tol=.01, cable_margin=.03, require_clear_scene=False):
    data, depths, measure_sha = load_measure(measure_dir)
    urdf_bytes = Path(urdf).read_bytes(); fail = []; ev = dict(measure_sha256=measure_sha, urdf_sha256=sha(urdf_bytes),
                                                               tool_sha256=sha(Path(__file__).read_bytes()), tolerances=TOL, minimum=MIN)
    flags = {}
    if data.get('actuator_publications') != 0 or data.get('cleanup_errors'):
        fail.append('measurement had publishers or cleanup errors')
    # calibration
    saved_raw = Path(poses).expanduser().read_bytes(); saved = json.loads(saved_raw)
    saved_off = [float(saved['_j1_front']), *map(float, saved['_offsets'])]
    arm = data.get('arm_status') or {}
    cal = (len(arm.get('offsets') or []) == 4 and np.allclose(arm['offsets'], saved_off, atol=1e-9, rtol=0)
           and arm.get('limits_profile') == PROFILE and arm.get('limits_frame') == 'logical_urdf'
           and arm.get('joint_state_frame') == 'raw_motor' and arm.get('auto_home') is False)
    flags['calibration_verified'] = bool(cal); ev['saved_poses_sha256'] = sha(saved_raw); ev['offsets'] = saved_off
    if not cal:
        fail.append('Pi /arm_status offsets/frame contract != saved arm_poses.json')
    # joints, gripper, stillness
    js = data['joints']; ev['joint_samples'] = len(js)
    if len(js) < MIN['joint_samples']:
        fail.append('too few joint samples'); return None, dict(ev, flags=flags, failures=fail)
    raw = np.array([j['raw'] for j in js]); spread = (raw.max(0) - raw.min(0)).tolist(); ev['joint_spread_rad'] = spread
    if max(spread) > TOL['joint_spread_rad']:
        fail.append('arm moved during measurement')
    grips = [j['gripper'] for j in js if isinstance(j.get('gripper'), (int, float)) and math.isfinite(j['gripper'])]
    if len(grips) < MIN['joint_samples'] or max(grips) - min(grips) > TOL['grip_spread_m']:
        fail.append('gripper missing or moving'); grip = None
    else:
        grip = float(np.median(grips))
    pose = logical(np.median(raw, axis=0).tolist(), saved_off)
    od = data['odom']; ev['odom_samples'] = len(od)
    if len(od) < MIN['odom'] or any(o['v'] > TOL['still_v'] or abs(o['w']) > TOL['still_w'] for o in od):
        fail.append('base not observed still')
    # camera K
    infos = data['camera_info']
    if not infos or any(i['frame_id'] != OPTICAL for i in infos) or any(not np.allclose(i['K'], infos[0]['K'], atol=.01, rtol=0) for i in infos):
        fail.append('camera_info K missing/changing/wrong frame'); K = None
    else:
        K = [float(x) for x in infos[0]['K']]
    # motor_to_urdf + camera_tf (per frame)
    tree = Tree(urdf); fk_rows = []; floor_rows = []; targets = []
    if len(data['frames']) < MIN['frames']:
        fail.append('too few depth frames')
    for f, depth in zip(data['frames'], depths):
        q = logical([f['joints'][n] for n in ARM], saved_off)
        g = f['joints'].get(GRIP, grip if grip is not None else 0.)
        fk = tree.transform(OPTICAL, dict(zip(ARM, q), gripper_left_joint=g, gripper_right_joint=g), root='base_footprint')
        tf = np.asarray(f['tf_base_optical'], float)
        fk_rows.append(dict(trans_err_m=float(np.linalg.norm(fk[:3, 3] - tf[:3, 3])), rot_err_deg=rot_deg(fk, tf)))
        if f['frame_id'] != OPTICAL or f['depth_frame_id'] != OPTICAL:
            fail.append('frame not aligned to color optical frame')
        floor_rows.append(floor_check(depth, f['K'], tf, f['depth_encoding']))
        try:
            targets.append(roi_target(depth, f['K'], tf, f['depth_encoding'], data['roi']))
        except ValueError as e:
            fail.append('target: ' + str(e))
    ev['fk_vs_tf'] = fk_rows; ev['floor'] = floor_rows
    flags['motor_to_urdf_verified'] = bool(fk_rows) and len(fk_rows) >= MIN['frames'] and all(
        r['trans_err_m'] <= TOL['fk_trans_m'] and r['rot_err_deg'] <= TOL['fk_rot_deg'] for r in fk_rows)
    flags['camera_tf_verified'] = bool(floor_rows) and len(floor_rows) >= MIN['frames'] and all(r['ok'] for r in floor_rows)
    if not flags['motor_to_urdf_verified']:
        fail.append('RSP TF != URDF FK(raw - offsets)')
    if not flags['camera_tf_verified']:
        fail.append('floor plane through camera TF not level/at z=0')
    # swept envelope over the full contract (joint1 range x tol corners)
    lim0 = CL2.LIM_CAPTURE_V2[0]   # C6: v1 read3 envelope retracted
    yaw = [max(pose[0] - yaw_margin, lim0[0]), min(pose[0] + yaw_margin, lim0[1])]
    sw = swept(urdf, repo, pose, yaw, tol, grip if grip is not None else 0., cable_margin); ev['swept'] = sw
    radius = sw['radius']
    flags['full_swept_envelope_verified'] = radius <= 1. and sw['moving_min_z_m'] >= TOL['moving_floor_m']
    if not flags['full_swept_envelope_verified']:
        fail.append('swept envelope too large or arm near floor')
    # 2026-12-04 explicit user decision: surroundings are assessed by the
    # operator, not an offline empty-area requirement. Strict legacy mode is
    # retained for reproducibility. Never manufacture lidar-verified flags.
    scene_fail_start = len(fail)
    # scan self intervals
    scans = data['scans']; tfs = data.get('tf_base_scan'); ev['scans'] = len(scans)
    sc_ok = len(scans) >= MIN['scans'] and tfs is not None and all(scan_valid_params(s) for s in scans) and all(
        s['frame_id'] == scans[0]['frame_id'] and s['range_min'] == scans[0]['range_min']
        and s['range_max'] == scans[0]['range_max'] for s in scans)
    intervals = []
    if not sc_ok:
        fail.append('scans missing/incomplete/inconsistent or no base_scan TF')
    else:
        bad = [i for i, s in enumerate(scans) if np.any(np.isnan(ranges_array(s))) or np.any(np.isneginf(ranges_array(s)))
               or np.any(ranges_array(s) <= s['range_min'])]
        if bad:
            sc_ok = False; fail.append('scan has unknown/too-close returns (orbit scan check would refuse): %d scans' % len(bad))
        aligned = align_scans(scans) if not bad else None
        if bad:
            intervals, flicker = [], []
        else:
            intervals, flicker = self_intervals(aligned, radius)
        ev['scan_alignment'] = dict(method='circular_nearest_and_min',
                                    original_beam_counts=sorted({len(s['ranges']) for s in scans}),
                                    grid_beams=len(aligned[0]['ranges']) if aligned else None)
        ev['self_flicker_beams'] = flicker
        if flicker:
            sc_ok = False; fail.append('unstable near returns inside swept radius: re-clear surroundings and re-measure')
        near = [float(np.linalg.norm(scan_world(s, tfs, intervals), axis=1).min(initial=math.inf)) for s in scans]
        ev['masked_scan_min_dist_m'] = min(near) if near else None
        if near and min(near) <= radius + TOL['start_pad_m']:
            sc_ok = False; fail.append('masked scan still has a return inside radius + pad (orbit start would refuse)')
    flags['scan_self_intervals_verified'] = bool(sc_ok); ev['scan_self_intervals'] = intervals
    # single target scene
    st_ok = False
    if len(targets) >= MIN['frames'] and sc_ok:
        tg = np.array(targets); c = tg.mean(axis=0); spread_t = float(np.linalg.norm(tg - c, axis=1).max())
        r0 = float(np.hypot(c[0], c[1])); ev['target'] = dict(base_xyz=c.tolist(), spread_m=spread_t, r0_m=r0)
        others = []
        for s in scans:
            p = scan_world(s, tfs, intervals); d = np.linalg.norm(p - c[:2], axis=1)
            others += d[(d > TOL['target_self_m']) & (d <= r0 + radius + TOL['scene_pad_m'])].tolist()
        ev['scene_other_returns'] = len(others)
        st_ok = spread_t <= TOL['target_spread_m'] and radius + .03 <= r0 <= 1.5 and not others
        if not st_ok:
            fail.append('target unstable / radius out of range / other objects within orbit area')
    elif len(targets) < MIN['frames']:
        fail.append('target not measured in enough frames')
    flags['single_target_scene_verified'] = bool(st_ok)
    if not require_clear_scene:
        ev['scene_diagnostics'] = fail[scene_fail_start:]
        del fail[scene_fail_start:]
        intervals = []  # unverified close returns must not become a self mask
        flags['scan_self_intervals_verified'] = False
        flags['single_target_scene_verified'] = False
        ev['scan_self_intervals'] = intervals
        ev['scene_check_mode'] = 'operator_observed'
        target_ok = False
        if len(targets) >= MIN['frames']:
            tg = np.array(targets); c = tg.mean(axis=0)
            spread_t = float(np.linalg.norm(tg - c, axis=1).max())
            r0 = float(np.hypot(c[0], c[1]))
            ev['target'] = dict(base_xyz=c.tolist(), spread_m=spread_t, r0_m=r0)
            target_ok = spread_t <= TOL['target_spread_m'] and radius + .03 <= r0 <= 1.5
        if not target_ok:
            fail.append('target depth missing / unstable / radius out of range')
        flags['target_measurement_verified'] = bool(target_ok)
    else:
        ev['scene_check_mode'] = 'lidar_verified'
    ev['flags'] = flags; ev['failures'] = fail
    ev['limitations'] = ['camera_tf check covers height/pitch/roll only (camera yaw/x/y not observable from floor)',
                         'swept radius is nominal URDF collision geometry + cable margin; real cables/support not modelled',
                         'self intervals measured at one joint1 value; yaw-dependent self returns stop the orbit (fail-safe)',
                         'scene mode: ' + ev['scene_check_mode'] + '; proximity clearance is operator-assessed in operator_observed mode']
    required = flags.values() if require_clear_scene else (flags[k] for k in (
        'calibration_verified', 'motor_to_urdf_verified', 'camera_tf_verified',
        'full_swept_envelope_verified', 'target_measurement_verified'))
    if fail or not all(required) or K is None or grip is None:
        return None, ev
    profile = dict(schema='r6_orbit_capture_v5', frame_profile=PROFILE, joint_envelope=CL2.ENVELOPE_ID_V2,
                   joint_envelope_sha256=CL.limits_sha(CL2.LIM_CAPTURE_V2), capture_side='left',
                   orbit_direction=CL2.CAPTURE_SIDES_V2['left'], initial_radius_range_m=list(CL2.VIEW_RADIUS_RANGE_V2),
                   offsets=saved_off, capture_pose_logical=pose,
                   joint1_logical_range=yaw, capture_tolerance_rad=tol, capture_gripper_m=grip, urdf_sha256=sha(urdf_bytes),
                   swept_radius_m=radius, scan_self_intervals=intervals, camera_K=K, camera_frame=OPTICAL,
                   measurement_sha256=measure_sha, generated_by_sha256=ev['tool_sha256'],
                   camera_tf_scope='height_pitch_roll_only', camera_yaw_xy_verified=False, **flags)  # Lv3 L3-06 C2
    profile['measurement_quality'] = dict(tolerances=dict(TOL), joint_spread_rad=spread,
                                         fk_vs_tf=fk_rows, floor=floor_rows,
                                         scan_alignment=ev.get('scan_alignment'))
    profile['target_roi'] = list(data['roi'])
    profile['scene_check_mode'] = ev['scene_check_mode']
    from orbit_r6_rig import R6Rig
    R6Rig(urdf, profile)  # same validation the recorder applies
    return profile, ev


def parse_roi(value):
    try:
        roi = tuple(map(int, value.split(',')))
    except ValueError:
        raise argparse.ArgumentTypeError('ROI에는 X,Y,W,H 대신 뷰어가 출력한 실제 숫자 4개를 넣으세요.') from None
    if len(roi) != 4 or min(roi[:2]) < 0 or min(roi[2:]) <= 0:
        raise argparse.ArgumentTypeError('ROI는 x,y,w,h 정수 4개이며 x,y >= 0, w,h > 0이어야 합니다.')
    # Lv3 CAMERA-640x360-01 C2: the 640x480 bound is gone; measure/build check the ROI against the real image size
    # (roi_target: 'ROI outside image', fail-closed) so 640x360 works and nothing outside the frame is accepted.
    return roi


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest='cmd', required=True)
    m = sub.add_parser('measure'); m.add_argument('--out', required=True)
    m.add_argument('--roi', required=True, type=parse_roi)
    m.add_argument('--seconds', type=float, default=8.); m.add_argument('--frames', type=int, default=5)
    b = sub.add_parser('build'); b.add_argument('measure_dir'); b.add_argument('--urdf', required=True)
    b.add_argument('--poses', default='~/arm_poses.json'); b.add_argument('--out', required=True)
    b.add_argument('--repo', default=str(Path(__file__).resolve().parents[2]))
    b.add_argument('--yaw-margin', type=float, default=.15)
    b.add_argument('--require-clear-scene', action='store_true', help='legacy: require lidar-verified empty surroundings (default: operator observed)')
    a = p.parse_args(argv)
    if a.cmd == 'measure':
        if len(a.roi) != 4 or not 3 <= a.seconds <= 30 or not 3 <= a.frames <= 10:
            p.error('roi x,y,w,h; seconds 3..30; frames 3..10')
        return measure(a.out, a.roi, a.seconds, a.frames)
    if not 0 < a.yaw_margin <= math.radians(10):
        p.error('yaw margin (0, 10 deg]')
    out = Path(a.out).expanduser()
    if out.exists():
        p.error('output exists; use a new path')
    try:
        profile, ev = build(a.measure_dir, a.urdf, a.poses, a.repo, yaw_margin=a.yaw_margin, require_clear_scene=a.require_clear_scene)
    except (OSError, ValueError, KeyError) as exc:  # e.g. Pi without meshes/URDF: refuse, write nothing
        print(json.dumps(dict(event='build_refused', error=repr(exc), profile=None), ensure_ascii=False))
        return 2
    if profile:
        data = json.dumps(profile, indent=1, allow_nan=False).encode(); out.write_bytes(data)
        ev['profile_sha256'] = sha(data)
    Path(str(out) + '.evidence.json').write_text(json.dumps(ev, indent=1, ensure_ascii=False))
    print(json.dumps(dict(event='build', profile=str(out) if profile else None, profile_sha256=ev.get('profile_sha256'),
                          flags=ev.get('flags'), failures=ev['failures']), ensure_ascii=False))
    return 0 if profile else 2


if __name__ == '__main__':
    raise SystemExit(main())
