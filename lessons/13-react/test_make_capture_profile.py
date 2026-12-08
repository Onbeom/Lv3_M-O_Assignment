"""make_capture_profile: synthetic measurements from the nominal URDF (no ROS, no robot)."""
import inspect
import json
import math
import shutil
import tempfile
import unittest
from pathlib import Path

import numpy as np

import capture_limits as CL
import capture_limits_v2 as CL2
import make_capture_profile as M
from arm_frames import PROFILE, motor
from nominal_urdf_fk import Tree, rotation
from orbit_r6_rig import R6Rig, scan_points

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
URDF = REPO / 'artifacts/r6_nominal_v1/robot.urdf'
OFF = [.7563, .0245, .6243, .0276]
K = [615., 0., 320., 0., 615., 240., 0., 0., 1.]
ARM = ('joint1', 'joint2', 'joint3', 'joint4')
TARGET = np.array([-.04, .50, .06])   # pose B-left: product beside the robot (distance_table_v1 d=.50)
NBEAM = 360


def cam_tf(q, grip=.01):
    return Tree(str(URDF)).transform('camera_color_optical_frame', dict(zip(ARM, q), gripper_left_joint=grip, gripper_right_joint=grip), root='base_footprint')


def depth_image(tf, tilt_deg=0., target=TARGET, roi_half=10):
    """Floor z=0 (robot top plate z=.104 for x<.14) seen through tf; target ROI at constant depth."""
    tf = np.array(tf, float)
    if tilt_deg:
        tf[:3, :3] = rotation([0, 1, 0], math.radians(tilt_deg)) @ tf[:3, :3]
    k = np.array(K).reshape(3, 3); h, w = 480, 640
    vv, uu = np.mgrid[0:h, 0:w]
    rays = np.linalg.solve(k, np.stack([uu.ravel(), vv.ravel(), np.ones(h * w)])).T  # optical, z=1
    world = rays @ tf[:3, :3].T; o = tf[:3, 3]
    with np.errstate(divide='ignore', invalid='ignore'):
        s = -o[2] / world[:, 2]
        hit = o + s[:, None] * world
        s_top = (.104 - o[2]) / world[:, 2]
        top = o + s_top[:, None] * world
    use_top = (s_top > 0) & (top[:, 0] < .14) & (np.abs(top[:, 1]) < .14)
    z = np.where(use_top, s_top, np.where(s > 0, s, np.nan))
    d = np.nan_to_num(z * 1000, nan=0).reshape(h, w)
    p = np.linalg.solve(np.array(tf)[:3, :3], target - np.array(tf)[:3, 3]); uv = k @ p; u, v = (uv[:2] / uv[2]).astype(int)
    d[v - roi_half:v + roi_half, u - roi_half:u + roi_half] = p[2] * 1000
    return np.clip(d, 0, 65535).astype(np.uint16), [int(u - roi_half), int(v - roi_half), 2 * roi_half, 2 * roi_half]


def scan(extra=()):
    r = ['inf'] * NBEAM
    for i in range(-2, 3):
        r[i % NBEAM] = .16          # rear support: beams around +-pi (wrap-around)
    for i in range(208, 211):
        r[i] = .14                 # front-left post, +28..+30 deg
    for i, val in extra:
        r[i] = val
    return dict(stamp=0., frame_id='base_scan', angle_min=-math.pi, angle_increment=2 * math.pi / NBEAM, range_min=.12, range_max=3.5, ranges=r)


def write(d, q_logical=CL2.B_LEFT_LOGICAL, offsets_pi=OFF, tf_offsets=None, tilt=0., moving=0., scans=None, odom_v=0.,
          publications=0, target=TARGET, grip=.01):
    d = Path(d); d.mkdir(parents=True, exist_ok=True)
    raw = motor(list(q_logical), OFF)
    tf_q = list(q_logical) if tf_offsets is None else [a - b for a, b in zip(raw, tf_offsets)]
    tf = cam_tf(tf_q, grip)
    frames = []
    for i in range(4):
        dep, roi = depth_image(tf, tilt, target)
        np.save(d / ('depth_%d.npy' % i), dep)
        frames.append(dict(stamp=float(i), frame_id='camera_color_optical_frame', depth_frame_id='camera_color_optical_frame',
                           depth_file='depth_%d.npy' % i, depth_sha256=M.sha((d / ('depth_%d.npy' % i)).read_bytes()),
                           depth_encoding='16UC1', K=K, joints=dict(zip(ARM, raw), gripper_left_joint=grip), joints_stamp=float(i),
                           tf_base_optical=tf.tolist()))
    joints = [dict(stamp=i * .1, raw=[r + (moving * i / 30 if j == 1 else 0) for j, r in enumerate(raw)], gripper=grip) for i in range(30)]
    tbs = Tree(str(URDF)).transform('base_scan', {}, root='base_footprint').tolist()
    data = dict(schema=M.SCHEMA_MEASURE, roi=roi, arm_status=dict(offsets=offsets_pi, limits_profile=PROFILE, limits_frame='logical_urdf',
                joint_state_frame='raw_motor', auto_home=False, orbit_ready=False),
                camera_info=[dict(K=K, width=640, height=480, frame_id='camera_color_optical_frame')], frames=frames, joints=joints,
                scans=scans if scans is not None else [scan() for _ in range(25)], odom=[dict(stamp=i, v=odom_v, w=0.) for i in range(15)],
                tf_base_scan=tbs, actuator_publications=publications, cleanup_errors=[])
    (d / 'measure.json').write_text(json.dumps(data))
    poses = d.parent / 'arm_poses.json'
    poses.write_text(json.dumps(dict(_j1_front=OFF[0], _offsets=OFF[1:])))
    return d, poses


class T(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())

    def tearDown(self):
        shutil.rmtree(self.tmp)

    def run_build(self, **kw):
        require_clear_scene = kw.pop('require_clear_scene', True)
        d, poses = write(self.tmp / 'm', **kw)
        return M.build(d, str(URDF), poses, str(REPO), require_clear_scene=require_clear_scene)

    def test_operator_scene_keeps_near_wall_and_invalid_scan_as_diagnostics(self):
        scans = [scan([(90, .2), (100, 0.), (200, .9)]) for _ in range(25)]
        p, ev = self.run_build(scans=scans, require_clear_scene=False)
        self.assertIsNotNone(p, ev['failures'])
        self.assertEqual(p['scene_check_mode'], 'operator_observed')
        self.assertFalse(p['scan_self_intervals_verified'])
        self.assertFalse(p['single_target_scene_verified'])
        self.assertTrue(p['target_measurement_verified'])
        self.assertEqual(p['scan_self_intervals'], [])
        self.assertTrue(ev['scene_diagnostics'])
        R6Rig(str(URDF), p)

    def test_operator_scene_does_not_bypass_motion_or_missing_target(self):
        p, ev = self.run_build(moving=.02, require_clear_scene=False)
        self.assertIsNone(p)
        self.assertIn('arm moved during measurement', ev['failures'])

    def test_ok_profile_loads_in_recorder(self):
        p, ev = self.run_build()
        self.assertIsNotNone(p, ev['failures'])
        self.assertEqual(p['schema'], 'r6_orbit_capture_v5')
        self.assertTrue(all(ev['flags'].values()))
        rig = R6Rig(str(URDF), p)
        self.assertAlmostEqual(p['swept_radius_m'], .2744, places=3)   # pose B-left (read3 was .2677); R cond .2744+.117=.391 <= .48
        self.assertTrue(p['joint1_logical_range'][0] < p['capture_pose_logical'][0] < p['joint1_logical_range'][1])
        self.assertEqual(rig.capture_contract.limits, CL2.LIM_CAPTURE_V2); self.assertEqual(p["schema"], "r6_orbit_capture_v5")
        self.assertLess(ev['fk_vs_tf'][0]['trans_err_m'], 1e-9)
        self.assertLess(max(r['tilt_deg'] for r in ev['floor']), .1)
        # wrap-around rear interval split in two; front-left post masked
        iv = p['scan_self_intervals']
        self.assertTrue(any(lo <= -math.pi + 1e-6 for lo, *_ in iv) and any(hi >= math.pi - math.radians(1) for _, hi, *_ in iv))
        self.assertTrue(any(lo < math.radians(29) < hi for lo, hi, *_ in iv))

    def test_masked_scan_passes_recorder_scan_points(self):
        p, ev = self.run_build()
        data = json.loads((self.tmp / 'm/measure.json').read_text())
        s = data['scans'][0]

        class Msg:
            pass
        msg = Msg(); msg.ranges = [math.inf if r == 'inf' else r for r in s['ranges']]
        for k in ('angle_min', 'angle_increment', 'range_min', 'range_max'):
            setattr(msg, k, s[k])
        pts = scan_points(msg, data['tf_base_scan'], p)
        self.assertEqual(len(pts), 0)

    def test_offsets_mismatch_refuses(self):
        p, ev = self.run_build(offsets_pi=[OFF[0], OFF[1], OFF[2] + .01, OFF[3]])
        self.assertIsNone(p); self.assertFalse(ev['flags']['calibration_verified'])

    def test_double_corrected_rsp_tf_refuses(self):
        p, ev = self.run_build(tf_offsets=[2 * o for o in OFF])
        self.assertIsNone(p); self.assertFalse(ev['flags']['motor_to_urdf_verified'])

    def test_tilted_camera_refuses(self):
        p, ev = self.run_build(tilt=8.)
        self.assertIsNone(p); self.assertFalse(ev['flags']['camera_tf_verified'])

    def test_user_approved_measurement_tolerances(self):
        p, ev = self.run_build(tilt=4.97, moving=.00307)
        self.assertIsNotNone(p, ev['failures'])
        self.assertEqual(p['measurement_quality']['tolerances']['fk_rot_deg'], 1.)
        self.assertEqual(p['measurement_quality']['tolerances']['floor_tilt_deg'], 6.)
        self.assertAlmostEqual(p['measurement_quality']['tolerances']['joint_spread_rad'], .005)

    def test_varying_beam_counts_align_by_angle(self):
        scans = []
        for i in range(25):
            n = (399, 400, 401)[i % 3]
            s = scan(); s['angle_increment'] = 2 * math.pi / n
            a = -math.pi + np.arange(n) * s['angle_increment']
            s['ranges'] = [.16 if abs(x) > math.radians(177) else 'inf' for x in a]
            scans.append(s)
        p, ev = self.run_build(scans=scans)
        self.assertIsNotNone(p, ev['failures'])
        self.assertEqual(ev['scan_alignment']['original_beam_counts'], [399, 400, 401])
        self.assertEqual(ev['scan_alignment']['grid_beams'], 400)

    def test_alignment_preserves_narrow_near_return(self):
        s = scan([(91, .09)])
        t = scan(); t['ranges'] = ['inf'] * 399; t['angle_increment'] = 2 * math.pi / 399
        aligned = M.align_scans([s, t])
        self.assertLessEqual(M.ranges_array(aligned[0]).min(), .09)

    def test_roi_placeholder_and_invalid_rectangles_refuse(self):
        import argparse
        for value in ('X,Y,W,H', '1,2,0,4', '-1,2,3,4'):
            with self.assertRaises(argparse.ArgumentTypeError):
                M.parse_roi(value)
        self.assertEqual(M.parse_roi('310,150,50,80'), (310,150,50,80))
        # Lv3 CAMERA-640x360-01 C2: the image bound moved from parse_roi (fixed 640x480) to roi_target (real image)
        self.assertEqual(M.parse_roi('600,400,100,100'), (600,400,100,100))
        k = [454.39, 0, 323.27, 0, 454.26, 183.85, 0, 0, 1]
        for shape, roi in (((360, 640), (600, 300, 100, 100)), ((360, 640), (10, 300, 50, 80)), ((480, 640), (600, 400, 100, 100))):
            with self.assertRaisesRegex(ValueError, 'ROI outside image'):
                M.roi_target(np.full(shape, 500, np.uint16), k, np.eye(4), '16UC1', roi)
        M.roi_target(np.full((480, 640), 500, np.uint16), k, np.eye(4), '16UC1', (10, 300, 50, 80))   # inside 640x480

    def test_arm_moving_refuses(self):
        p, ev = self.run_build(moving=.01)
        self.assertIsNone(p); self.assertIn('arm moved during measurement', ev['failures'])

    def test_base_moving_refuses(self):
        p, ev = self.run_build(odom_v=.02)
        self.assertIsNone(p); self.assertIn('base not observed still', ev['failures'])

    def test_other_object_in_orbit_area_refuses(self):
        p, ev = self.run_build(scans=[scan([(200, .9)]) for _ in range(25)])
        self.assertIsNone(p); self.assertFalse(ev['flags']['single_target_scene_verified'])

    def test_flickering_near_return_refuses(self):
        scans = [scan([(90, .2)] if i < 2 else []) for i in range(25)]
        p, ev = self.run_build(scans=scans)
        self.assertIsNone(p); self.assertFalse(ev['flags']['scan_self_intervals_verified'])

    def test_too_close_return_refuses(self):
        p, ev = self.run_build(scans=[scan([(100, .05)]) for _ in range(25)])
        self.assertIsNone(p); self.assertFalse(ev['flags']['scan_self_intervals_verified'])

    def test_target_inside_body_clearance_refuses(self):
        p, ev = self.run_build(target=np.array([.24, .05, .11]))
        self.assertIsNone(p)

    def test_publications_refuse(self):
        p, ev = self.run_build(publications=1)
        self.assertIsNone(p)

    def test_tampered_depth_raises(self):
        d, poses = write(self.tmp / 'm')
        a = np.load(d / 'depth_0.npy'); a[0, 0] += 1; np.save(d / 'depth_0.npy', a)
        with self.assertRaises(ValueError):
            M.build(d, str(URDF), poses, str(REPO))

    def test_cli_writes_profile_and_never_overwrites(self):
        d, poses = write(self.tmp / 'm'); out = self.tmp / 'profile.json'
        args = ['build', str(d), '--urdf', str(URDF), '--poses', str(poses), '--out', str(out)]
        self.assertEqual(M.main(args), 0)
        ev = json.loads(Path(str(out) + '.evidence.json').read_text())
        self.assertEqual(ev['profile_sha256'], M.sha(out.read_bytes()))
        with self.assertRaises(SystemExit):
            M.main(args)

    def test_profile_records_partial_camera_tf_scope(self):  # Lv3 L3-06 C2
        p, ev = self.run_build()
        self.assertEqual(p['camera_tf_scope'], 'height_pitch_roll_only')
        self.assertIs(p['camera_yaw_xy_verified'], False)

    def test_build_without_meshes_refuses_and_writes_nothing(self):  # Lv3 L3-06 (iii): Pi has no meshes
        d, poses = write(self.tmp / 'm'); out = self.tmp / 'profile.json'; empty = self.tmp / 'no_repo'; empty.mkdir()
        rc = M.main(['build', str(d), '--urdf', str(URDF), '--poses', str(poses), '--out', str(out), '--repo', str(empty)])
        self.assertEqual(rc, 2)
        self.assertFalse(out.exists()); self.assertFalse(Path(str(out) + '.evidence.json').exists())
        rc = M.main(['build', str(d), '--urdf', str(self.tmp / 'missing.urdf'), '--poses', str(poses), '--out', str(out)])
        self.assertEqual(rc, 2); self.assertFalse(out.exists())

    def test_measure_is_subscribe_only(self):
        src = inspect.getsource(M.measure)
        for bad in ('.send(', 'create_publisher', '/cmd_vel', '/robot_task', '/arm_task'):
            self.assertNotIn(bad, src)


if __name__ == '__main__':
    unittest.main()
