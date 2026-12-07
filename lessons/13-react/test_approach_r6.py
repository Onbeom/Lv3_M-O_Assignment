"""L3-24 B/C2/C3: wheel-only approach state machine. Pure, oracle targets only.
Codex VLA-SAFETY-CLAUDE-20261205-01 R1 (world->base), R2 (stale/invalid inputs), R4 (R6 IK independent of ARM_IK_LIM)."""
import ast
import math
from pathlib import Path
import unittest

import approach_r6 as A
import drive_pose_contract as D
from arm_frames import motor
from nominal_urdf_fk import Tree

OFF = [.7563, .0245, .6243, .0276]
RAW = motor(list(D.CENTER_LOGICAL), OFF)
URDF = Path(__file__).resolve().parents[2] / 'artifacts/r6_nominal_v1/robot.urdf'


def cand(x, y=0., z=.05, decision='candidate'):
    return dict(decision=decision, reason='ok', grasp_point_world=[x, y, z], posture='standing', yaw_defined=False,
                candidate_id='c1', grasp_pose_certified=False, frame='map')


def ring(x, y, r=.026, n=12):
    return [[x + r * math.cos(2 * math.pi * k / n), y + r * math.sin(2 * math.pi * k / n)] for k in range(n)]


def obs(now, c=None, **kw):
    if 'target_footprint_xy' not in kw and isinstance(c, dict) and 'grasp_point_world' in c:
        kw['target_footprint_xy'] = ring(*c['grasp_point_world'][:2])
    ct = kw.get('candidate_t', now)
    o = dict(now=now, command_id='cmd1', stop=False, candidate=c, candidate_t=ct, image_age=.1, odom=(0., 0.), odom_age=.1,
             scan_xy=[], scan_age=.1, scan_coverage_ok=True, arm_raw=RAW, arm_offsets=OFF, arm_age=.05, vla_shadow=None,
             base_pose_world=dict(frame='map', x=0., y=0., yaw=0., stamp=ct), target_footprint_t=ct)
    o.update(kw)
    return o


def moved(c_world, pose):
    """Same base-relative scene with the map origin moved: world point = pose * base point."""
    x, y, z = c_world
    co, si = math.cos(pose[2]), math.sin(pose[2])
    return [pose[0] + co * x - si * y, pose[1] + si * x + co * y, z]


def ctl(**kw):
    return A.ApproachController('cmd1', dict(selection='oracle'), 0., oracle_allowed=True, **kw)


class Approach(unittest.TestCase):
    def test_no_arm_output_path(self):
        src = Path(A.__file__).read_text()
        tree = ast.parse(src)
        names = {n.id for n in ast.walk(tree) if isinstance(n, ast.Name)} | {n.attr for n in ast.walk(tree) if isinstance(n, ast.Attribute)}
        for bad in ('joints', 'arm_task', 'pick_task', 'publish', 'send_json', 'cmd_vel', 'grip'):
            self.assertNotIn(bad, names)

    def test_link1_constant_matches_urdf(self):
        t = Tree(str(URDF)).transform('link1', {}, root='base_footprint')
        for a, b in zip(A.LINK1_IN_BASE, t[:3, 3]):
            self.assertAlmostEqual(a, b, places=6)

    def test_speed_caps_and_vla_refused(self):
        with self.assertRaises(ValueError):
            ctl(vla_drive_approved=True)
        with self.assertRaises(ValueError):
            ctl(max_vx=.09)
        c = ctl()
        r = c.step(obs(.1, cand(.6, .3)))
        self.assertEqual(r['kind'], 'twist')
        self.assertLessEqual(abs(r['vx']), .08); self.assertLessEqual(abs(r['wz']), .20)
        r = c.step(obs(.2, cand(.6, 0.)))
        self.assertLessEqual(r['vx'], .08)

    def test_vla_shadow_never_commanded(self):
        c = ctl()
        r = c.step(obs(.1, None, vla_shadow=(.5, 1.0)))
        self.assertEqual((r['vx'], r['wz']), (0., 0.))
        self.assertEqual(len(c.shadow), 1)

    def test_target_selection(self):
        self.assertEqual(A.ApproachController('cmd1', dict(selection='oracle'), 0.).step(obs(.1, cand(.4)))['reason'], 'oracle_target_not_allowed')
        self.assertEqual(A.ApproachController('cmd1', dict(selection=None), 0.).step(obs(.1, cand(.4)))['reason'], 'target_selection_hold')
        self.assertEqual(A.ApproachController('cmd1', None, 0.).step(obs(.1, cand(.4)))['reason'], 'target_selection_hold')

    def test_stop_conditions(self):
        cases = {
            'stop_requested': dict(stop=True),
            'superseded_by_new_command': dict(command_id='cmd2'),
            'image_stale': dict(image_age=.6),
            'odom_stale': dict(odom_age=.6),
            'scan_stale': dict(scan_age=.6),
            'arm_left_drive_pose': dict(arm_raw=motor([c + (.031 if i == 2 else 0) for i, c in enumerate(D.CENTER_LOGICAL)], OFF)),
        }
        for reason, over in cases.items():
            self.assertEqual(ctl().step(obs(.1, cand(.4), **over))['reason'], reason, reason)
        self.assertEqual(ctl().step(obs(61., cand(.4)))['reason'], 'timeout')
        self.assertEqual(ctl().step(obs(.1, cand(.4), scan_xy=None))['reason'], 'scan_stale')

    def test_perception_hold_and_lost(self):
        self.assertEqual(ctl().step(obs(.1, cand(.4, decision='hold')))['reason'], 'perception_hold')
        c = ctl()
        self.assertEqual(c.step(obs(.5, cand(.4, decision='reobserve')))['kind'], 'twist')
        self.assertEqual(c.step(obs(1.1, None))['reason'], 'target_lost')

    def test_c2_obstacle_scan_standoff(self):
        r = ctl().step(obs(.1, cand(.45), scan_xy=[[A.BASE_FRONT_X + .10, .05]]))
        self.assertEqual(r['reason'], 'obstacle_ahead')
        # target's own points are excluded; nearby obstacle outside the corridor ignored
        r = ctl().step(obs(.1, cand(.45), scan_xy=[[.45, .02], [.2, .5]]))
        self.assertEqual(r['kind'], 'twist')
        r = ctl().step(obs(.1, cand(A.BASE_FRONT_X + .09)))
        self.assertEqual(r['reason'], 'standoff_violation')
        # D2: the target's own cluster is excluded, but a point .06 m beside it is an obstacle
        r = ctl().step(obs(.1, cand(.20), scan_xy=ring(.20, 0., n=8)))
        self.assertNotEqual(r.get('reason'), 'obstacle_ahead')
        r = ctl().step(obs(.1, cand(.20), scan_xy=[[.20, .026 + .06]]))
        self.assertEqual(r['reason'], 'obstacle_ahead')
        # D2 fail-closed: no cluster -> nothing excluded (target's own points become obstacles), and no approach
        r = ctl().step(obs(.1, cand(.20), scan_xy=ring(.20, 0., n=8), target_footprint_xy=None))
        self.assertEqual(r['reason'], 'obstacle_ahead')
        self.assertEqual(ctl().step(obs(.1, cand(.40), target_footprint_xy=None))['reason'], 'target_footprint_missing')
        self.assertEqual(ctl().step(obs(.1, cand(.40), target_footprint_xy=[[.4, 0], [.41, 0]]))['reason'], 'target_footprint_missing')
        # rotation needed with something inside the rotation radius
        r = ctl().step(obs(.1, cand(.4, .3), scan_xy=[[-.2, .1]]))
        self.assertEqual(r['reason'], 'obstacle_in_rotation_radius')

    def test_d1_lying_170mm_along_x_stops_on_target_clearance(self):
        gx = A.BASE_FRONT_X + A.STANDOFF_MIN_M + .005             # grasp point passes (1)
        foot = [[gx + dx, dy] for dx in (-.085, 0., .085) for dy in (-.026, .026)]
        c = cand(gx); c['posture'] = 'lying'
        r = ctl().step(obs(.1, c, target_footprint_xy=foot))
        self.assertEqual(r['reason'], 'target_clearance_violation')
        self.assertLess(r['target_clear_m'], A.TARGET_CLEAR_MIN_M)
        # same product across the x axis (short side toward the base) passes (2)
        foot = [[gx + dx, dy] for dx in (-.026, .026) for dy in (-.085, 0., .085)]
        self.assertNotEqual(ctl().step(obs(.1, c, target_footprint_xy=foot)).get('reason'), 'target_clearance_violation')

    def test_hull_distance(self):
        h = A.convex_hull([(0, 0), (1, 0), (1, 1), (0, 1), (.5, .5)])
        self.assertEqual(len(h), 4)
        self.assertEqual(A.hull_distance((.5, .5), h), 0.)
        self.assertAlmostEqual(A.hull_distance((1.3, .5), h), .3)
        self.assertIsNone(A.convex_hull([(0, 0), (1, 1), (2, 2)]))

    def test_arrived_requires_settle_and_newer_observation(self):
        x = .20
        self.assertTrue(A.reachable_nominal([x, 0, .05]))
        c = ctl()
        self.assertEqual(c.step(obs(.1, cand(x), odom=(.03, 0.)))['vx'], 0.)       # still moving -> zero, no arrival
        self.assertEqual(c.step(obs(.2, cand(x)))['kind'], 'twist')                 # settle starts
        self.assertEqual(c.step(obs(1.1, cand(x)))['kind'], 'twist')                # < SETTLE_S
        self.assertEqual(c.step(obs(1.3, cand(x), candidate_t=1.15))['kind'], 'twist')  # observation not newer than settle end
        r = c.step(obs(1.4, cand(x), candidate_t=1.35))
        self.assertEqual(r['kind'], 'arrived')
        a = r['approached']
        self.assertEqual(a['within_grasp_range_basis'], 'nominal_urdf_oracle_tf')
        self.assertTrue(a['reachable_nominal']); self.assertFalse(a['grasp_pose_certified']); self.assertFalse(a['yaw_defined'])
        self.assertEqual(c.step(obs(1.5, cand(x)))['reason'], 'already_finished')

    def test_lost_reach_resets_settle(self):
        c = ctl()
        c.step(obs(.2, cand(.20)))
        c.step(obs(1.3, cand(.40)))                  # out of reach -> drives again, settle reset
        self.assertIsNone(c.settle_since)

    def test_unreachable_never_arrives(self):
        c = ctl()
        for k in range(1, 40):
            r = c.step(obs(k * .25, cand(.20, 0., .20)))     # too high for R6 nominal IK
            self.assertNotEqual(r['kind'], 'arrived')
            if r['kind'] == 'stop':
                break

    # ---- Codex R1: world -> base ----
    def test_r1_translated_or_rotated_map_gives_same_intent(self):
        for xb in (.20, .45):
            base = ctl().step(obs(.1, cand(xb, .05)))
            for pose in ((1., 0., 0.), (1., -2., math.pi / 2), (-3., .5, -2.5)):
                gw = moved([xb, .05, .05], pose)
                c = cand(*gw)
                o = obs(.1, c, base_pose_world=dict(frame='map', x=pose[0], y=pose[1], yaw=pose[2], stamp=.1),
                        target_footprint_xy=ring(xb, .05))
                r = ctl().step(o)
                self.assertEqual(r['kind'], base['kind'], (xb, pose))
                for k in ('vx', 'wz'):
                    if k in base:
                        self.assertAlmostEqual(r[k], base[k], places=9)
        # codex counterexample: base-relative x=.20 must not drive forward when the map origin moves +1 m
        o = obs(.1, cand(1.20), base_pose_world=dict(frame='map', x=1., y=0., yaw=0., stamp=.1), target_footprint_xy=ring(.20, 0.))
        self.assertEqual(ctl().step(o)['vx'], 0.)

    def test_r1_frame_and_tf_fail_closed(self):
        c = cand(.45); c.pop('frame')
        self.assertEqual(ctl().step(obs(.1, c))['reason'], 'candidate_frame_mismatch')
        c = cand(.45); c['frame'] = 'odom'
        self.assertEqual(ctl().step(obs(.1, c))['reason'], 'candidate_frame_mismatch')
        for bad in (None, {}, dict(frame='map', x=0., y=0., yaw=math.nan, stamp=.1), dict(frame='map', x=0., y=0., yaw=0.)):
            self.assertEqual(ctl().step(obs(.1, cand(.45), base_pose_world=bad))['reason'], 'tf_missing', bad)
        self.assertEqual(ctl().step(obs(.1, cand(.45), base_pose_world=dict(frame='map', x=0., y=0., yaw=0., stamp=.05)))['reason'],
                         'tf_not_synchronised')
        self.assertEqual(ctl().step(obs(.1, cand(.45), target_footprint_t=.0))['reason'], 'target_footprint_not_synchronised')

    def test_r1_arrival_reports_base_point(self):
        c = ctl(); pose = dict(frame='map', x=2., y=1., yaw=math.pi, stamp=0.)
        gw = moved([.20, 0., .05], (2., 1., math.pi))
        r = None
        for t, ct in ((.2, .2), (1.1, 1.1), (1.3, 1.25)):
            pose = dict(pose, stamp=ct)
            r = c.step(obs(t, cand(*gw), candidate_t=ct, base_pose_world=pose, target_footprint_xy=ring(.20, 0.)))
        self.assertEqual(r['kind'], 'arrived')
        self.assertAlmostEqual(r['approached']['grasp_point_base'][0], .20, places=5)
        self.assertEqual(r['approached']['grasp_point_world'], gw)

    # ---- Codex R2: invalid / stale inputs ----
    def test_r2_codex_counterexamples_stop(self):
        self.assertEqual(ctl().step(obs(.1, cand(.6), scan_xy=[[math.nan, 0]]))['reason'], 'scan_invalid')
        self.assertEqual(ctl().step(obs(.1, cand(.6), scan_xy=[[.3, math.inf]]))['reason'], 'scan_invalid')
        self.assertEqual(ctl().step(obs(20., cand(.6), candidate_t=-100.))['reason'], 'candidate_stale')
        self.assertEqual(ctl().step(obs(math.nan, cand(.6)))['reason'], 'clock_invalid')
        self.assertEqual(ctl().step(obs(.1, cand(.6), candidate_t=.2))['reason'], 'candidate_stale')        # future
        self.assertEqual(ctl().step(obs(.1, cand(.6), candidate_t=math.nan))['reason'], 'candidate_time_invalid')

    def test_r2_empty_scan_needs_coverage_and_arm_age(self):
        self.assertEqual(ctl().step(obs(.1, cand(.6), scan_coverage_ok=None))['reason'], 'scan_coverage_unknown')
        self.assertEqual(ctl().step(obs(.1, cand(.6), scan_coverage_ok=1))['reason'], 'scan_coverage_unknown')
        self.assertEqual(ctl().step(obs(.1, cand(.6)))['kind'], 'twist')
        for bad in (None, .6, -.1, math.nan):
            self.assertEqual(ctl().step(obs(.1, cand(.6), arm_age=bad))['reason'], 'arm_measurement_stale')
        self.assertEqual(ctl().step(obs(.1, cand(.6), odom=(math.nan, 0.)))['reason'], 'odom_invalid')

    def test_r2_clock_and_candidate_generation(self):
        c = ctl()
        self.assertEqual(c.step(obs(.5, cand(.6)))['kind'], 'twist')
        self.assertEqual(c.step(obs(.4, cand(.6)))['reason'], 'clock_regressed')
        c = ctl()
        c.step(obs(.5, cand(.6)))
        self.assertEqual(c.step(obs(.6, cand(.6), candidate_t=.3))['reason'], 'candidate_out_of_order')
        # the same old candidate repeated never refreshes the lost timer
        c = ctl(); c.step(obs(.5, cand(.6), candidate_t=.5))
        r = None
        for t in (.6, .8, .95):
            r = c.step(obs(t, cand(.6), candidate_t=.5))
        self.assertEqual(r['kind'], 'twist')
        self.assertEqual(c.step(obs(1.05, cand(.6), candidate_t=.5))['reason'], 'candidate_stale')

    # ---- Codex R4: R6 IK independent of the global ARM_IK_LIM ----
    def test_r4_reachable_independent_of_environment(self):
        import arm_ik
        pts = [[.20, 0, .20]] + [[x / 100, y / 100, z / 100] for x in range(8, 42, 3) for y in (-15, 0, 12) for z in (-5, 2, 10, 20)]
        old = arm_ik.LIM
        try:
            arm_ik.LIM = arm_ik.LIM_R6
            r6 = [A.reachable_nominal(p) for p in pts]
            arm_ik.LIM = arm_ik.LIM_CLASSIC
            cl = [A.reachable_nominal(p) for p in pts]
        finally:
            arm_ik.LIM = old
        self.assertEqual(r6, cl)
        self.assertFalse(r6[0])                 # Codex point [.20,0,.20]: R6 False even under classic
        self.assertTrue(any(r6))

    def test_reachable_nominal_invalid(self):
        for bad in (None, [1, 2], [math.nan, 0, 0], 'x'):
            self.assertFalse(A.reachable_nominal(bad))


if __name__ == '__main__':
    unittest.main()
