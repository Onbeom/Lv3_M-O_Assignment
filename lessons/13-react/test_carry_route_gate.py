"""Counterexample tests for carry_route_gate / carry_planner (Lv3 L3-45 Q3 C). Pure, no ROS."""
import math
import unittest

import carry_evidence_v3 as E3
import carry_planner as P
import carry_route_gate as G
import carry_rules_v2 as C

CT = dict(time_sync='a', camera_extrinsic='b', floor_model='c', grid_res=.025, grid_origin='0', outline_contract='E1v2p')
NAN = float('nan')
YAW = math.radians(1.)


def cells(x0, x1, y0, y1):
    return {(i, j) for i in range(round(x0 / .025), round(x1 / .025)) for j in range(round(y0 / .025), round(y1 / .025))}


def beams(hits=(), free=()):
    b = [dict(az_deg=a, valid=True, free=[], hit=None) for a in range(-180, 180)]
    b[180]['free'] = list(free)
    for k, h in enumerate(hits): b[100 + k % 150]['hit'] = h if b[100 + k % 150]['hit'] is None else b[100 + k % 150]['hit']
    return b


def line(x0, x1, y=0., yaw=0., n=None):
    n = n or math.ceil(abs(x1 - x0) / .05); return [(x0 + (x1 - x0) * i / n, y, yaw) for i in range(n + 1)]


class Base(unittest.TestCase):
    def setUp(self):
        self.ev = E3.EvidenceMapV3('r', CT); self.t = 10.
        self.see(cells(-.7, 2., -.7, .7)); self.scan(); self.g = G.CarryGate(self.ev)

    def see(self, cs, unc=.01, yaw=YAW, slant=.5): self.ev.set_heading_unc(self.t, yaw); self.ev.camera_floor([(c, slant) for c in cs], self.t, 'r', True, True, CT, unc)
    def scan(self, hits=(), free=()): self.ev.lidar_scan(self.t, list(hits), list(free), True, True)
    def auth(self, path, cur=None, **k): return self.g.authorize(path, cur or path[0], self.t, .01, CT, **dict(dict(yaw_unc=YAW), **k))

    def tick(self, pose, dt=.1, unc=.01, ct=CT):
        self.t += dt; self.scan(); return self.g.tick(pose, self.t, unc, ct, yaw_unc=YAW)

    def settle(self, pose, n=3):
        for _ in range(n): r = self.tick(pose)
        return r

    def stops(self, reason, f, *a, **k):
        with self.assertRaises(C.StopOperation) as e: f(*a, **k)
        self.assertEqual(e.exception.reason, reason)


class Authorize(Base):
    def test_seen_path_allowed_and_token_binds_the_exact_path(self):
        p = line(0, 1.); r = self.auth(p); self.assertTrue(r['allowed'])
        self.assertTrue(r['token'].matches(p)); q = list(p); q[3] = (q[3][0], .001, 0.); self.assertFalse(r['token'].matches(q))

    def test_one_unseen_cell_under_the_outline_refuses(self):
        for c in [(20, 0), (20, 6), (20, -7), (-8, 0)]:            # centre, sides, rear of the start pose
            ev = self.ev.seen.pop(c); r = self.auth(line(0, 1.)); self.assertFalse(r['allowed'], c)
            self.assertEqual(r['reason'], 'outline_not_seen_clear'); self.assertIsNone(self.g.token); self.ev.seen[c] = ev

    def test_tolerated_deviation_stays_inside_checked_cells(self):
        p = line(0, .6); r = self.auth(p); need = G.swept_cells(self.g.poly, p, r['token'].inflation)
        for dy in (-G.TRACK_TOL_M, G.TRACK_TOL_M):
            for dh in (-G.HEADING_TOL_RAD, G.HEADING_TOL_RAD):
                for u in (-.0141, .0141):                         # obs .01 + current .01, both axes
                    for x in (0., .13, .6): self.assertLessEqual(G.outline_cells(self.g.poly, (x + u, dy + u, dh), 0.), need)

    def test_camera_object_lidar_reserved_and_far_cells_refuse(self):
        self.scan(hits=[(20, 0)]); self.assertFalse(self.auth(line(0, 1.))['allowed'])
        self.setUp(); self.ev.reserved['x'] = {(20, 0)}; self.assertFalse(self.auth(line(0, 1.))['allowed'])
        self.setUp(); self.ev.blocked[(20, 0)] = 1.; self.assertFalse(self.auth(line(0, 1.))['allowed'])

    def test_bad_paths(self):
        for p, why in [([], 'path_too_short'), ([(0, 0, 0)], 'path_too_short'), ([(0, 0, 0), (NAN, 0, 0)], 'pose_invalid'),
                       ([(0, 0, 0), (.5, 0, 0)], 'path_sparse'), ([(0, 0, 0), (0, 0, 1.)], 'path_sparse'),
                       (line(0, -.3), 'reverse_while_holding'), ([(0, 0, 0), (0, .05, 0)], 'path_not_along_heading')]:
            r = self.g.authorize(p, (0., 0., 0.), self.t, .01, CT, yaw_unc=YAW); self.assertFalse(r['allowed']); self.assertEqual(r['reason'], why)
        self.assertEqual(self.auth(line(0, 1.), cur=(0., .05, 0.))['reason'], 'path_not_from_current_pose')

    def test_pre_pick_answer_is_never_drivable(self):
        item = cells(.2, .3, -.05, .05)
        for c in item: self.ev.seen.pop(c)
        self.assertFalse(self.auth(line(0, 1.))['allowed']); r = self.auth(line(0, 1.), allow_missing=item)
        self.assertTrue(r['allowed']); self.assertIsNone(r['token']); self.t += .1
        self.stops('no_authorised_path', self.g.tick, (0., 0., 0.), self.t, .01, CT, yaw_unc=YAW)

    def test_evidence_failures_latch(self):
        self.stops('evidence_contract_changed', self.g.authorize, line(0, 1.), (0., 0., 0.), self.t, .01, dict(CT, camera_extrinsic='z'), yaw_unc=YAW)
        self.setUp(); self.t += 1.; self.stops('lidar_scan_stale', self.auth, line(0, 1.))
        self.setUp(); self.stops('pose_uncertainty_unknown', self.g.authorize, line(0, 1.), (0., 0., 0.), self.t, None, CT, yaw_unc=YAW)

    def test_outline_file_is_bound(self):
        import tempfile, pathlib
        f = pathlib.Path(tempfile.mkdtemp()) / 'e.json'; f.write_bytes(G.ENVELOPE_PATH.read_bytes() + b' ')
        with self.assertRaises(ValueError): G.load_outline(f)


class Tick(Base):
    def test_follow_to_arrival(self):
        self.auth(line(0, .4)); x = 0.; r = None
        while x < .4: x = min(.4, x + .008); r = self.tick((x, .02, 0.))
        self.assertEqual(r['state'], 'arrived')

    def test_cross_track_stops_and_is_latched(self):
        self.auth(line(0, 1.)); self.assertEqual(self.tick((.05, .029, 0.))['state'], 'ok')
        self.stops('cross_track', self.tick, (.06, .031, 0.)); self.stops('cross_track', self.tick, (.06, 0., 0.))
        self.stops('cross_track', self.auth, line(0, 1.))

    def test_heading_nan_gap_jump_time_uncertainty(self):
        for why, kw in [('heading', dict(pose=(.01, 0., math.radians(3.5)))), ('pose_invalid', dict(pose=(NAN, 0., 0.))),
                        ('pose_invalid', dict(pose=(0., 0., None))), ('pose_gap', dict(pose=(.01, 0., 0.), dt=.6)), ('pose_jump', dict(pose=(.1, 0., 0.))),
                        ('time_not_increasing', dict(pose=(0., 0., 0.), dt=0.)), ('uncertainty_grew', dict(pose=(0., 0., 0.), unc=.015))]:
            self.setUp(); self.auth(line(0, 1.)); self.stops(why, self.tick, kw.pop('pose'), **kw)

    def test_loop_cannot_be_skipped(self):
        # out and back on parallel lines .02 apart in y: a pose near the late leg while progress is early must not count
        p = line(0, .6) + P.rotation((.6, 0., 0.), math.pi) ; p += [(.6 - .05 * k, 0., math.pi) for k in range(1, 13)]
        self.assertTrue(self.auth(p, cur=(0., 0., 0.))['allowed']); self.tick((.01, 0., 0.))
        self.stops('heading', self.tick, (.02, 0., math.pi))

    def test_wall_is_blocked_then_reroute_or_wait(self):
        self.see(cells(-.7, 2., -1., 1.)); self.scan()                     # wider seen area: the grown outline needs room to pass
        self.auth(line(0, 1.2)); wall = cells(.55, .6, -.1, .1)
        self.t += .1; self.scan(hits=wall); r = self.g.tick((.01, 0., 0.), self.t, .01, CT, yaw_unc=YAW); self.assertEqual(r['state'], 'blocked')
        pl = lambda cc, cur, goal, infl: P.plan_exact(cc, cur, goal, infl, self.g.poly)
        self.settle((.01, 0., 0.))
        a = self.g.resolve_blocked(pl, (.01, 0., 0.), self.t, .01, CT, yaw_unc=YAW); self.assertEqual(a['action'], 'reroute', a)
        self.assertFalse(G.swept_cells(self.g.poly, a['token'].path, a['token'].inflation) & wall)
        full = cells(.55, .6, -.7, .7); self.t += .1; self.scan(hits=full)
        self.assertEqual(self.g.tick((.01, 0., 0.), self.t, .01, CT, yaw_unc=YAW)['state'], 'blocked'); self.settle((.01, 0., 0.))
        self.assertEqual(self.g.resolve_blocked(pl, (.01, 0., 0.), self.t, .01, CT, yaw_unc=YAW)['action'], 'wait')
        self.t += .1; self.scan(hits=(), free=full | wall)                  # seen free again by a later scan
        self.assertEqual(self.g.resolve_blocked(pl, (.01, 0., 0.), self.t, .01, CT, yaw_unc=YAW)['action'], 'reroute')

    def test_detour_outside_seen_cells_is_refused(self):
        self.auth(line(0, 1.2)); self.t += .1; self.scan(hits=cells(.55, .6, -.1, .1)); self.g.tick((.01, 0., 0.), self.t, .01, CT, yaw_unc=YAW)
        self.settle((.01, 0., 0.))
        ask = lambda f: self.g.resolve_blocked(lambda *a: f, (.01, 0., 0.), self.t, .01, CT, yaw_unc=YAW)
        self.assertEqual(ask(line(.01, 1.2)), dict(action='wait', reason='outline_not_seen_clear'))      # same goal, through the wall
        self.assertEqual(ask(line(.01, .4)), dict(action='wait', reason='detour_other_goal'))
        self.assertEqual(ask(None)['action'], 'wait')

    def test_moving_on_while_blocked_stops(self):
        self.auth(line(0, 1.2)); self.ev.lidar_obstacle(cells(.9, .95, -.1, .1), self.t); self.assertEqual(self.tick((.0, 0., 0.))['state'], 'blocked')
        self.tick((.03, 0., 0.)); self.stops('moved_while_blocked', self.tick, (.04, 0., 0.))

    def test_lost_seen_cells_ahead_is_a_latched_stop_not_a_detour(self):
        self.auth(line(0, 1.2)); self.ev.seen.pop((40, 0)); self.stops('remaining_route_not_seen_clear', self.tick, (.0, 0., 0.))


class Planner(Base):
    def test_planned_path_always_passes_the_gate(self):
        infl = self.g.planning_inflation(self.t, .01, CT, YAW)
        for goal in [(1.2, .1, 0.), (.3, .2, math.pi / 2), (1., -.2, math.pi)]:
            p = P.plan(set(self.ev.seen), (0., 0., .07), goal, infl, self.g.poly); self.assertIsNotNone(p)
            self.assertTrue(self.auth(p)['allowed'], goal)

    def test_no_path_through_narrow_seen_band(self):
        self.ev.seen.clear(); self.see(cells(-.7, .5, -.7, .7) | cells(.5, .9, -.175, .175) | cells(.9, 2., -.7, .7))
        self.assertIsNone(P.plan(set(self.ev.seen), (0., 0., 0.), (1.4, 0., 0.), self.g.planning_inflation(self.t, .01, CT, YAW), self.g.poly))


class CodexFix20261207(Base):
    """Codex MISSION-SIM-CLAUDE-20261207-01 R1..R3 and the existing outline-growth R3 (counterexamples)."""
    def test_r1_outline_override_must_be_the_approved_array(self):
        import numpy as np
        ap = G.load_outline()
        for bad in (np.array([[.005, .005], [.005, -.005], [-.005, -.005], [-.005, .005]]), ap * .5, np.where(np.arange(ap.size).reshape(ap.shape) == 0, NAN, ap),
                    np.vstack([ap, ap[:1]]), ap + [[.001, 0.]], 'x', [[1, 2]]):
            with self.assertRaises(ValueError): G.CarryGate(self.ev, outline=bad)
        g = G.CarryGate(self.ev, outline=ap.copy()); self.assertTrue(np.array_equal(g.poly, ap))
        with self.assertRaises(ValueError): g.poly[0, 0] = 0.                            # read-only after loading
        self.assertEqual(self.auth(line(0, .6))['token'].outline_sha, G.ENVELOPE_SHA256)
        with self.assertRaises(ValueError): G.CarryGate(C.EvidenceMap('r', CT))        # v2 map has no heading term

    def test_r1_geometry_check(self):
        import numpy as np
        sq = lambda h, c=(0., 0.): np.array([[c[0] + h, c[1] + h], [c[0] - h, c[1] + h], [c[0] - h, c[1] - h], [c[0] + h, c[1] - h]])
        G.check_outline_geometry(sq(.2))
        for bad in (sq(.05), sq(.2, (.5, 0.)), np.array([[.2, .2], [-.2, .2], [0., 0.05], [-.2, -.2], [.2, -.2]]), sq(.2)[:2], np.array([[NAN, 0], [1, 0], [0, 1]])):
            with self.assertRaises(ValueError): G.check_outline_geometry(bad)

    def test_r2_codex_reverse_on_forward_route_stops(self):
        self.auth(line(0, .6))
        for k in range(1, 61): self.tick((k * .005, 0., 0.))
        self.tick((.296, 0., 0.)); self.tick((.291, 0., 0.))                              # .009 back: inside the noise allowance
        self.stops('reverse_motion', self.tick, (.285, 0., 0.))
        self.stops('reverse_motion', self.tick, (.3, 0., 0.))                             # latched

    def test_r2_slow_creep_back_cannot_add_up(self):
        self.auth(line(0, .6)); x = 0.
        for _ in range(30): x += .006; self.tick((x, 0., 0.))
        with self.assertRaises(C.StopOperation) as e:
            for _ in range(30): x -= .001; self.tick((x, 0., 0.))
        self.assertEqual(e.exception.reason, 'reverse_motion'); self.assertGreater(x, .18 - .012)

    def test_r2_reverse_inside_a_rotation_segment(self):
        p = [(0., 0., 0.)] + P.rotation((0., 0., 0.), math.pi / 2) + [(0., .05 * k, math.pi / 2) for k in range(1, 6)]
        self.assertTrue(self.auth(p)['allowed']); self.tick((0., 0., .02)); self.tick((-.006, 0., .04))
        self.stops('reverse_motion', self.tick, (-.012, 0., .06))                          # cross-track (.03) would not catch it

    def test_r2_forward_with_noise_is_fine(self):
        self.auth(line(0, .4)); x = 0.; r = None; k = 0
        while x < .4: k += 1; x = min(.4, x + .008); r = self.tick((x + (.004 if k % 2 else -.004) * (x < .39), .0, 0.))
        self.assertEqual(r['state'], 'arrived')

    def test_r3_codex_same_xy_reversed_heading_is_refused_and_goal_kept(self):
        self.see(cells(-.7, 2., -1., 1.)); self.scan(); self.auth(line(0, 1.2)); goal = self.g.goal
        self.t += .1; self.scan(hits=cells(.55, .6, -.05, .05)); self.assertEqual(self.g.tick((.01, 0., 0.), self.t, .01, CT, yaw_unc=YAW)['state'], 'blocked')
        self.settle((.01, 0., 0.))
        new = line(.01, 1.2) + P.rotation((1.2, 0., 0.), math.pi)
        r = self.g.resolve_blocked(lambda *a: new, (.01, 0., 0.), self.t, .01, CT, yaw_unc=YAW)
        self.assertEqual(r, dict(action='wait', reason='detour_other_goal')); self.assertEqual(self.g.goal, goal)
        self.assertIsNotNone(self.g.token)                                                 # still holding the old (blocked) route, base stopped
        pl = lambda cc, cur, gl, infl: P.plan_exact(cc, cur, gl, infl, self.g.poly)
        r = self.g.resolve_blocked(pl, (.01, 0., 0.), self.t, .01, CT, yaw_unc=YAW); self.assertEqual(r['action'], 'reroute', r)
        self.assertEqual(self.g.goal, goal); self.assertLessEqual(abs(G.wrap(r['token'].path[-1][2] - goal[2])), G.GOAL_YAW_TOL_RAD)

    def test_r3_reroute_needs_blocked_and_measured_standstill(self):
        self.see(cells(-.7, 2., -1., 1.)); self.scan(); self.auth(line(0, 1.2))
        pl = lambda cc, cur, gl, infl: P.plan_exact(cc, cur, gl, infl, self.g.poly)
        self.tick((.01, 0., 0.)); self.settle((.01, 0., 0.))
        self.assertEqual(self.g.resolve_blocked(pl, (.01, 0., 0.), self.t, .01, CT, yaw_unc=YAW)['reason'], 'not_blocked')
        self.t += .1; self.scan(hits=cells(.55, .6, -.1, .1)); self.g.tick((.02, 0., 0.), self.t, .01, CT, yaw_unc=YAW)
        self.assertEqual(self.g.resolve_blocked(pl, (.02, 0., 0.), self.t, .01, CT, yaw_unc=YAW)['reason'], 'base_not_pose_settled')
        self.tick((.025, 0., 0.)); self.tick((.03, 0., 0.))                                # still creeping
        self.assertEqual(self.g.resolve_blocked(pl, (.03, 0., 0.), self.t, .01, CT, yaw_unc=YAW)['reason'], 'base_not_pose_settled')
        self.settle((.03, 0., 0.), n=12)                                                     # the creep stays in the window: mean drift must fall
        self.assertEqual(self.g.resolve_blocked(pl, (.04, 0., 0.), self.t, .01, CT, yaw_unc=YAW)['reason'], 'base_not_pose_settled')   # not the measured pose
        self.assertEqual(self.g.resolve_blocked(pl, (.03, 0., 0.), self.t + .6, .01, CT, yaw_unc=YAW)['reason'], 'base_not_pose_settled')  # pose too old
        self.assertEqual(self.g.resolve_blocked(pl, (.03, 0., 0.), self.t, .01, CT, yaw_unc=YAW)['action'], 'reroute')

    def test_old_r3_heading_terms(self):
        self.stops('yaw_uncertainty_unknown', self.g.authorize, line(0, .6), (0., 0., 0.), self.t, .01, CT)
        self.setUp(); self.stops('yaw_uncertainty_unknown', self.auth, line(0, .6), yaw_unc=NAN)
        self.setUp(); self.stops('yaw_uncertainty_unknown', self.auth, line(0, .6), yaw_unc=math.radians(6.))
        self.setUp(); a = self.g.planning_inflation(self.t, .01, CT, 0.); b = self.g.planning_inflation(self.t, .01, CT, math.radians(2.))
        self.assertGreater(b - a, self.g.rmax * math.radians(2.) - 1e-9)
        self.setUp(); self.see(cells(-.7, 2., -.7, .7), slant=.9, yaw=math.radians(2.))      # far, worse heading: term .9 x 2 deg
        self.assertAlmostEqual(self.ev.obs_heading_term({(0, 0)}), .9 * math.radians(2.))
        self.setUp(); self.ev.seen[(0, 0)] = (self.t, .01); self.ev.seen_yaw.pop((0, 0), None)   # a cell with no heading record
        self.stops('observation_heading_unknown', self.auth, line(0, .6))

    def test_old_r3_frames_without_a_stated_heading_add_nothing(self):
        ev = E3.EvidenceMapV3('r', CT); self.assertEqual(ev.camera_floor([((0, 0), .5)], 1., 'r', True, True, CT, .01), 0)
        ev.set_heading_unc(1., YAW); self.assertEqual(ev.camera_floor([((0, 0), .5)], 1.1, 'r', True, True, CT, .01), 0)   # other stamp
        for bad in (NAN, -.1, math.radians(6.), None): ev.set_heading_unc(2., bad); self.assertEqual(ev.camera_floor([((0, 0), .5)], 2., 'r', True, True, CT, .01), 0)
        ev.set_heading_unc(3., YAW); self.assertEqual(ev.camera_floor([((0, 0), .5)], 3., 'r', True, True, CT, .01), 1)
        self.assertAlmostEqual(ev.seen_yaw[(0, 0)], .5 * YAW)
        with self.assertRaises(C.StopOperation): ev.camera_floor([((1, 0), .5)], 1., 'r', True, True, dict(CT, grid_res=.05), .01)  # v2 checks still run

    def test_old_r3_overshoot_beyond_goal_must_be_seen(self):
        T = G.POSE_GAP_S + G.STOP_LATENCY_S; end = .6; front = float(self.g.poly[:, 0].max())
        k = math.floor((end + front + G.CARRY_V_MAX * T * .9) / .025)                    # a column the stop overshoot reaches
        for j in range(-30, 30): self.ev.seen.pop((k, j), None)
        r = self.auth(line(0, end)); self.assertFalse(r['allowed']); self.assertEqual(r['reason'], 'outline_not_seen_clear')

    def test_old_r3_worst_undetected_motion_stays_inside_checked_cells(self):
        p = line(0, .6); r = self.auth(p); need = G.swept_cells(self.g.poly, p, r['token'].inflation)
        T = G.POSE_GAP_S + G.STOP_LATENCY_S; h = G.HEADING_TOL_RAD + YAW + G.CARRY_W_MAX * T
        lat = G.TRACK_TOL_M + G.CARRY_V_MAX * T * math.sin(h)
        for dy in (-lat, lat):
            for dh in (-h, h):
                for u in (-.0141, .0141):
                    for x in (0., .3, .6): self.assertLessEqual(G.outline_cells(self.g.poly, (x + u, dy + u, dh), 0.), self.g._need(p, r['token'].inflation))

    def test_s2_settle_window_starts_inside_the_blocked_episode(self):
        """Codex re-check S2: a standstill BEFORE the block, or an older episode, is not a settle window."""
        self.see(cells(-.7, 2., -1., 1.)); self.scan(); self.auth(line(0, 1.2))
        pl = lambda cc, cur, gl, infl: P.plan_exact(cc, cur, gl, infl, self.g.poly)
        self.settle((0., 0., 0.))                                                            # 3 still ticks, route not blocked yet
        self.t += .1; self.scan(hits=cells(.55, .6, -.1, .1)); self.assertEqual(self.g.tick((0., 0., 0.), self.t, .01, CT, yaw_unc=YAW)['state'], 'blocked')
        self.assertEqual(self.g.resolve_blocked(pl, (0., 0., 0.), self.t, .01, CT, yaw_unc=YAW)['reason'], 'base_not_pose_settled')
        self.settle((0., 0., 0.)); self.assertEqual(self.g.resolve_blocked(pl, (0., 0., 0.), self.t, .01, CT, yaw_unc=YAW)['action'], 'reroute')

    def test_s2_slow_creep_after_block_is_never_settled(self):
        self.see(cells(-.7, 2., -1., 1.)); self.scan(); self.auth(line(0, 1.2))
        pl = lambda cc, cur, gl, infl: P.plan_exact(cc, cur, gl, infl, self.g.poly)
        self.t += .1; self.scan(hits=cells(.55, .6, -.1, .1)); self.g.tick((0., 0., 0.), self.t, .01, CT, yaw_unc=YAW); x = 0.
        for _ in range(25):                                                                  # .001 m / .1 s = .01 m/s, up to the coast limit
            x += .001; self.tick((x, 0., 0.))
            self.assertEqual(self.g.resolve_blocked(pl, (x, 0., 0.), self.t, .01, CT, yaw_unc=YAW)['reason'], 'base_not_pose_settled')

    def test_s2_new_blocked_episode_needs_a_new_window(self):
        self.see(cells(-.7, 2., -1., 1.)); self.scan(); self.auth(line(0, 1.2))
        pl = lambda cc, cur, gl, infl: P.plan_exact(cc, cur, gl, infl, self.g.poly); wall = cells(.55, .6, -.1, .1)
        self.t += .1; self.scan(hits=wall); self.g.tick((0., 0., 0.), self.t, .01, CT, yaw_unc=YAW); self.settle((0., 0., 0.))
        self.t += .1; self.scan(free=wall); self.assertEqual(self.g.tick((0., 0., 0.), self.t, .01, CT, yaw_unc=YAW)['state'], 'ok')   # cleared
        self.t += .1; self.scan(hits=wall); self.assertEqual(self.g.tick((0., 0., 0.), self.t, .01, CT, yaw_unc=YAW)['state'], 'blocked')  # again
        self.assertEqual(self.g.resolve_blocked(pl, (0., 0., 0.), self.t, .01, CT, yaw_unc=YAW)['reason'], 'base_not_pose_settled')

    def test_s1_rejected_duplicate_slant_cannot_lower_the_heading_term(self):
        for dup in (-100., 0., NAN, float('inf'), C.DEPTH_TRUST_SLANT_M + .5, 'x', None):
            ev = E3.EvidenceMapV3('r', CT); ev.set_heading_unc(1., YAW)
            ev.camera_floor([((0, 0), .5), ((0, 0), dup)], 1., 'r', True, True, CT, .01)
            self.assertAlmostEqual(ev.obs_heading_term({(0, 0)}), .5 * YAW, msg=repr(dup))
            ev = E3.EvidenceMapV3('r', CT); ev.set_heading_unc(1., YAW)
            ev.camera_floor([((0, 0), dup), ((0, 0), .5)], 1., 'r', True, True, CT, .01)       # order does not matter
            self.assertAlmostEqual(ev.obs_heading_term({(0, 0)}), .5 * YAW, msg=repr(dup))
        ev = E3.EvidenceMapV3('r', CT); ev.set_heading_unc(1., YAW)
        ev.camera_floor([((0, 0), .4), ((0, 0), .9)], 1., 'r', True, True, CT, .01)              # two valid: the farther one
        self.assertAlmostEqual(ev.obs_heading_term({(0, 0)}), .9 * YAW)
        ev = E3.EvidenceMapV3('r', CT); ev.set_heading_unc(1., YAW)                            # v2 takes True as slant 1.0: so does the term
        ev.camera_floor([((0, 0), .5), ((0, 0), True)], 1., 'r', True, True, CT, .01); self.assertAlmostEqual(ev.obs_heading_term({(0, 0)}), 1. * YAW)

    def test_s1_bad_or_mismatched_metadata_is_unknown(self):
        ev = E3.EvidenceMapV3('r', CT); ev.set_heading_unc(1., YAW); ev.camera_floor([((0, 0), .5)], 1., 'r', True, True, CT, .01)
        for v in (-.1, NAN, float('inf')):
            ev.seen_yaw[(0, 0)] = v; self.assertIsNone(ev.obs_heading_term({(0, 0)}), v)
        ev.seen_yaw[(0, 0)] = 0.; self.assertIsNone(ev.obs_heading_term({(0, 0)}))           # not what the source says
        ev.seen_yaw[(0, 0)] = .5 * YAW; ev.seen[(0, 0)] = (2., .01); self.assertIsNone(ev.obs_heading_term({(0, 0)}))   # other frame

    def test_s1_look_session_frames_keep_the_largest_valid_slant(self):
        import look_around_rules_v1 as LA, drive_pose_contract_v2 as D2
        L = LA.LookSession(self.ev, (0., 0., 0.), self.t, False, lambda x, y: G.cell_of(x, y), 0)
        q = list(D2.CENTER_LOGICAL); self.ev.set_heading_unc(self.t + .05, YAW)
        L.frame([((90, 90), .7), ((90, 90), -1.)], self.t + .05, q, (0., 0., 0.), 0, True, True, CT, .01)
        self.assertAlmostEqual(self.ev.obs_heading_term({(90, 90)}), .7 * YAW)


class CodexRecheck2(Base):
    """Codex MISSION-SIM re-check 2: S2-A (settle evidence ends with the blocked episode), S2-B (recent window, path length)."""
    def setUp(self):
        super().setUp(); self.see(cells(-.7, 2., -1., 1.)); self.scan(); self.auth(line(0, 1.2))
        self.pl = lambda cc, cur, gl, infl: P.plan_exact(cc, cur, gl, infl, self.g.poly); self.wall = cells(.55, .6, -.1, .1)

    def block(self, pose=(0., 0., 0.)):
        self.t += .1; self.scan(hits=self.wall); self.assertEqual(self.g.tick(pose, self.t, .01, CT, yaw_unc=YAW)['state'], 'blocked')

    def ask(self, pose=(0., 0., 0.), now=None):
        return self.g.resolve_blocked(self.pl, pose, self.t if now is None else now, .01, CT, yaw_unc=YAW)

    # ---- S2-A
    def test_s2a_codex_unblocked_then_resolve_is_not_blocked(self):
        self.block(); self.settle((0., 0., 0.))
        self.t += .1; self.scan(free=self.wall); self.assertEqual(self.g.tick((0., 0., 0.), self.t, .01, CT, yaw_unc=YAW)['state'], 'ok')
        self.assertEqual(self.ask(), dict(action='wait', reason='not_blocked'))           # was 'reroute' before the fix
        self.assertFalse(self.g.pose_settled_proxy((0., 0., 0.), self.t))
        self.assertEqual(self.g.tick((.01, 0., 0.), self.t + .1, .01, CT, yaw_unc=YAW)['state'], 'ok')   # same token continues

    def test_s2a_new_lidar_hit_before_a_new_blocked_tick(self):
        self.block(); self.settle((0., 0., 0.))
        self.t += .1; self.scan(free=self.wall); self.g.tick((0., 0., 0.), self.t, .01, CT, yaw_unc=YAW)
        self.t += .05; self.scan(hits=self.wall)                                           # hit arrives, no tick yet
        self.assertEqual(self.ask()['reason'], 'not_blocked')
        self.block(); self.assertEqual(self.ask()['reason'], 'base_not_pose_settled')     # new episode, new window
        self.settle((0., 0., 0.)); self.assertEqual(self.ask()['action'], 'reroute')

    def test_s2a_refused_detour_then_unblock_and_reenter(self):
        self.block(); self.settle((0., 0., 0.))
        tok = self.g.token
        self.assertEqual(self.g.resolve_blocked(lambda *a: line(0., .4), (0., 0., 0.), self.t, .01, CT, yaw_unc=YAW)['reason'], 'detour_other_goal')
        self.assertIs(self.g.token, tok)
        self.t += .1; self.scan(free=self.wall); self.assertEqual(self.g.tick((0., 0., 0.), self.t, .01, CT, yaw_unc=YAW)['state'], 'ok')
        self.assertEqual(self.ask()['reason'], 'not_blocked')
        self.block(); self.assertEqual(self.ask()['reason'], 'base_not_pose_settled')
        self.settle((0., 0., 0.)); self.assertEqual(self.ask()['action'], 'reroute')

    # ---- S2-B
    def test_s2b_codex_old_standstill_cannot_dilute_a_new_move(self):
        self.block(); self.settle((0., 0., 0.), n=20)                                      # 2 s still
        self.assertTrue(self.g.pose_settled_proxy((0., 0., 0.), self.t))
        self.tick((.004, 0., 0.))                                                          # .004 m in the last .1 s = .04 m/s
        self.assertEqual(self.ask((.004, 0., 0.))['reason'], 'base_not_pose_settled')

    def test_s2b_codex_back_and_forth_does_not_cancel(self):
        self.block(); self.settle((0., 0., 0.), n=20)
        self.tick((.004, 0., 0.)); self.tick((0., 0., 0.))                                 # out and back, net 0
        self.assertEqual(self.ask()['reason'], 'base_not_pose_settled')
        self.settle((0., 0., 0.), n=2); self.assertEqual(self.ask()['action'], 'reroute')  # a full quiet window again

    def test_s2b_yaw_back_and_forth_does_not_cancel(self):
        self.block(); self.settle((0., 0., 0.), n=5)
        self.tick((0., 0., math.radians(.8))); self.tick((0., 0., 0.))
        self.assertEqual(self.ask()['reason'], 'base_not_pose_settled')

    def test_s2b_gap_in_samples_is_not_settled(self):
        self.block(); self.tick((0., 0., 0.), dt=.15); self.tick((0., 0., 0.), dt=.15)     # covers .3 s but a .15 s gap
        self.assertEqual(self.ask()['reason'], 'base_not_pose_settled')

    def test_s2b_noise_inside_the_stated_allowance_settles(self):
        self.block(); self.tick((.0002, 0., 0.)); self.tick((0., .0002, 0.)); self.tick((.0001, 0., 0.))
        self.assertEqual(self.ask((.0001, 0., 0.))['action'], 'reroute')


if __name__ == '__main__':
    unittest.main()
