import math, unittest
import carry_rules_v2 as C
import grip_monitor as G


CT = dict(time_sync='chrony-v1', camera_extrinsic='sha:aa', floor_model='plane-v1', grid_res=.025, grid_origin=(0., 0.),
          outline_contract='E1')
U = .01


def floor(e, cells, stamp, rev='rev1', **kw):
    kw.setdefault('contract', CT); kw.setdefault('pose_unc_m', U)
    return e.camera_floor([(c, .5) for c in cells], stamp, rev, True, True, **kw)


def scan(e, t, obst=(), free=(), valid=True, plane=True):
    e.lidar_scan(t, list(obst), list(free), valid, plane)


def ev():
    e = C.EvidenceMap('rev1', CT)
    e.camera_floor([((i, 0), .5) for i in range(10)], 1., 'rev1', depth_calibrated=True, plane_fit_ok=True, contract=CT, pose_unc_m=U)
    return e


def cc(e, now, unc=U):
    scan(e, now)
    return e.carry_cells(now, unc)



FILL = [dict(az_deg=float(a), valid=True, free=[], hit=None) for a in range(-149, 150) if a not in (0, 90)]   # Codex S2 coverage

class Evidence(unittest.TestCase):
    def test_colour_only_or_unconfirmed_plane_is_unseen(self):
        e = C.EvidenceMap('r', CT)
        self.assertEqual(e.camera_floor([((0, 0), .5)], 1., 'r', contract=CT, pose_unc_m=U), 0)
        self.assertEqual(e.camera_floor([((0, 0), .5)], 1., 'r', depth_calibrated=True, plane_fit_ok=False, contract=CT, pose_unc_m=U), 0)
        self.assertEqual(e.seen, {})

    def test_far_or_bad_slant_is_unseen(self):
        e = C.EvidenceMap('r', CT)
        n = e.camera_floor([((0, 0), 1.01), ((1, 0), float('nan')), ((2, 0), 0.), ((3, 0), 1.0)], 1., 'r', True, True, CT, U)
        self.assertEqual((n, set(e.seen)), (1, {(3, 0)}))

    def test_no_time_limit(self):
        e = ev()
        self.assertEqual(len(cc(e, 1e6)), 10)

    def test_revision_change_clears_and_stops(self):
        e = ev()
        with self.assertRaises(C.StopOperation): e.camera_floor([((0, 1), .5)], 2., 'rev2', True, True, CT, U)
        self.assertEqual(e.seen, {})
        with self.assertRaises(C.StopOperation): e.carry_cells(3., U)

    # ---- Codex D1: evidence validity ----
    def test_d1_contract_required_and_change_stops(self):
        with self.assertRaises(ValueError): C.EvidenceMap('r', dict(CT, floor_model=None))
        for k, v in (('camera_extrinsic', 'sha:bb'), ('grid_res', .05), ('grid_origin', (.01, 0.)), ('time_sync', 'x')):
            e = ev()
            with self.assertRaises(C.StopOperation): floor(e, [(0, 1)], 2., contract=dict(CT, **{k: v}))
            self.assertEqual(e.seen, {})
            with self.assertRaises(C.StopOperation): e.carry_cells(3., U)

    def test_d1_pose_uncertainty(self):
        e = C.EvidenceMap('r', CT)
        self.assertEqual(floor(e, [(0, 0)], 1., 'r', pose_unc_m=None), 0)
        self.assertEqual(floor(e, [(0, 0)], 1., 'r', pose_unc_m=float('nan')), 0)
        self.assertEqual(floor(e, [(0, 0)], 1., 'r', pose_unc_m=.031), 0)
        floor(e, [(0, 0)], 1., 'r', pose_unc_m=.02); floor(e, [(1, 0)], 1., 'r', pose_unc_m=.005)
        self.assertEqual(cc(e, 2., .005), {(0, 0), (1, 0)})
        self.assertEqual(cc(e, 3., .015), {(1, 0)})                      # .02 + .015 > .03 -> re-observe
        self.assertNotIn((0, 0), e.seen)
        self.assertEqual(cc(e, 3.1, .005), {(1, 0)})                     # does not come back without a new observation
        for bad in (None, float('nan'), -1.):
            with self.assertRaises(C.StopOperation): C.EvidenceMap('r', CT).carry_cells(0., bad)

    # ---- Codex D2: lidar never released by time or by a missing scan ----
    def test_d2_codex_counterexample_no_release_without_new_scan(self):
        m = C.EvidenceMap('r', CT); floor(m, [(0, 0)], 0., 'r'); m.lidar_obstacle([(0, 0)], 0.)
        scan(m, 0.)
        self.assertNotIn((0, 0), m.carry_cells(0., U))
        with self.assertRaises(C.StopOperation): m.carry_cells(3., U)  # no new scan -> stale -> stop, never 'free'

    def test_d2_release_only_by_valid_free_coverage(self):
        e = ev(); scan(e, 10., obst=[(2, 0)])
        for t in (10.4, 11., 50.):                                     # time alone never releases
            scan(e, t)
            self.assertNotIn((2, 0), e.carry_cells(t, U))
        scan(e, 51., free=[(2, 0)])
        self.assertIn((2, 0), e.carry_cells(51., U))

    def test_d2_invalid_or_blocked_scan_stops(self):
        for kw in (dict(valid=False), dict(plane=False)):
            e = ev()
            with self.assertRaises(C.StopOperation): scan(e, 1., free=[(2, 0)], **kw)
            with self.assertRaises(C.StopOperation): e.carry_cells(1., U)
        e = ev(); scan(e, 2.)
        with self.assertRaises(C.StopOperation): scan(e, 1.)                 # out of order
        e = ev(); scan(e, 1.)
        with self.assertRaises(C.StopOperation): e.carry_cells(1.6, U)      # stale

    def test_jump_and_relocalisation(self):
        for kw in (dict(d_amcl=(.06, 0, 0), d_odom=(0, 0, 0)), dict(d_amcl=(0, 0, math.radians(6)), d_odom=(0, 0, 0)),
                   dict(d_amcl=(0, 0, 0), d_odom=(0, 0, 0), relocalised=True)):
            e = ev()
            with self.assertRaises(C.StopOperation): e.localisation_update(revision='rev1', **kw)
            self.assertEqual(e.seen, {})
        e = ev(); e.localisation_update((.04, 0, 0), (0, 0, 0), 'rev1'); self.assertEqual(len(e.seen), 10)

    def test_drift_contact_grip_drop_cells_since_last_good(self):
        for call in (lambda e: e.drift_check((.05, 0, 0), 5.), lambda e: e.contact_check(.05, 0., 0, 0, .6, 5.),
                     lambda e: e.contact_check(0, 0, .3, .1, .6, 5.), lambda e: e.grip_lost(5., 0.)):
            e = ev()
            for t, i in ((4., 1), (5., 2), (6., 3)): e.traversed((i, 0), t)
            with self.assertRaises(C.StopOperation): call(e)
            self.assertIn((1, 0), e.seen); self.assertNotIn((2, 0), e.seen); self.assertNotIn((3, 0), e.seen)

    def test_d4_grip_lost_spread_and_unknown(self):
        e = C.EvidenceMap('rev1', CT)
        floor(e, [(i, j) for i in range(12) for j in range(-4, 5)], 1.)
        e.traversed((6, 0), 5.)
        with self.assertRaises(C.StopOperation): e.grip_lost(5., .05)        # 2 cells around (6,0)
        self.assertNotIn((6, 2), e.seen); self.assertNotIn((8, 0), e.seen); self.assertIn((6, 3), e.seen); self.assertIn((1, 0), e.seen)
        e = ev(); e.traversed((2, 0), 5.)
        with self.assertRaises(C.StopOperation): e.grip_lost(5.)              # unknown spread -> everything
        self.assertEqual(e.seen, {})
        with self.assertRaises(C.StopOperation): e.carry_cells(6., U)        # latched, no auto resume

    def test_short_stall_is_not_contact(self):
        e = ev(); e.contact_check(.05, 0., 0, 0, .4, 0.); e.drift_check((.03, 0, 0), 0.); self.assertEqual(len(e.seen), 10)

    def test_new_object_on_seen_clear_stops(self):
        e = ev()
        with self.assertRaises(C.AssumptionViolation): e.camera_object([(3, 0)], [(3, 1)], 2., 'rev1')
        self.assertIn((3, 0), e.blocked)
        with self.assertRaises(C.StopOperation): e.carry_cells(3., U)

    def test_object_on_unseen_is_normal(self):
        e = ev(); e.camera_object([(3, 5)], [(3, 4)], 2., 'rev1')
        self.assertNotIn((3, 4), cc(e, 3.))

    def test_lidar_plane_block_refuses_carry(self):
        e = ev()
        with self.assertRaises(C.StopOperation): e.carry_start_allowed(False)
        self.assertTrue(ev().carry_start_allowed(True))


class ShadowMask(unittest.TestCase):
    """L3-31 G1."""
    def beams(self, shadow_valid=False, outside_valid=True):
        return [dict(az_deg=0., valid=True, free=[(5, 0)], hit=(6, 0)),
                dict(az_deg=90., valid=outside_valid, free=[(4, 0)], hit=None),
                dict(az_deg=170., valid=shadow_valid, free=[(8, 0)], hit=None),
                dict(az_deg=-155., valid=True, free=[(9, 0)], hit=(9, 1))] + FILL

    def test_masked_invalid_is_not_stop_and_not_free(self):
        e = ev(); e.lidar_obstacle([(8, 0), (5, 0)], 0.)
        e.lidar_beams(1., self.beams(), True)
        self.assertIsNone(e.stopped)
        self.assertIn((8, 0), e.lidar)                          # masked beam did not release the old obstacle
        self.assertNotIn((5, 0), e.lidar)                       # unmasked valid free released it
        self.assertNotIn((9, 1), e.lidar)                       # masked valid hit is not an obstacle either
        self.assertIn((6, 0), e.lidar)
        self.assertEqual(e.scan_mask, ('lidar_shadow_mask_v1', 2))

    def test_unmasked_invalid_stops(self):
        e = ev()
        with self.assertRaises(C.StopOperation): e.lidar_beams(1., self.beams(outside_valid=False), True)
        self.assertEqual(e.stopped, 'lidar_scan_invalid')

    def test_mask_edges_and_bad_input(self):
        self.assertTrue(C.in_shadow(150.)); self.assertTrue(C.in_shadow(-150.)); self.assertTrue(C.in_shadow(180.))
        self.assertFalse(C.in_shadow(149.9)); self.assertFalse(C.in_shadow(-149.9)); self.assertTrue(C.in_shadow(-210.))
        e = ev()
        with self.assertRaises(C.StopOperation): e.lidar_beams(1., [dict(az_deg=float('nan'), valid=True)], True)
        with self.assertRaises(C.StopOperation): ev().lidar_beams(1., [], True, mask=dict(id='x'))

    def test_codex_s2_counterexamples(self):
        e = ev(); e.lidar_scan(0., [], [], True, True)
        with self.assertRaises(C.StopOperation): e.lidar_beams(1, [], plane_clear=True)            # (1) empty scan
        self.assertEqual(e.stopped, 'lidar_scan_incomplete'); self.assertEqual(e.scan[0], 0.)       # freshness NOT refreshed
        bad = dict(C.LIDAR_SHADOW_MASK_V1, min_abs_az_deg=0.)                                       # (2) same id, edited
        e = ev()
        with self.assertRaises(C.StopOperation): e.lidar_beams(1., [dict(az_deg=0., valid=False)] + FILL, True, mask=bad)
        self.assertEqual(e.stopped, 'lidar_mask_unapproved')

    def test_s2_shadow_only_incomplete_frame(self):
        for beams in ([dict(az_deg=170., valid=True)], FILL[:150], FILL[::3]):
            e = ev()
            with self.assertRaises(C.StopOperation): e.lidar_beams(1., beams, True)
            self.assertEqual(e.stopped, 'lidar_scan_incomplete')
        e = ev()
        with self.assertRaises(C.StopOperation): e.lidar_beams(1., FILL, True, frame='laser')
        self.assertEqual(e.stopped, 'lidar_frame_mismatch')
        for m in (dict(id='lidar_shadow_mask_v2', frame='base_scan', min_abs_az_deg=150.), dict(C.LIDAR_SHADOW_MASK_V1, frame='laser')):
            self.assertFalse(C.mask_approved(m))
        self.assertTrue(C.mask_approved(C.LIDAR_SHADOW_MASK_V1))
        e = ev(); e.lidar_beams(1., FILL, True); self.assertIsNone(e.stopped)                       # complete scan ok
        e = ev()
        with self.assertRaises(C.StopOperation): e.lidar_beams(1., self.beams(), False)    # plane blocked still stops


class SetAside(unittest.TestCase):
    def setUp(self):
        self.e = ev(); self.p = C.SetAsidePlanner(self.e); scan(self.e, 0.)

    def put(self, oid, planned, observed, cells, unc=.01):
        self.p.reserve(oid, cells, 1.)
        self.p.released(oid, 1.2)
        return self.p.placed(oid, planned, observed, cells, 1.5, unc, observed_id=oid)

    def test_candidate_rules(self):
        ok = lambda c: True
        c = dict(id='x', cells=[(5, 0)])
        self.assertTrue(self.p.candidates_ok(c, [(1, 0)], .2, [], 0., ok))
        self.assertFalse(self.p.candidates_ok(c, [(5, 0)], .2, [], 0., ok))           # on route
        self.assertFalse(self.p.candidates_ok(dict(id='x', cells=[(5, 9)]), [], .2, [], 0., ok))  # unseen
        self.assertFalse(self.p.candidates_ok(c, [], .05, [], 0., ok))                # near wall
        self.assertFalse(self.p.candidates_ok(c, [], .2, [(5, 0)], 0., ok))           # bin front
        self.assertFalse(self.p.candidates_ok(c, [], .2, [], 0., lambda c: False))   # re-plan blocked
        scan(self.e, 0., obst=[(5, 0)])
        scan(self.e, 30.)
        self.assertFalse(self.p.candidates_ok(c, [], .2, [], 30., ok))                # lidar obstacle never decays

    def test_choose_min_score_and_caps(self):
        b, c = self.p.choose({'a', 'b'}, [('a', 'c1'), ('b', 'c2')], lambda b, c: {'c1': 2, 'c2': 1}[c])
        self.assertEqual((b, c), ('b', 'c2'))
        r = self.put('b', (0, 0), (.02, 0), [(7, 0)])
        self.assertFalse(r['replan_required']); self.assertNotIn((7, 0), cc(self.e, 2.))
        with self.assertRaises(C.StopOperation): self.p.choose({'b'}, [('b', 'c3')], lambda b, c: 0)  # same object twice
        self.put('a', (0, 0), (.05, 0), [(8, 0)])
        self.p.count['z'] = 0; self.p.total = 3
        with self.assertRaises(C.StopOperation): self.p.choose({'z'}, [('z', 'c')], lambda b, c: 0)

    def test_place_error_requires_replan(self):
        self.assertTrue(self.put('a', (0, 0), (.031, 0), [(7, 0)])['replan_required'])

    def test_placed_cells_not_reseen_as_clear(self):
        self.put('a', (0, 0), (0, 0), [(4, 0)])
        floor(self.e, [(4, 0)], 2.)
        self.assertNotIn((4, 0), self.e.seen)

    # ---- Codex D3: reserve before release ----
    def test_d3_reservation_before_release_and_unobserved_keeps_it(self):
        self.p.reserve('a', [(4, 0), (5, 0), (6, 0)], 1.)
        self.assertFalse({(4, 0), (5, 0), (6, 0)} & cc(self.e, 1.))         # reserved at once, before re-observation
        self.p.released('a', 1.2)
        with self.assertRaises(C.StopOperation): self.p.placed('a', (0, 0), None, [], 1.5, observed_id='a')
        self.assertIn('a', self.e.reserved)
        with self.assertRaises(C.StopOperation): self.e.carry_cells(1., U)

    def test_d3_observed_replaces_reservation_and_pickup_needs_new_floor(self):
        self.p.reserve('a', [(4, 0), (5, 0), (6, 0)], 1., planned_xy=(0, 0))
        self.p.released('a', 1.2)
        self.p.placed('a', (0, 0), (0, 0), [(5, 0)], 1.5, .01, observed_id='a')
        self.assertNotIn('a', self.e.reserved); self.assertEqual(self.e.placed['a'], {(5, 0)})
        self.assertEqual(self.e.objects['a']['uncertainty_m'], .01)
        self.assertFalse({(4, 0), (5, 0), (6, 0)} & cc(self.e, 2.))         # rest of the reservation stays unseen
        self.p.picked_up('a')
        self.assertNotIn((5, 0), cc(self.e, 3.))                             # no new floor observation yet
        floor(self.e, [(5, 0)], 4.)
        self.assertIn((5, 0), cc(self.e, 4.))

    def test_d3_place_without_reservation_stops(self):
        with self.assertRaises(C.StopOperation): self.p.placed('z', (0, 0), (0, 0), [(4, 0)], 1., .01)

    # ---- Codex re-review D3-A: invalid re-observation keeps the reservation and latches a stop ----
    def test_d3a_codex_nan_counterexample(self):
        self.p.reserve('object', [(0, 0), (1, 0)], 1.)
        self.p.released('object', 1.5)
        with self.assertRaises(C.StopOperation):
            self.p.placed('object', (0, 0), (float('nan'), 0), [(0, 0)], 2., uncertainty_m=.01, observed_id='object')
        self.assertEqual(self.e.reserved['object'], {(0, 0), (1, 0)})
        self.assertEqual(self.e.stopped, 'place_xy_invalid')
        self.assertNotIn('object', self.e.placed)
        with self.assertRaises(C.StopOperation): self.e.carry_cells(2., U)

    def test_d3a_each_invalid_input_keeps_reservation(self):
        inf, nan = float('inf'), float('nan')
        cases = [  # (planned, observed, cells, stamp, unc, observed_id, reason)
            ((0, 0), (inf, 0), [(0, 0)], 2., .01, 'o', 'place_xy_invalid'),
            ((0, 0), (0, 0, 0), [(0, 0)], 2., .01, 'o', 'place_xy_invalid'),
            ((0, 0), (0,), [(0, 0)], 2., .01, 'o', 'place_xy_invalid'),
            ((nan, 0), (0, 0), [(0, 0)], 2., .01, 'o', 'place_xy_invalid'),
            ((0, 0), ('a', 0), [(0, 0)], 2., .01, 'o', 'place_xy_invalid'),
            ((0, 0), (0, 0), [(0, 0)], 1.4, .01, 'o', 'place_observation_not_after_release'),   # before release
            ((0, 0), (0, 0), [(0, 0)], 1.5, .01, 'o', 'place_observation_not_after_release'),   # same instant
            ((0, 0), (0, 0), [(0, 0)], nan, .01, 'o', 'place_observation_not_after_release'),
            ((0, 0), (0, 0), [(0, 0)], 2., nan, 'o', 'place_unobserved'),
            ((0, 0), (0, 0), [(0, 0)], 2., .01, 'other', 'place_observation_other_object'),
            ((0, 0), (0, 0), [(0, 0)], 2., .01, None, 'place_observation_other_object'),
            ((0, 0), (0, 0), [(0.5, 0)], 2., .01, 'o', 'place_cells_invalid'),
            ((.1, 0), (0, 0), [(0, 0)], 2., .01, 'o', 'place_plan_mismatch'),
        ]
        for planned, observed, cells, stamp, unc, oid, reason in cases:
            e = ev(); p = C.SetAsidePlanner(e); scan(e, 0.)
            p.reserve('o', [(0, 0), (1, 0)], 1., planned_xy=(0, 0)); p.released('o', 1.5)
            with self.assertRaises(C.StopOperation, msg=reason):
                p.placed('o', planned, observed, cells, stamp, unc, observed_id=oid)
            self.assertEqual(e.reserved['o'], {(0, 0), (1, 0)}, reason)
            self.assertEqual(e.stopped, reason, (observed, stamp, oid))
            self.assertEqual((p.count, p.total), ({}, 0), reason)
            self.assertNotIn('o', e.placed)

    def test_d3a_release_required_and_ordered(self):
        self.p.reserve('o', [(0, 0)], 1.)
        with self.assertRaises(C.StopOperation):
            self.p.placed('o', (0, 0), (0, 0), [(0, 0)], 2., .01, observed_id='o')
        self.assertEqual(self.e.stopped, 'place_release_unrecorded'); self.assertIn('o', self.e.reserved)
        e = ev(); p = C.SetAsidePlanner(e); scan(e, 0.)
        p.reserve('o', [(0, 0)], 1.)
        with self.assertRaises(C.StopOperation): p.released('o', .5)              # release before the reservation
        self.assertEqual(e.stopped, 'release_stamp_invalid')
        with self.assertRaises(ValueError): C.SetAsidePlanner(ev()).reserve('o', [(0, 0)], float('nan'))

    def test_look_steps_zero_wheels(self):
        steps = C.look_around_steps([[1, 2, 3, 4], [-1, 2, 3, 4]])
        self.assertTrue(all(s['wheels'] == (0., 0.) for s in steps))


class Grip(unittest.TestCase):
    TH = dict(G.THRESHOLDS, current_hold_ma=150, position_error_rad=.01, slip_rad=.003, current_drop_ma=60)

    def test_unknown_until_measured(self):
        self.assertEqual(G.judge_hold(.0, 300, .05, 0.), 'unknown')
        self.assertFalse(G.carry_allowed('unknown'))
        with self.assertRaises(ValueError): G.CarryMonitor(0., 0.)

    def test_requires_two_signals(self):
        t = self.TH
        self.assertEqual(G.judge_hold(.0, 200, 0., 0., t), 'held')
        self.assertEqual(G.judge_hold(.0, 10, .02, 0., t), 'held')
        self.assertEqual(G.judge_hold(.0, 10, 0., 0., t), 'unknown')
        self.assertEqual(G.judge_hold(-.009, 300, .05, 0., t), 'missed')   # fully closed (crushed thin item -> fail-safe)

    def test_carry_monitor(self):
        m = G.CarryMonitor(.0, 0., self.TH)
        self.assertEqual(m.sample(-.001, 100, .1), 'ok')
        self.assertEqual(m.sample(-.004, 100, .2), 'lost_slip')
        m = G.CarryMonitor(.0, 0., self.TH)
        self.assertEqual(m.sample(0., 50, .1), 'lost_current')
        m = G.CarryMonitor(.0, 0., self.TH)
        self.assertEqual(m.sample(0., 100, .25), 'lost_sample_gap')


if __name__ == '__main__':
    unittest.main()
