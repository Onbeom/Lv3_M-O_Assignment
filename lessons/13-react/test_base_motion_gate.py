"""base_motion_gate v1 tests (Lv3 L3-47 K2 P1..P3). Pure logic, no device / ROS."""
import math
import unittest

import base_motion_gate as BG
import carry_evidence_v3 as E3
import carry_route_gate as G
import carry_rules_v2 as C
import drive_pose_contract_v2 as D2

CT = dict(time_sync='sim', camera_extrinsic='nominal_urdf', floor_model='flat', grid_res=C.RES_M, grid_origin='map0', outline_contract='E1v2p')
REV = 'test-rev'
YAW = math.radians(1.)


def beams_free(cells_by_az=None):
    """A full valid scan with no hits (every beam free of obstacles)."""
    return [dict(az_deg=float(a), valid=True, free=[], hit=None) for a in range(-180, 180)]


class Base(unittest.TestCase):
    def setUp(self):
        self.ev = E3.EvidenceMapV3(REV, CT); self.cg = G.CarryGate(self.ev); self.g = BG.BaseMotionGate(self.ev, self.cg, .05)
        self.now = 10.; self.pose = (0., 0., 0.)
        self.paint(-1., 1., -1., 1.)
        self.ev.lidar_beams(self.now, beams_free(), True)

    def paint(self, x0, x1, y0, y1, stamp=None, slant=.5):
        cells = [((i, j), slant) for i in range(math.floor(x0 / C.RES_M), math.ceil(x1 / C.RES_M)) for j in range(math.floor(y0 / C.RES_M), math.ceil(y1 / C.RES_M))]
        st = self.now if stamp is None else stamp
        self.ev.set_heading_unc(st, YAW); self.ev.camera_floor(cells, st, REV, True, True, CT, .01)

    def ap(self, v, w, tick=200, held=False, arm='drive_v2', **kw):
        a = dict(pose=self.pose, now=self.now, tick_no=tick, held=held, arm_pose=arm, pose_unc=.01, yaw_unc=YAW, contract=CT, frame_dt=.05)
        a.update(kw); return self.g.approve(v, w, **a)


class P1Terms(Base):
    def test_breakdown_has_no_track_tol_and_one_time_extension(self):
        t = self.g.terms(.01, YAW, .01, .0175, .08, 0.)
        self.assertNotIn('track_tol', t['grow_terms']); self.assertIn('track_tol', t['not_added'])
        self.assertAlmostEqual(t['travel_m'], .08 * (.05 + BG.T_STOP_S)); self.assertAlmostEqual(BG.T_STOP_S, G.POSE_GAP_S + G.STOP_LATENCY_S)
        self.assertLess(t['grow_m'], .05)                                  # vs the carry gate's widened .127 (T counted there instead)

    def test_held_mode_adds_no_sweep(self):
        a = self.ap(.05, 0., held=True, arm='carry', carry_state=dict(token=None, state='ok'))
        self.assertEqual(a['reason'], 'no_carry_token')


class Rules(Base):
    def test_forward_ok_and_e1_e2(self):
        self.assertTrue(self.ap(.08, 0.)['ok'])
        self.assertEqual(self.ap(.08, 0., frame_dt=.6)['reason'], 'e2_memory_cover')
        self.assertEqual(self.ap(.08, 0., frame_dt=None)['reason'], 'e2_memory_cover')

    def test_e1_front_unseen_blocks_start_only(self):
        c = G.cell_of(.1, 0.); self.ev.seen.pop(c); self.ev.seen_yaw.pop(c); self.ev.seen_src.pop(c)
        self.assertEqual(self.ap(.08, 0.)['reason'], 'e1_front_not_seen_clear')

    def test_p2_arm_pose_without_front_calc(self):
        for arm in (None, 'grasp', 'carry', 'place'):
            self.assertEqual(self.ap(.05, 0., arm=arm)['reason'], 'arm_pose_no_front_blind_calc', arm)
            self.assertEqual(self.ap(0., .1, arm=arm)['reason'], 'arm_pose_no_front_blind_calc', arm)

    def test_e4_turn_needs_whole_disk(self):
        self.assertTrue(self.ap(0., .2)['ok'])
        c = G.cell_of(-.27, 0.); self.ev.seen.pop(c)
        self.assertEqual(self.ap(0., .2)['reason'], 'rotation_disk_not_seen_clear')

    def test_reverse_only_with_f3_plan(self):
        self.assertEqual(self.ap(-.05, 0.)['reason'], 'reverse_without_f3')
        self.assertTrue(self.ap(-.05, 0., reverse=dict(action='reverse', distance_m=.1))['ok'])
        self.assertEqual(self.ap(-.05, .1, reverse=dict(action='reverse'))['reason'], 'reverse_without_f3')

    def test_held_rules(self):
        self.assertEqual(self.ap(.05, 0., held=True, arm='drive_v2')['reason'], 'arm_pose_not_carry')
        self.assertEqual(self.ap(-.05, 0., held=True, arm='carry')['reason'], 'reverse_while_holding')
        self.assertEqual(self.ap(.05, 0., held=None)['reason'], 'load_state_unknown')

    def test_lidar_obstacle_and_unseen_in_sweep(self):
        self.ev.lidar[G.cell_of(.2, .05)] = self.now
        self.assertEqual(self.ap(.08, 0.)['reason'], 'lidar_obstacle')
        del self.ev.lidar[G.cell_of(.2, .05)]
        for c in [G.cell_of(.21, .1), G.cell_of(.21, .125)]: self.ev.seen.pop(c, None)
        self.assertEqual(self.ap(.08, 0.)['reason'], 'sweep_not_seen_clear')

    def test_body_box_cells_count_but_not_outline_pad(self):
        self.ev.seen.clear(); self.ev.seen_yaw.clear(); self.ev.seen_src.clear()
        self.paint(.05, 1., -1., 1.)                                         # nothing behind the URDF front was ever seen
        self.assertEqual(self.ap(.08, 0.)['reason'], 'sweep_not_seen_clear')  # rear / side pad of the outline is not the body
        self.assertTrue(BG.body_cells(self.pose) and all(-.197 <= (i + .5) * C.RES_M <= .069 for i, _ in BG.body_cells(self.pose)))

    def test_stop_and_limits(self):
        self.assertEqual(self.ap(0., 0.)['reason'], 'stop_needs_no_approval')
        self.assertEqual(self.ap(.09, 0.)['reason'], 'limit'); self.assertEqual(self.ap(0., .25)['reason'], 'limit')
        self.assertEqual(self.ap(float('nan'), 0.)['reason'], 'twist_invalid')

    def test_evidence_stop_and_contract(self):
        self.assertTrue(self.ap(.05, 0., contract=dict(CT, camera_extrinsic='changed'))['reason'].startswith('evidence_'))
        self.assertEqual(self.ap(.05, 0.)['reason'], 'evidence_evidence_contract_changed')   # latched in the map

    def test_final_straight(self):
        tgt = (.135 + .2 + .035, 0.); cells = {G.cell_of(*tgt)}
        for c in cells: self.ev.seen.pop(c, None)
        f = dict(xy=tgt, radius=.035, cells=cells)
        self.assertTrue(self.ap(.08, 0., final=f)['ok'])
        near = dict(f, xy=(.135 + .05 + .035, 0.))
        self.assertEqual(self.ap(.08, 0., final=near)['reason'], 'final_target_clearance')
        self.assertEqual(self.ap(.05, 0., final=dict(f, xy=(.37, .06)))['reason'], 'final_target_off_corridor')
        self.assertEqual(self.ap(.05, .1, final=f)['reason'], 'final_target_invalid')


class P3Binding(Base):
    def test_consume_once_same_tick_same_twist(self):
        a = self.ap(.05, 0., tick=200)
        self.assertTrue(self.g.consume(a['id'], .05, 0., 200)); self.assertFalse(self.g.consume(a['id'], .05, 0., 200))   # reuse

    def test_stale_tick_refused(self):
        a = self.ap(.05, 0., tick=200); self.assertFalse(self.g.consume(a['id'], .05, 0., 201))

    def test_other_twist_refused(self):
        a = self.ap(.05, 0., tick=200); self.assertFalse(self.g.consume(a['id'], .06, 0., 200))

    def test_generation_change_refused(self):
        a = self.ap(.05, 0., tick=200); self.ev.lidar[G.cell_of(.9, .9)] = self.now
        self.assertFalse(self.g.consume(a['id'], .05, 0., 200))

    def test_new_approval_replaces_pending(self):
        a = self.ap(.05, 0., tick=200); b = self.ap(.04, 0., tick=200)
        self.assertFalse(self.g.consume(a['id'], .05, 0., 200)); self.assertFalse(self.g.consume(b['id'], .04, 0., 200))   # pending cleared by a's failed consume
        b = self.ap(.04, 0., tick=200); self.assertTrue(self.g.consume(b['id'], .04, 0., 200))

    def test_id_binds_v_w_tick_gen(self):
        i = BG.approval_id(.05, 0., 200, 'g')
        self.assertTrue(len({i, BG.approval_id(.05, .1, 200, 'g'), BG.approval_id(.05, 0., 201, 'g'), BG.approval_id(.05, 0., 200, 'h'), BG.approval_id(.04, 0., 200, 'g')}) == 5)

    def test_stop_resets_e1_requirement(self):
        a = self.ap(.05, 0.); self.assertTrue(self.g.consume(a['id'], .05, 0., 200)); self.assertEqual(self.g.prev, 'forward')
        self.g.note_stop(); self.assertEqual(self.g.prev, 'stop')

    def test_reverse_path_valid_tracks_driven_straight(self):
        self.assertEqual(self.g.reverse_path_valid(self.pose, self.now, .01), (False, 0.))
        a = self.ap(.05, 0.); self.g.consume(a['id'], .05, 0., 200)
        ok, L = self.g.reverse_path_valid((.2, 0., 0.), self.now, .01); self.assertTrue(ok); self.assertAlmostEqual(L, .2)
        self.assertFalse(self.g.reverse_path_valid((.2, 0., .2), self.now, .01)[0])


class Construction(unittest.TestCase):
    def test_needs_v3_and_same_map(self):
        ev = E3.EvidenceMapV3(REV, CT); other = E3.EvidenceMapV3(REV, CT)
        with self.assertRaises(ValueError): BG.BaseMotionGate(ev, G.CarryGate(other), .05)
        with self.assertRaises(ValueError): BG.BaseMotionGate(C.EvidenceMap(REV, CT), G.CarryGate(ev), .05)
        self.assertFalse(BG.OPERATIONAL)


if __name__ == '__main__':
    unittest.main()
