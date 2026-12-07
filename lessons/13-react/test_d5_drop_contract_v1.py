"""Tests for d5_drop_contract_v1 (model only, no device)."""
import json, math, tempfile, unittest
from pathlib import Path
import numpy as np
import arm_ik
import d5_drop_contract_v1 as D


class Frames(unittest.TestCase):
    def test_gripper_frame_is_rz_j1_ry_phi(self):
        for q in ([.3, -.5, .1, .9], [-1.2, .4, -.3, .2], [2.0, .2, 0., 1.2]):
            T = D.ee_T(q)
            self.assertTrue(np.allclose(T[:3, :3], D.rot_z(q[0]) @ D.rot_y(q[1] + q[2] + q[3]), atol=1e-9))

    def test_ee_matches_arm_ik_pad_minus_offset(self):
        q = [.3, -.5, .1, .9]; T = D.ee_T(q); (px, py, pz), _ = arm_ik.fk(q); l1 = D.link1_xyz()
        self.assertTrue(np.allclose(T[:3, 3], np.array([px + l1[0], py + l1[1], pz + l1[2]]) - .009 * T[:3, 0], atol=1e-9))

    def test_ik_ee_round_trip(self):
        q = [.4, .3, -.2, .25]; T = D.ee_T(q); phi = sum(q[1:])
        q2 = D.ik_ee(T[:3, 3], phi)
        self.assertIsNotNone(q2); self.assertTrue(np.allclose(D.ee_T(q2)[:3, 3], T[:3, 3], atol=1e-6))


class ItemModel(unittest.TestCase):
    def test_horizontal_standing_equals_v1_assumption(self):
        L = D.item_local(D.PREREG['items']['coke250'], 'standing', 0., .8, 0.)
        self.assertTrue(np.allclose(L[:3, 2], [0, 0, 1]))

    def test_item_world_orientation_kept_from_grasp(self):
        it = D.PREREG['items']['coke250']
        for g in (0., .8, 1.2):
            L = D.item_local(it, 'standing', g, .8, 0.)
            self.assertTrue(np.allclose(D.rot_y(g) @ L[:3, 2], [0, 0, 1], atol=1e-12))      # upright in the world
            L = D.item_local(it, 'lying', g, .8, 0.)
            self.assertTrue(np.allclose(D.rot_y(g) @ L[:3, 2], [1, 0, 0], atol=1e-12))      # horizontal, radial

    def test_place_ik_hits_target_and_bottom(self):
        c = dict(item='coke250', posture='standing', phi_g=0., frac=.8)
        st = D.stance('F', front_x=.069, d=.08, psi=.1, e=.03)
        q = D.place_ik(c, st, (.08, .02), .045); self.assertIsNotNone(q)
        pts, _ = D.item_world_pts(c, q); Tb = D.base_to_bin_T(st); w = pts @ Tb[:3, :3].T + Tb[:3, 3]
        self.assertTrue(np.allclose((w[:, :2].max(0) + w[:, :2].min(0)) / 2, [.08, .02], atol=1e-6))
        self.assertAlmostEqual(float(w[:, 2].min()), .045, places=6)


class BinFrame(unittest.TestCase):
    def test_front_face_in_base(self):
        st = D.stance('F', front_x=.069, d=.1, psi=0., e=0.)
        Bb = np.linalg.inv(D.base_to_bin_T(st))                    # bin -> base
        self.assertTrue(np.allclose(Bb @ [0, 0, 0, 1], [.169, 0, 0, 1], atol=1e-12))

    def test_side_stance_bin_on_the_right(self):
        st = D.stance('S', side='left', s=.05, u=0., psi=0.)
        p = np.linalg.inv(D.base_to_bin_T(st)) @ [.05, 0, 0, 1]   # a point inside the bin, in base
        self.assertLess(p[1], 0)                                    # robot faces +y: the bin is on its right


class Prereg(unittest.TestCase):
    def test_changed_prereg_refused(self):
        with tempfile.TemporaryDirectory() as t:
            run = Path(t) / 'r'; run.mkdir(); (run / 'prereg.json').write_text(json.dumps(dict(prereg_sha256='0' * 64)))
            with self.assertRaises(SystemExit): D.check_run(run)

    def test_release_and_lip_two_cm(self):
        self.assertEqual(D.PREREG['drop']['lip_clear_m'], .02); self.assertEqual(D.PREREG['drop']['release_above_floor_m'], .02)

    def test_look_rules(self):
        self.assertEqual(D.PREREG['look']['rear_max_age_s'], 2.0); self.assertIn('no look beyond', D.PREREG['look']['carrying'])


if __name__ == '__main__':
    unittest.main()
