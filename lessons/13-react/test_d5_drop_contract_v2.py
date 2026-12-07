"""Tests for d5_drop_contract_v2 (T tilted insert geometry, tutor bin, J3/stage1 helpers) and d5_drop_path_v2 rules."""
import hashlib, math, sys, unittest
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE / 'nav_cfg/real_maps'))
import d5_drop_contract_v2 as C
import d5_drop_contract_v1 as C1
import d5_drop_path_v2 as P


class T(unittest.TestCase):
    def test_v1_file_unchanged(self):
        self.assertEqual(hashlib.sha256((HERE / 'd5_drop_contract_v1.py').read_bytes()).hexdigest()[:12], 'fbfda0e2d434')

    def test_tutor_bin(self):
        b = C1.PREREG['bin']
        self.assertEqual((b['placement_depth_m'], b['collision_wall_h_m'], b['collision_depth_m']), (.196, .16, .196))
        self.assertIn('user_adopted_tutor_model', b['source'])
        x0, x1, _, _ = C1.interior(); self.assertAlmostEqual(x1, .196 - .003 - .01)

    def test_t_axis_rises_toward_bin(self):
        c = dict(item='coke250', posture='lying', phi_g=1.2, frac=.8, pd=.2, mode='T')
        L = C.item_L(c); a = C1.rot_y(c['pd']) @ L[:3, 2]
        if a[2] < 0: a = -a
        self.assertGreater(a[0], 0)                                        # upper end away from the robot
        self.assertAlmostEqual(math.atan2(a[2], a[0]), 1.0, places=6)      # g - pd

    def test_place_ik_T_lowest(self):
        c = dict(item='pokeball_soda220', posture='lying', phi_g=1.2, frac=.8, pd=0., mode='T')
        st = C1.stance('F', front_x=.069, d=.06, psi=0., e=0.)
        x0, x1, _, _ = C1.interior(); hit = 0
        for x in np.arange(x0, x1, .01):
            q = C.place_ik_T(c, st, (float(x), 0.), .023)
            if q is None: continue
            w, _ = C.item_bin_pts(c, q, st); hit += 1
            self.assertAlmostEqual(float(w[:, 2].min()), .023, places=4)
            self.assertAlmostEqual(float(w[:, 0].mean()), float(x), delta=.01)
        self.assertGreater(hit, 0)

    def test_fall_lands_lying_forward(self):
        c = dict(item='coke250', posture='lying', phi_g=1.2, frac=.8, pd=.2, mode='T')
        it = C1.PREREG['items']['coke250']
        T = np.eye(4); T[:3, :3] = C1.rot_y(math.pi / 2 - 1.0); T[:3, 3] = [.08, 0, .2]   # item z axis 1.0 rad above horizontal toward +x
        poses, ang = C.fall_poses(c, T, 6)
        self.assertAlmostEqual(ang, 1.0, places=6)
        Tf = poses[-1][0]; pts = C1.item_points(it, 48) @ Tf[:3, :3].T + Tf[:3, 3]
        self.assertAlmostEqual(float(pts[:, 2].min()), .003, places=4)        # on the bin floor
        self.assertAlmostEqual(abs(Tf[2, 2]), 0., places=6)                    # horizontal
        p0 = C1.item_points(it, 48) @ poses[0][0][:3, :3].T + poses[0][0][:3, 3]
        self.assertGreater(Tf[0, 3], poses[0][0][0, 3])                        # tips away from the robot (+x)
        self.assertAlmostEqual(float(pts[:, 0].min()), float(p0[np.argmin(p0[:, 2]), 0]), places=3)

    def test_lean_stop_back_wall(self):
        c = dict(item='pokeball_soda220', posture='lying', phi_g=1.2, frac=.8, pd=0., mode='T')
        it = C1.PREREG['items']['pokeball_soda220']
        T = np.eye(4); T[:3, :3] = C1.rot_y(math.pi / 2 - 1.2); T[:3, 3] = [.08, 0, .2]
        x_back = .196 - .003 - .003
        t = C.lean_stop(c, T, x_back); self.assertIsNotNone(t)
        Tk = C.fall_poses(c, T, 4, t)[0][-1][0]
        self.assertAlmostEqual(float((C1.item_points(it, 48) @ Tk[:3, :3].T + Tk[:3, 3])[:, 0].max()), x_back, places=4)
        self.assertIsNone(C.lean_stop(c, T, 1.0))

    def test_stage1_back_straight(self):
        k = dict(front_x=.069, d=.05, psi=.1, e=0.)
        k1, dl = C.stage1_stance(k, .20)
        self.assertAlmostEqual(dl, .15 / math.cos(.1)); self.assertAlmostEqual(k1['e'], -dl * math.sin(.1), places=5)
        st2 = C1.stance('F', **k); st1 = C1.stance('F', **k1)
        self.assertAlmostEqual(st2[0] - st1[0], dl * math.cos(.1), places=5); self.assertAlmostEqual(st2[1] - st1[1], dl * math.sin(.1), places=4)

    def test_t_combos_and_standing_h0_only(self):
        self.assertEqual(len(C.combos_T()), 2 * 2 * 6)
        self.assertTrue(all(c['phi_g'] == 0. for c in C.combos_F() if c['posture'] == 'standing'))

    def test_docking_clip(self):
        poly = [[-.2, -.15], [.135, -.15], [.135, .15], [-.2, .15]]
        d = P.docking_env(poly)
        self.assertAlmostEqual(max(p[0] for p in d), .089); self.assertAlmostEqual(min(p[0] for p in d), -.2)
        self.assertEqual(len(d), 4)

    def test_classify_roundtrip(self):
        g, d, psi = P.classify(-.05 - .069, 0., 0.)
        self.assertEqual((g['d'], g['psi'], g['e']), (.05, 0., 0.))

    def test_check_run_requires_prereg(self):
        with self.assertRaises(SystemExit): C.check_run('/nonexistent_run_dir_x')


if __name__ == '__main__':
    unittest.main()
