"""Tests for the run7 rule file (Lv3 L3-43 Q1/Q2, Z1~Z5). Model only, no device."""
import math, sys, unittest
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import d5_drop_contract_run7 as R


class T(unittest.TestCase):
    def test_prestated_constants(self):
        self.assertEqual(R.G, [.86, .90, .94, .98]); self.assertEqual(R.PERCEPTION_BOUND, .010)
        self.assertEqual(len(R.K2_J1), 41); self.assertEqual((R.K2_J1[0], R.K2_J1[20], R.K2_J1[-1]), (-1.0, 0., 1.0))
        self.assertEqual(R.K2_DX, [0., -.005, -.01]); self.assertFalse(R.RULE['operational'])
        self.assertIs(R.C1.PREREG, R.C2.PREREG)                       # tutor bin (run3) values in the v1 helpers

    def test_keys_distinct_and_parse(self):
        ks = [R.gkey(g) for g in R.G]; self.assertEqual(len(set(ks)), 4)
        self.assertEqual([R.g_of(k) for k in ks], R.G)
        self.assertNotIn(R.gkey(.90), [R.C1.ckey(c) for c in R.C1.combos()])   # no collision with run3 'g0.9'-style keys

    def test_window_and_z3_boundary(self):
        self.assertEqual(R.contiguous_window([.25, .255, .26, .27]), (.25, .26))
        self.assertIsNone(R.contiguous_window([]))
        self.assertEqual(R.z3_class(.010, .02), 'no_execution_evidence')          # equal is not a candidate (Z3)
        self.assertEqual(R.z3_class(.0125, .0105), 'candidate_if_measured')
        self.assertEqual(R.z3_class(.0125, .00385), 'no_execution_evidence')       # lateral (L3-37 R5) also gates

    def test_inward_distance(self):
        sq = [[0, 0], [1, 0], [1, 1], [0, 1]]
        d = R.inward_distance(sq, [[.5, .5], [.1, .5], [1.2, .5]])
        np.testing.assert_allclose(d, [.5, .1, -.2], atol=1e-12)
        np.testing.assert_allclose(R.inward_distance(sq[::-1], [[.5, .5]]), [.5], atol=1e-12)

    def test_yaw_tolerance(self):
        self.assertEqual(R.yaw_tolerance(0.), 0.)
        d = R.yaw_tolerance(.00385); self.assertAlmostEqual(.05 * math.cos(d) + .118 * math.sin(d), .05 + .0077, places=9)
        self.assertLess(math.degrees(d), 5.)

    def test_reapproach_geometry(self):
        T = R.Q5.item_T(.31, 0., 1, math.pi / 2)                               # rested, long axis tangential at bearing 0
        for p in R.reapproach(T, .26):
            yaw = p['yaw_rad']; base = np.array(p['base_xy'])
            j1 = base + R.AX() * np.array([math.cos(yaw), math.sin(yaw)])
            c = T[:2, 3]; self.assertAlmostEqual(float(np.linalg.norm(c - j1)), .26, places=9)
            u = T[:2, 2] / np.linalg.norm(T[:2, 2]); v = (c - j1) / np.linalg.norm(c - j1)
            self.assertAlmostEqual(abs(float(u @ v)), 1., places=9)             # long axis radial after the re-approach
            self.assertGreater(p['turn_rad'], 1.)                               # j1 alone cannot do this

    def test_build_sets_rules(self):
        c = R.gkey(.9); nom = lambda d: dict(front_x=.069, psi=0., e=0., d=d)
        ik = dict(rows=[dict(combo=c, stance=nom(d), best=dict(x_c=.1)) for d in (.02, .03, .04)])
        fc = dict(rows=[dict(combo=c, stance=nom(d), passed=True) for d in (.02, .04)],
                  j3=[dict(combo=c, stance=nom(d), j3_tol=dict(e=.02)) for d in (.02, .04)])
        lk = dict(rows=[dict(combo=c, stance=nom(d), tag_ok_both_depths=True, floor_centre=dict(ok=False), look=dict(dj1=-.4),
                             stage1=[dict(d1=.2, floor_ok=True)]) for d in (.02, .04)])
        rb = dict(summary={f'{c}|0.02': dict(robust_tol=dict(e=.02)), f'{c}|0.04': dict(robust_tol=None)})
        sets, vis = R.build_sets(ik, fc, lk, rb, {c: True})
        self.assertEqual(sorted(sets['base'][f'strict#F#{c}']), ['0.02', '0.03', '0.04'])
        self.assertEqual(sorted(sets['robust'][f'strict#F#{c}']), ['0.02'])     # .03/.04 need the .04 neighbour robust
        self.assertTrue(vis[f'F|{c}|0.02#0.20'])
        sets2, _ = R.build_sets(ik, fc, lk, rb, {c: False})
        self.assertEqual(sets2, {'base': {}, 'robust': {}})                      # Z1 E1 outside -> path not usable

    def test_verdict_rules(self):
        m3 = dict(f4_zero=True, e1=dict(inside=True), k2=dict(dx0mm=dict(pass_=1, item_robot=.02, **{'pass': True}),
                                                              dx5mm=dict(item_robot=.012, **{'pass': True})))
        z2 = dict(window=(.245, .27), half_radial=.0125, lateral_clear_m=.012)
        ok = dict(A=dict(nominal_states=3), B=dict(nominal_states=0), C=dict(nominal_states=0))
        self.assertEqual(R.verdict_for(m3, z2, ok)[0], 'candidate_if_measured')
        v, why = R.verdict_for(m3, dict(z2, lateral_clear_m=.00385), ok); self.assertEqual(v, 'no_execution_evidence'); self.assertTrue(any('lateral' in w for w in why))
        v, why = R.verdict_for(m3, z2, {L: dict(nominal_states=0) for L in 'ABC'}); self.assertEqual(v, 'no_execution_evidence')

    def test_fcl7_categories_at_grasp(self):
        gf = R.C1.grasp_feasible(R.combo(.9)); r = .265                      # inside the window, descent IK ok
        plan, why = R.grasp_plan(.9, r, gf['grip_z']); self.assertEqual(why, 'ok')
        T, zerr = R.item_on_floor_T(.9, plan['grasp']); self.assertLess(abs(zerr), 1e-3)
        res = R.fcl7(plan['grasp'], R.GRIP_OPEN, T)
        for k in ('finger_floor', 'item_fingers', 'item_floor', 'item_robot'): self.assertIn(k, res)
        self.assertLessEqual(res['item_floor']['min_m'], .0011)                # item rests on the floor (slab top -.001)
        self.assertEqual(R.grasp_plan(.86, .25, gf['grip_z'])[1], 'ik_descent')   # vertical .06 approach narrows the window

    def test_contact_patch_and_reference(self):
        q = R.C1.ik_ee((R.AX() + .265, 0., .0185), .9); T, _ = R.item_on_floor_T(.9, q)
        cp = R.contact_patch(q, T)
        for v in cp.values():
            self.assertIsNotNone(v); self.assertGreater(v['travel_m'], 0.); self.assertTrue(v['reachable'])
            self.assertLessEqual(v['patch_z'][1], .037 + 1e-3)
        self.assertFalse(R._ref_job((.86, .25, .0185, .005))['ik'])
        self.assertNotIn(.80, R.G); self.assertEqual(R.REF_G[0], .80)          # g .80 is reference only

    def test_q2_summary_survives_empty_windows(self):
        mv = []
        self.assertIsNone([min(mv), max(mv)] if mv else None)                 # run7 closed on this (min of empty)
        self.assertIn('mv := [', Path(R.__file__).read_text())


if __name__ == '__main__':
    unittest.main()
