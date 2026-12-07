"""Tests for d5_drop_look_v1 (run5 look rule). Model only."""
import json, sys, unittest
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE / 'nav_cfg/real_maps'))
import d5_drop_look_v1 as L
import d5_drop_contract_v1 as C1

RUN3 = HERE.parents[1] / 'artifacts/d5_drop_contract_v1_run3'


class T(unittest.TestCase):
    def test_order(self):
        o = L.order()
        self.assertEqual(o[0], (-.05, 0.)); self.assertEqual(o[1], (.05, 0.)); self.assertNotIn((0., 0.), o)
        self.assertIn((0., .05), o); self.assertTrue(all(abs(d1) <= 1.0 + 1e-9 for d1, _ in o))
        self.assertTrue(all(d4 == 0. for d1, d4 in o[:40]))        # all dj4 0 before any +.05
        self.assertEqual(len(o), 40 + 41)

    def test_combo_dict(self):
        c = L.combo_dict('coke250/lying/g1.2/pd0.4'); self.assertEqual((c['mode'], c['pd'], c['phi_g']), ('T', .4, 1.2))
        c = L.combo_dict('chocoemong190_50y/lying/g1.0'); self.assertEqual((c['item'], c['posture'], c['phi_g']), ('chocoemong190_50y', 'lying', 1.0))

    def test_gated_categories(self):
        self.assertIn('item_robot', L.GATED); self.assertIn('arm_bin', L.GATED); self.assertIn('item_bin', L.GATED)
        self.assertNotIn('item_fingers', L.GATED); self.assertNotIn('body_bin', L.GATED)

    def test_item_mask_reproduces_scope_centre(self):
        fc = json.loads((RUN3 / 'd5/fcl.json').read_text())
        r = next(r for r in fc['rows'] if r.get('passed') and r['combo'] == 'chocoemong190_50y/lying/g1.0' and r['stance']['d'] == .02
                 and r['stance']['psi'] == 0. and r['stance']['e'] == 0. and r['stance']['front_x'] == .069)
        c = L.combo_dict(r['combo']); v = L.Vis(c); st = C1.stance('F', **r['stance']); fp = r['footprint']
        xy = (fp['xmin'], fp['xmax'], fp['ymin'], fp['ymax'])
        self.assertFalse(v.floor(L.poses3()['centre'], st, xy)['ok'])           # scope: centre occluded
        c0 = L.poses3()['centre']; q = [c0[0] - .4] + c0[1:]
        self.assertTrue(v.floor(q, st, xy)['ok'])                              # scope: dj1 -.4 visible

    def test_build_look_vs_centre(self):
        fc = json.loads((RUN3 / 'd5/fcl.json').read_text())
        nom = lambda s: s['front_x'] == .069 and s['psi'] == 0. and s['e'] == 0.
        rows = []
        for r in fc['rows']:
            if r.get('passed') and nom(r['stance']) and r['cand'] in ('F', 'T', 'TL'):
                pack = r['combo'].startswith('choco')
                rows.append(dict(cand=r['cand'], stance=r['stance'], combo=r['combo'], tag_ok_both_depths=True,
                                 floor_centre=dict(ok=not pack), look=dict(dj1=-.4) if pack else None,
                                 stage1=[dict(d1=d1, floor_ok=True) for d1 in np.round(np.arange(.10, .301, .02), 2)]))
        sets, vis = L.build(RUN3, dict(rows=rows))
        packs = lambda S: [k for k in S if k[0] == 'strict' and k[2].startswith('choco')]
        self.assertTrue(packs(sets['look'])); self.assertFalse(packs(sets['centre']))


if __name__ == '__main__':
    unittest.main()
