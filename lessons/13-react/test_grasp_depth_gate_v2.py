import hashlib, json, unittest
from pathlib import Path
import grasp_depth_gate_v2 as G

RUN = Path(__file__).resolve().parents[2] / 'artifacts/d5_drop_contract_v1_run2/m3'


class GateV2(unittest.TestCase):
    def test_pokeball_standing_horizontal_5mm(self):
        for it in ('pokeball_soda220', 'pokeball_soda220_label', 'pokeball_soda220_nolabel'):
            self.assertTrue(G.check(it, 'standing', 0., .005)['ok'])
            self.assertFalse(G.check(it, 'standing', 0., .0051)['ok'])
            self.assertTrue(G.check(it, 'standing', .04, 0.)['ok'])
            self.assertFalse(G.check(it, 'standing', .8, 0.)['ok'])          # standing .8 not used

    def test_unknown_inputs_rejected(self):
        for kw in (dict(phi_g=None, depth_toward_palm_m=0.), dict(phi_g=0., depth_toward_palm_m=None),
                   dict(phi_g=float('nan'), depth_toward_palm_m=0.), dict(phi_g=True, depth_toward_palm_m=0.)):
            self.assertFalse(G.check('coke250', 'standing', **kw)['ok'])
        self.assertFalse(G.check('coke250', 'sideways', 0., 0.)['ok'])

    def test_neck_and_choco_rules(self):
        self.assertFalse(G.check('pokeball_soda220', 'standing', 0., 0., neck=True)['ok'])
        self.assertFalse(G.check('chocoemong190_choco', 'lying', 1.0, 0.)['ok'])        # orientation unknown
        self.assertTrue(G.check('chocoemong190_matcha', 'lying', 1.0, .01, orient='50y')['ok'])
        self.assertFalse(G.check('chocoemong190_matcha', 'lying', .8, 0., orient='37y')['ok'])
        self.assertFalse(G.check('chocoemong190_choco', 'standing', 0., 0., orient='50y')['ok'])
        self.assertFalse(G.check('chocoemong190_choco', 'standing', .8, 0., orient='50y')['ok'])

    def test_table_matches_k2p(self):
        k = json.loads((RUN / 'k2p.json').read_bytes()); g = json.loads((RUN / 'grasp_feasibility.json').read_bytes())
        self.assertEqual(hashlib.sha256((RUN / 'k2p.json').read_bytes()).hexdigest()[:12], G.SOURCE['k2p_sha256_12'])
        for (it, po, ph), lim in G.LIMIT_MM.items():
            key = f'{it}/{po}/g{ph}'
            self.assertGreater(g[key]['n_ok'], 0, key)
            row = k['rows'][key]; ok = None
            for d in (0, 5, 10, 20):
                if row[f'dx{-d}mm' if d else 'dx0mm']['pass']: ok = d
                else: break
            self.assertEqual(ok, lim, key)


if __name__ == '__main__':
    unittest.main()
