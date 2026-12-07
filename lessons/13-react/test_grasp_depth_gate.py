import unittest
import grasp_depth_gate as G


class Gate(unittest.TestCase):
    def test_pokeball_standing(self):
        for item in ('pokeball_soda220', 'pokeball_soda220_label', 'pokeball_soda220_nolabel'):
            self.assertFalse(G.check(item, 'standing')['ok'])                       # no evidence -> reject
            self.assertFalse(G.check(item, 'standing', float('nan'))['ok'])
            self.assertFalse(G.check(item, 'standing', True)['ok'])
            self.assertFalse(G.check(item, 'standing', .0051)['ok'])
            self.assertTrue(G.check(item, 'standing', .005)['ok'])
            self.assertTrue(G.check(item, 'standing', 0.)['ok'])

    def test_not_gated(self):
        self.assertTrue(G.check('pokeball_soda220', 'lying')['ok'])
        self.assertTrue(G.check('coke250', 'standing')['ok'])
        self.assertTrue(G.check('chocoemong190', 'standing', .02)['ok'])


if __name__ == '__main__':
    unittest.main()
