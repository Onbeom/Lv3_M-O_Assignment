"""Tests for d5_drop_look_robust_v1 (run6, Lv3 L3-41 Y2). Model only."""
import sys, unittest
from pathlib import Path
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE / 'nav_cfg/real_maps'))
import d5_drop_look_robust_v1 as R
import d5_drop_contract_v2 as C2


class T(unittest.TestCase):
    def test_levels_are_run3_j3_levels(self):
        self.assertEqual(R.LEVELS, C2.PREREG['j3_tol_levels'])

    def test_subject(self):
        self.assertEqual(R.SUBJECT, 'chocoemong190_50y/lying/g0.8')

    def test_look_rule_reused(self):
        self.assertIs(R.L.order, R.L.order); self.assertEqual(R.L.LOOK_FCL_MAX, 8); self.assertIn('item_bin', R.L.GATED)


if __name__ == '__main__':
    unittest.main()
