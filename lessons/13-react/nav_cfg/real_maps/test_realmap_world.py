#!/usr/bin/env python3
"""Tests for realmap_world (14번 A, nominal, non-ROS)."""
import json
import math
import shutil
import tempfile
import unittest
from pathlib import Path

import numpy as np

import realmap_world as RW
import se2_fixture_v2 as SE


class RealmapWorld(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.layout = json.loads(RW.LAYOUT.read_text())
        cls.worlds = {L: RW.build(L, cls.layout) for L in 'ABC'}

    def test_all_checks_pass(self):
        for L, w in self.worlds.items():
            c = RW.check(w, self.layout)
            self.assertTrue(all(c.values()), (L, c))

    def test_inverse_fit_matches_se2_fixture(self):
        for L in 'ABC':
            fit = self.layout['fits'][L]
            for p in ([2.2, .5], [.55, .55], [1.35, .79]):
                np.testing.assert_allclose(RW.to_map(p, fit), SE.to_map(p, fit), atol=1e-12)
                np.testing.assert_allclose(RW.to_layout(RW.to_map(p, fit), fit), p, atol=1e-12)

    def test_unknown_and_occupied_blocked(self):
        w = self.worlds['A']; cls, res_c = w['cls'], w['res_c']
        for val in (-1, 100):
            r, c = [int(v[0]) for v in np.nonzero(cls == val)]
            y, x = (r + .5) * res_c, (c + .5) * res_c
            self.assertTrue(w['base'][int(y // RW.RES), int(x // RW.RES)])

    def test_tape_zones_not_in_grid(self):
        for w in self.worlds.values():
            for z in w['zones'].values():
                cx, cy = np.array(z['centre_map']) - w['origin']
                self.assertFalse(w['grid'][int(cy // RW.RES), int(cx // RW.RES)])
                self.assertFalse(z['in_grid']); self.assertFalse(z['lidar_visible'])

    def test_world_is_map_plus_bins_only(self):
        for w in self.worlds.values():
            extra = w['grid'] & ~w['base']
            self.assertGreater(extra.sum(), 0)
            # every extra cell touches one of the bin rectangles
            for r, c in zip(*np.nonzero(extra)):
                box = np.array([[c, r], [c + 1, r], [c + 1, r + 1], [c, r + 1]], float) * RW.RES
                self.assertTrue(any(RW._touches(np.array(b['corners_map']) - w['origin'], box) for b in w['bins'].values()))
            for b in w['bins'].values():
                self.assertEqual(b['position'], 'nominal_layout_fit_inverse')

    def test_bin_size_and_yaw(self):
        for L, w in self.worlds.items():
            for b in w['bins'].values():
                p = np.array(b['corners_map'])
                self.assertAlmostEqual(np.linalg.norm(p[1] - p[0]), .196, places=5)  # corners stored rounded to 1e-6
                self.assertAlmostEqual(np.linalg.norm(p[2] - p[1]), .246, places=5)
                self.assertAlmostEqual(b['yaw_map_rad'], -math.radians(self.layout['fits'][L]['deg']), places=6)

    def test_start_clear(self):
        for w in self.worlds.values():
            self.assertGreater(w['start_clearance'], 0.)

    def test_check_detects_uncovered_source_cell(self):
        w = dict(self.worlds['B']); base = w['base'].copy()
        r, c = [int(v[0]) for v in np.nonzero(w['cls'] == 100)]
        y, x = (r + .5) * w['res_c'], (c + .5) * w['res_c']
        base[int(y // RW.RES), int(x // RW.RES)] = False
        w['base'] = base; w['grid'] = base.copy()
        self.assertFalse(RW.check(w, self.layout)['source_blocked_covered'])

    def test_check_detects_spurious_block(self):
        w = dict(self.worlds['B']); base = w['base'].copy()
        z = np.array(w['zones']['T1']['centre_map']) - w['origin']
        base[int(z[1] // RW.RES), int(z[0] // RW.RES)] = True
        w['base'] = base
        self.assertFalse(RW.check(w, self.layout)['fine_blocked_within_1_cell'])

    def test_check_detects_blocked_start(self):
        w = dict(self.worlds['C']); g = w['grid'].copy()
        sx, sy = np.array(w['start_map'][:2]) - w['origin']
        g[int(sy // RW.RES), int(sx // RW.RES)] = True
        w['grid'] = g
        w['start_clearance'] = RW.CM.clearance(g, RW.RES, [sx, sy, w['start_map'][2]])
        self.assertFalse(RW.check(w, self.layout)['start_clearance_positive'])

    def test_sha_mismatch_refused(self):
        with tempfile.TemporaryDirectory() as d:
            for f in RW.MAPS_DIR.iterdir(): shutil.copy(f, d)
            p = Path(d) / 'p3_A.pgm'; b = bytearray(p.read_bytes()); b[-1] ^= 1; p.write_bytes(bytes(b))
            with self.assertRaisesRegex(ValueError, 'SHA'):
                RW.load_source('A', d)

    def test_write_new_folder_round_trip(self):
        with tempfile.TemporaryDirectory() as d:
            m = RW.write('B', d, self.layout)
            self.assertTrue(m['all_checks_pass']); self.assertEqual(m['status'], 'nominal')
            self.assertFalse(m['operational_verified'])
            self.assertIn('명목', m['bin_note'])
            g = np.load(Path(d) / 'B' / 'collision_grid.npy')
            np.testing.assert_array_equal(g, self.worlds['B']['grid'])
            with self.assertRaises(FileExistsError):
                RW.write('B', d, self.layout)


if __name__ == '__main__':
    unittest.main()
