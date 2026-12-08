"""Lv3 CAMERA-640x360-01 C2: camera_scale rule (s = fx / 605.850769) and fail-closed refusals."""
import unittest

import camera_scale as CS

K480 = [605.850769, 0, 324.365814, 0, 605.679871, 245.139175, 0, 0, 1]
K360 = [454.388, 0, 323.274, 0, 454.260, 183.854, 0, 0, 1]   # 640x480 K x .75, cx +80 (corner convention)


class T(unittest.TestCase):
    def test_reference_k_returns_input_unchanged(self):
        self.assertEqual(CS.length(40, K480, 640, 480), 40)
        self.assertEqual(CS.count(1500, K480, 640, 480), 1500)
        self.assertEqual(CS.point(324.0, 245.0, K480, 640, 480), (324.0, 245.0))
        self.assertEqual(CS.box((10, 20, 30, 40), K480, 640, 480), (10, 20, 30, 40))
        self.assertIsInstance(CS.length(40, K480, 640, 480), int)

    def test_640x360_scales(self):
        self.assertAlmostEqual(CS.scale(K360, 640, 360), .75, places=3)
        self.assertEqual(CS.length(40, K360, 640, 360), 30)
        self.assertEqual(CS.length(150, K360, 640, 360), 112)   # 112.5 -> banker's rounding 112
        self.assertEqual(CS.count(1500, K360, 640, 360), 844)   # 1500 * .5625 = 843.75
        u, v = CS.point(0, 0, K360, 640, 360)
        self.assertAlmostEqual(u, 80, delta=.2); self.assertAlmostEqual(v, 0, delta=.2)
        u, v = CS.point(640, 480, K360, 640, 360)
        self.assertAlmostEqual(u, 560, delta=.2); self.assertAlmostEqual(v, 360, delta=.2)
        b = CS.box((0, 0, 640, 480), K360, 640, 360)
        self.assertAlmostEqual(b[0], 80, delta=.2); self.assertAlmostEqual(b[2], 560, delta=.2)

    def test_refusals(self):
        for args in ((None, 640, 480), (K480[:8], 640, 480), (K480, None, 480),
                     (K480, 1280, 720),          # not a reviewed mode
                     (K480, 640, 360),           # 640x480 K on a 640x360 image
                     (K360, 640, 480),           # 640x360 K on a 640x480 image
                     ([0, 0, 320, 0, 0, 240, 0, 0, 1], 640, 480)):
            with self.assertRaises(CS.CameraScaleError):
                CS.length(40, *args)
        off = list(K360); off[2] = 360.   # principal point 40 px off centre
        with self.assertRaises(CS.CameraScaleError):
            CS.count(10, off, 640, 360)


if __name__ == '__main__':
    unittest.main()
