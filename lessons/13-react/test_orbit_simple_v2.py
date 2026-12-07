"""orbit_simple_v2 순수 부분 시험(ROS·로봇 없음). 실물 사진이 있으면 그것으로도 시험."""
import json
import math
import unittest
from pathlib import Path

import numpy as np

import orbit_auto_roi as ar
from orbit_simple_mock import K, T_BC, render
from arm_watch import Watch
from orbit_simple_v2 import TRACK_STEP, arm_alarm, close_gaps, corrected_target, still_lost

REAL = Path(__file__).resolve().parents[2] / 'artifacts/orbit_real_v1/chocoemong190_choco_standing_20261207-143144'
POSE = (0.0, 0.0, 0.0)


def merged(*depths):
    a = np.stack([np.where(d == 0, 65535, d) for d in depths]).min(0)
    return np.where(a == 65535, 0, a).astype(np.uint16)


def look(*objs, T=T_BC):
    return ar.find_roi(merged(*[render(POSE, (x, y), r, h)[1] for x, y, r, h in objs]), K, T, (0, 0))


class AutoRoi(unittest.TestCase):
    def test_one_standing(self):
        f = look((.05, .60, .026, .133))
        self.assertTrue(f['ok'], f)
        self.assertAlmostEqual(f['candidates'][0]['top'], .133, delta=.006)

    def test_low_item(self):
        self.assertTrue(look((.05, .60, .03, .04))['ok'])

    def test_empty_floor(self):
        f = look((50., 50., .026, .133))
        self.assertFalse(f['ok'])
        self.assertIn('없음', f['reason'])

    def test_two_items_refused(self):
        f = look((.05, .58, .026, .133), (-.10, .62, .026, .12))
        self.assertFalse(f['ok'], f)
        self.assertEqual(len(f['candidates']), 2)

    def test_tall_thing_refused(self):
        self.assertFalse(look((.05, .60, .03, .40))['ok'])

    def test_tilted_tf(self):           # 실물처럼 카메라 기울기 TF가 4° 틀려도 높이를 맞게 잰다
        a = math.radians(4)
        R = np.eye(4)
        R[1:3, 1:3] = [[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]
        f = look((.05, .60, .026, .133), T=R @ np.asarray(T_BC))
        self.assertTrue(f['ok'], f)
        self.assertAlmostEqual(f['candidates'][0]['top'], .133, delta=.008)

    def test_combine(self):
        ok = dict(ok=True, roi=(100, 80, 80, 130), reason='', candidates=[dict(xy=(.1, .6))])
        self.assertEqual(ar.combine([ok] * 10)[0], (100, 80, 80, 130))
        self.assertIsNone(ar.combine([ok] * 7 + [dict(ok=False, roi=None, reason='x')] * 3)[0])
        self.assertIsNone(ar.combine([ok] * 9 + [dict(ok, candidates=[dict(xy=(.2, .6))])])[0])

    def test_merge_parts(self):
        c = lambda x, px, roi, top: dict(xy=(x, .5), px=px, roi=roi, top=top, width=.03)
        one = ar.merge_parts([c(.1, 1500, (120, 132, 96, 134), .17), c(.12, 300, (158, 328, 66, 54), .043)], [])
        self.assertEqual((len(one), one[0]['roi'], one[0]['xy']), (1, (120, 132, 104, 250), (.1, .5)))
        self.assertEqual(len(ar.merge_parts([c(.1, 1500, (0, 0, 9, 9), .17), c(.2, 300, (50, 0, 9, 9), .1)], [])), 2)
        self.assertEqual(ar.merge_parts([], [c(.1, 200, (0, 0, 9, 9), .1)]), [])

    @unittest.skipUnless(REAL.exists(), '실물 사진 없음')
    def test_real_frames(self):
        from PIL import Image
        cam = json.loads((REAL / 'camera_info.json').read_text())['k']
        for s in (REAL / 'frames.jsonl').read_text().splitlines():
            r = json.loads(s)
            f = ar.find_roi(np.array(Image.open(REAL / 'depth' / f"{r['i']:06d}.png")), cam, r['cam_to_odom'], r['odom'][:2])
            self.assertTrue(f['ok'], (r['i'], f))
            self.assertAlmostEqual(f['candidates'][0]['top'], .118, delta=.012)


class Correct(unittest.TestCase):
    def test_small_step(self):
        t, ok = corrected_target((0, 0), (.02, 0))
        self.assertTrue(ok)
        self.assertAlmostEqual(t[0], .01)

    def test_step_cap(self):
        t, ok = corrected_target((0, 0), (.09, 0))
        self.assertTrue(ok)
        self.assertAlmostEqual(t[0], TRACK_STEP)

    def test_far_is_other_object(self):
        self.assertEqual(corrected_target((0, 0), (.15, 0)), ((0, 0), False))

    def test_sensor_never_returns(self):
        g = close_gaps(dict(odom=.1, js=.08, scan=.2), dict(odom=99.9, js=60., scan=99.9), 100.)
        self.assertAlmostEqual(g['js'], 40.)
        self.assertAlmostEqual(g['odom'], .1)

    def test_still_stops_when_lost(self):
        self.assertIsNone(still_lost(dict(odom=99.5, js=99.2, scan=99.1), 100.))
        self.assertIn('js', still_lost(dict(odom=99.9, js=98.9, scan=99.9), 100.))

    def test_alarm_text(self):
        for r in ('arm_moved(0.1 rad)', 'sensor_lost(js 1.1 s)', 'sensor_stale(x)'):
            self.assertIn('받치', arm_alarm(r))
        self.assertIsNone(arm_alarm('lap_complete'))


class ArmWatch(unittest.TestCase):
    P = [2.09, -.25, 1.73, -.78]

    def test_lost_and_back(self):
        w = Watch(); w.update(0., self.P, [0] * 4)
        self.assertEqual(w.check(.9), [])
        self.assertIn('안 옵니다', w.check(1.1)[0])
        w.update(1.2, self.P, [0] * 4)
        self.assertEqual(w.check(1.3), [])

    def test_never_started_is_not_alarm(self):
        self.assertEqual(Watch().check(50.), [])

    def test_sag(self):
        w = Watch(); w.update(0., self.P, [0] * 4); w.update(.1, [2.09, -.19, 1.73, -.78], [0] * 4)
        self.assertIn('joint2', w.check(.2)[0])

    def test_current_needs_duration(self):
        w = Watch()
        for i in range(60):
            w.update(i * .1, self.P, [0, 950, 0, 0])
            if i * .1 < 1.9:
                self.assertEqual(w.check(i * .1), [])
        self.assertIn('전류', w.check(5.9)[0])

    def test_voltage(self):
        w = Watch(); w.update(0., self.P, [0] * 4, 11.2)
        self.assertIn('전압', w.check(.1)[0])

    def test_hold_time(self):
        w = Watch(hold_limit=600.); w.update(0., self.P, [0] * 4); w.update(601., self.P, [0] * 4)
        self.assertIn('접', w.check(601.)[0])


if __name__ == '__main__':
    unittest.main()
