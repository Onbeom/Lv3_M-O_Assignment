"""L3-17 sag criteria judge(): new contact, lidar approved/penetration, self >= 8 mm, j1 rule, near-fold flag."""
import unittest
import capture_sag_criteria as C

S = [(0, [2546, 692, 3535, 2510], 0), (1, [2546, 692, 3479, 2510], 0), (2, [2603, 1886, 3178, 1540], 0)]
START = [2546, 692, 3535, 2510]


class T(unittest.TestCase):
    def j(self, base, rows):
        return C.judge(S, base, {'d': rows}, START)

    def test_clean(self):
        b = [{'base_scan~link5': .005, 'link2~link5': .02}] * 3
        r = self.j([b[0], b[1], {'link2~link5': .02}], [{'base_scan~link5': .004, 'link2~link5': .015}, b[1], {'link2~link5': .02}])
        self.assertTrue(r['ok'], r)

    def test_failures(self):
        base = [{'base_scan~link5': -.002, 'base_scan~link4': .02, 'link2~link5': .012}, {'link3~link5': .001}, {'base_scan~gripper_left_link': .012}]
        rows = [{'base_scan~link5': -.003, 'base_scan~link4': .009, 'link2~link5': .0079}, {'link3~link5': -.001},
                {'base_scan~gripper_left_link': .009}]
        r = self.j(base, rows)
        self.assertFalse(r['ok'])
        self.assertEqual(r['lidar_bad']['n'], 2)              # approved pair penetrates deeper + non-approved pair < 10 mm
        self.assertEqual(r['self_below_8mm']['n'], 1)
        self.assertEqual(r['new_contact']['n'], 1)            # link3~link5 .001 -> -.001
        self.assertEqual(r['lidar_after_j1_below_10']['n'], 1)
        self.assertEqual(r['j1_first_sample'], 2)
        self.assertEqual(r['self_below_10mm_outside_near_fold'], [])


if __name__ == '__main__':
    unittest.main()
