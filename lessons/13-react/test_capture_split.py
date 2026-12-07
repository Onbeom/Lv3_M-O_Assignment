"""Validation split: 6 x 6 deg stratified blocks, >=5 deg from any train frame, 10 % +- 1 %, seeded by run_id."""
import json, math, tempfile, unittest
from pathlib import Path
import capture_split as S


def make_run(d, run_id, n=1800, lap=360.):   # 5 Hz at ~1 deg/frame -> use 0.2 deg spacing for a dense check
    p = Path(d) / run_id; p.mkdir()
    with open(p / 'frames.jsonl', 'w') as f:
        for i in range(n):
            f.write(json.dumps(dict(id='%06d' % i, run_id=run_id, key_views=30, command=dict(progress_rad=math.radians(lap * i / n)))) + '\n')
    return p


class SplitTests(unittest.TestCase):
    def test_fraction_gap_and_strata(self):
        with tempfile.TemporaryDirectory() as d:
            for rid in ('20261204T010101Z-aaaaaa', '20261204T020202Z-bbbbbb', 'x'):
                r = S.split_run(make_run(d, rid))
                self.assertAlmostEqual(r['val_fraction'], .10, delta=.01)
                self.assertEqual([int(a // 60) for a, _ in r['blocks_deg']], list(range(6)))
                rows = [json.loads(x) for x in (Path(d) / rid / 'frames.jsonl').read_text().splitlines()]
                ang = {x['id']: math.degrees(x['command']['progress_rad']) for x in rows}
                val = [ang[k] for k, v in r['frames'].items() if v == 'val']; tr = [ang[k] for k, v in r['frames'].items() if v == 'train']
                gap = min(min(abs(a - b), 360 - abs(a - b)) for a in val for b in tr)
                self.assertGreaterEqual(gap, 5. - 1e-9)
                for a, b in r['blocks_deg']:   # key view (every 12 deg) inside each block
                    self.assertTrue(any(a <= k * 12 < b for k in range(30)), (a, b))

    def test_same_seed_same_result_and_no_overwrite(self):
        self.assertEqual(S.blocks('run-1'), S.blocks('run-1')); self.assertNotEqual(S.blocks('run-1'), S.blocks('run-2'))
        with tempfile.TemporaryDirectory() as d:
            p = make_run(d, 'r'); S.split_run(p)
            with self.assertRaises(FileExistsError): S.split_run(p)

    def test_short_lap_warns(self):
        with tempfile.TemporaryDirectory() as d:
            r = S.split_run(make_run(d, 'short', lap=300.))
            self.assertTrue(r['warnings'])


if __name__ == '__main__':
    unittest.main()
