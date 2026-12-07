"""--item / --key-views recorder path and QC. File-only fixtures; no ROS or devices."""
import json, math, tempfile, unittest
from pathlib import Path
from PIL import Image
from capture_products import KeyViews, Writer
from capture_session_qc import audit
import orbit_capture_ros as ocr

TAU = 2 * math.pi


class KeyViewTests(unittest.TestCase):
    def test_every_12_deg_first_frame_marked_once(self):
        k = KeyViews(30); out = []
        for i in range(600):  # ~0.6 deg/frame over one lap
            v = k.mark(i * TAU / 590)
            if v is not None: out.append(v)
        self.assertEqual(out, list(range(30))); self.assertEqual(k.skipped, [])

    def test_jump_records_skipped_and_ignores_bad_progress(self):
        k = KeyViews(30)
        self.assertEqual(k.mark(0.), 0); self.assertIsNone(k.mark(float('nan'))); self.assertIsNone(k.mark(None))
        self.assertEqual(k.mark(3.5 * TAU / 30), 3); self.assertEqual(k.skipped, [1, 2])
        self.assertIsNone(k.mark(3.6 * TAU / 30)); self.assertIsNone(k.mark(-1.))
        for bad in (0, 361, 30.0):
            with self.assertRaises(ValueError): KeyViews(bad)


class WriterItemTests(unittest.TestCase):
    def test_item_path_and_meta(self):
        with tempfile.TemporaryDirectory() as t:
            w = Writer(t, 'can', 'standing', min_free_mb=0, item='coke250_nolabel', key_views=30)
            self.assertEqual(w.path.parent, Path(t) / 'can' / 'coke250_nolabel' / 'standing')
            m = json.loads((w.path / 'session.json').read_text())
            self.assertEqual((m['item'], m['key_views']), ('coke250_nolabel', 30)); w.close({})
            old = Writer(t, 'pet', 'lying', min_free_mb=0); self.assertEqual(old.path.parent, Path(t) / 'pet' / 'lying'); old.close({})
            for bad in ('Coke', '../x', 'a b', '1abc', 'a' * 33):
                with self.assertRaises(ValueError): Writer(t, 'can', 'standing', min_free_mb=0, item=bad)

    def test_cli_requires_item_for_execute(self):
        with self.assertRaises(SystemExit):
            ocr.main(['--execute', '--profile', 'p', '--urdf', 'u', '--roi', '1,2,3,4', '--product', 'can', '--orientation', 'lying'])
        for argv in (['--item', 'Bad'], ['--key-views', '0']):
            with self.assertRaises(SystemExit): ocr.main(argv)


class QcKeyViewTests(unittest.TestCase):
    def folder(self, p, keys, n=30):
        (p / 'session.json').write_text(json.dumps(dict(split_group='run', item='coke250', key_views=n)))
        rows = []
        for i in range(len(keys)):
            ident = f'{i:06d}'
            Image.new('RGB', (8, 8), (i, 0, 0)).save(p / (ident + '_rgb.png')); Image.new('I;16', (8, 8), 1000).save(p / (ident + '_depth.png'))
            rows.append(dict(id=ident, rgb_stamp=float(i), depth_stamp=float(i), joints_status='matched',
                             joints={j: 0. for j in ('joint1', 'joint2', 'joint3', 'joint4')}, session='c', width=8, height=8,
                             target_annotation='scene_original_no_bbox_or_mask', command={'progress_rad': i * TAU / len(keys)}, key_view=keys[i]))
        (p / 'frames.jsonl').write_text(''.join(json.dumps(r) + '\n' for r in rows))
        (p / 'completion.json').write_text(json.dumps(dict(exit_code=0, reason='lap_complete', cleanup_errors=[], observed_base_stop=True, saved_frames=len(rows))))

    def test_complete_key_views_pass(self):
        with tempfile.TemporaryDirectory() as t:
            keys = [k if j == 0 else None for k in range(30) for j in range(3)]
            self.folder(Path(t), keys); r = audit(t)
            self.assertEqual(r['status'], 'integrity_pass', r['problems'])
            self.assertEqual(r['key_views']['marked'], 30); self.assertEqual(r['item'], 'coke250')

    def test_missing_duplicate_invalid_fail(self):
        for keys, word in (([0, 1, None, 3] + list(range(4, 30)), 'key_view_missing:2'),
                           ([0, 0] + list(range(1, 30)), 'key_view_duplicate_or_nonmonotonic'),
                           (list(range(29)) + [30], 'key_view_invalid')):
            with tempfile.TemporaryDirectory() as t:
                self.folder(Path(t), keys); r = audit(t)
                self.assertEqual(r['status'], 'incomplete_or_failed'); self.assertTrue(any(word in x for x in r['problems']), (word, r['problems']))


if __name__ == '__main__':
    unittest.main()
