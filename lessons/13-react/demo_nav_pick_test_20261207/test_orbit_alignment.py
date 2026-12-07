import math
from pathlib import Path
import tempfile
import unittest

from orbit_alignment_test import AlignExperiment, simulate, review_gate, validate_capture_args, saver_variant


class AlignmentTests(unittest.TestCase):
    def test_original_stalls_in_an_assumed_deadband(self):
        r = simulate('original')
        self.assertEqual(r['reason'], 'model_timeout')
        self.assertGreater(abs(r['trace'][-1]['error_deg']), 3.)

    def test_experiment_reaches_same_tolerance_in_that_model(self):
        r = simulate('test')
        self.assertEqual(r['reason'], 'aligned')
        self.assertLessEqual(abs(r['trace'][-1]['error_deg']), 3.)
        self.assertLess(max(abs(x['commanded_wz']) for x in r['trace']), .151)

    def test_unmovable_wheels_stop(self):
        r = simulate('test', deadband=.20)
        self.assertEqual(r['reason'], 'alignment_no_progress_3s')
        self.assertLess(r['trace'][-1]['t'], 3.2)

    def test_wrong_feedback_direction_stops(self):
        self.assertEqual(simulate('test', yaw_scale=-1.)['reason'], 'alignment_no_progress_3s')

    def test_both_directions(self):
        for initial in (-9.1, 9.1):
            self.assertEqual(simulate('test', initial_deg=initial)['reason'], 'aligned')

    def test_nonfinite_rejected(self):
        with self.assertRaises(RuntimeError):
            AlignExperiment()(math.nan, 0.)

    def test_full_deadline_even_with_progress(self):
        class C:
            t = 0.
            def __call__(self): return self.t
        c = C(); ctl = AlignExperiment(c)
        ctl(2., 0.)
        for t in range(1, 21):
            c.t = t; ctl(2. - t * .01, 0.)
        c.t = 20.1
        with self.assertRaisesRegex(RuntimeError, 'deadline'):
            ctl(1.7, 0.)

    def test_no_receipt_no_real_execution(self):
        with self.assertRaisesRegex(ValueError, 'receipt'):
            review_gate(None, Path('unused'), Path('unused'))

    def test_no_weakened_bounds(self):
        for args in (['--no-ring-check'], ['--v', '.08'], ['--arm-tol', '.1'],
                     ['--r-min', '.2'], ['--r-tol', '.2'], ['--v', 'nan'], ['--r-max', '1.2'],
                     ['--front-stop', '.2'], ['--ring-pad', '0'], ['--margin-px', '0'],
                     ['--laps', '2'], ['--hz', '15']):
            with self.subTest(args=args), self.assertRaises(ValueError):
                validate_capture_args(args)
        validate_capture_args(['--item', 'chocoemong190', '--orientation', 'standing', '--dry'])

    def test_alignment_is_not_written_as_orbit_data(self):
        class Base:
            def __init__(self, root): self.root = root; self.rows = []
            def put(self, *args): self.rows.append(args)
            def close(self): pass
        with tempfile.TemporaryDirectory() as directory:
            saver = saver_variant(Base)(Path(directory))
            saver.put(0, None, None, {'phase': 'align'})
            saver.put(1, None, None, {'phase': 'orbit'})
            self.assertEqual(saver.alignment_skipped, 1)
            self.assertEqual(len(saver.rows), 1)
            self.assertEqual(saver.rows[0][0], 1)
            saver.close()
            self.assertTrue((Path(directory) / 'test_writer.json').is_file())

    def test_receipt_cannot_reuse_another_approved_scope(self):
        import json
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            file = root / 'input.py'; file.write_text('pass\n')
            receipt = root / 'review.json'
            receipt.write_text(json.dumps({'scope': 'old_capture', 'approved': True, 'review_turn': 'old'}))
            with self.assertRaises(ValueError): review_gate(receipt, file, file)


if __name__ == '__main__':
    unittest.main()
