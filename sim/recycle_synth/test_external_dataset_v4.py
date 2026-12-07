import json, sys, tempfile, unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import external_dataset_v4 as v4   # noqa: E402
from external_dataset_v3 import sha   # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
V3 = ROOT / 'artifacts/external_waste_v3/index_v3'
REVIEW = ROOT / 'artifacts/external_waste_v3/taco_review_v1'
VISUAL = ROOT / 'artifacts/external_waste_v3/cross_dataset_visual_check.json'


class Real(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.t = Path(cls.tmp.name)
        cls.before = {p: sha(p) for p in [*V3.iterdir(), REVIEW / 'decisions.json', REVIEW / 'sheets_index.json']}
        cls.rows = v4.load_rows(V3 / 'manifest.jsonl')
        cls.regroup = cls.t / 'regroup.json'
        cls.regroup.write_text(json.dumps(v4.desk_regroup(cls.rows)))
        cls.out = cls.t / 'v4'
        v4.build(V3, REVIEW, cls.regroup, VISUAL, cls.out)
        cls.new = v4.load_rows(cls.out / 'manifest.jsonl')

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_inputs_unchanged(self):
        self.assertEqual({p: sha(p) for p in self.before}, self.before)

    def test_wrong_regroup_stops_before_output(self):
        bad = self.t / 'bad.json'
        bad.write_text(json.dumps(v4.desk_regroup(self.rows)[1:]))
        with self.assertRaises(ValueError):
            v4.build(V3, REVIEW, bad, VISUAL, self.t / 'x1')
        self.assertFalse((self.t / 'x1').exists())

    def test_wrong_decisions_sha_stops_before_output(self):
        with self.assertRaises(ValueError):
            v4.build(V3, REVIEW, self.regroup, VISUAL, self.t / 'x2', decisions_sha='0' * 64)
        self.assertFalse((self.t / 'x2').exists())

    def test_existing_out_refused(self):
        with self.assertRaises(FileExistsError):
            v4.build(V3, REVIEW, self.regroup, VISUAL, self.out)

    def test_desk_set_and_counts(self):
        reg = json.loads((self.out / 'registry.json').read_text())
        self.assertEqual(reg['taco_role_changes_v4'], 6)
        self.assertEqual(reg['taco_accepted_label_role']['pack']['holdout'], 4)
        self.assertEqual(reg['taco_accepted_label_role']['pet']['holdout'], 28)
        desk = [r for r in self.new if r.get('source_group') == v4.DESK_GROUP]
        self.assertEqual({r['role'] for r in desk}, {'train'})
        self.assertEqual({r['source_member'] for r in desk}, set(v4.DESK_PHOTOS))
        self.assertIn('Other batches were not checked', reg['limitations'].replace('other batches', 'Other batches'))

    def test_no_relabel_no_training_reject_flags(self):
        old = {r['id']: r for r in self.rows}
        for r in self.new:
            self.assertEqual(r['label'], old[r['id']]['label'])
            if r['dataset'] == 'TACO':
                self.assertFalse(r['training_candidate'])
                self.assertFalse(r['training_eligible'])
                self.assertEqual(r['excluded'], not r['eval_included'])
                if r['excluded']:
                    self.assertFalse(r['usable_as_negative'])
                    self.assertTrue(r['reason_code'] and r['reject_reason'])
            else:
                self.assertEqual(r, old[r['id']])
        codes = [r['reason_code'] for r in self.new if r.get('excluded')]
        self.assertEqual(codes.count('pet_full_sleeve'), 10)
        self.assertEqual(codes.count('pet_opaque_body'), 4)
        self.assertEqual(len(codes), 101)


class Closure(unittest.TestCase):
    def test_group_pulling_unapproved_photo_fails(self):
        rows = [dict(dataset='TACO', source_member=v4.DESK_PHOTOS[0], source_group='g', annotation_id=1, label='pet',
                     role='train'),
                dict(dataset='TACO', source_member='TACO/data/batch_6/000999.JPG', source_group='g', annotation_id=2,
                     label='pet', role='holdout')]
        with self.assertRaises(ValueError):
            v4.desk_regroup(rows)


if __name__ == '__main__':
    unittest.main()
