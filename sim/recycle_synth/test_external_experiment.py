import copy
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from external_consumer import digest
from external_experiment import prepared_rows,extract

PREP=Path(__file__).resolve().parents[2]/'artifacts/external_training_v1/prepared'

class ExperimentTests(unittest.TestCase):
    def test_actual_prepared_data_frozen_counts(self):
        rows,meta=prepared_rows(PREP)
        self.assertEqual(len(rows),93);self.assertEqual(sum(r['role']=='train' for r in rows),60)
        self.assertEqual(len(meta['excluded_geometry_ids']),20)
    def test_tampered_preprocessing_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp);(p/'samples.jsonl').write_text('')
            meta=json.loads((PREP/'preprocessing.json').read_text());meta['prepared_samples_sha256']=digest(p/'samples.jsonl');meta['margin']=0
            (p/'preprocessing.json').write_text(json.dumps(meta))
            with self.assertRaisesRegex(ValueError,'spec mismatch'):prepared_rows(p)
    def test_busy_gpu_exits_before_model_and_records_failure(self):
        with tempfile.TemporaryDirectory() as tmp:
            out=Path(tmp)/'run'
            with patch('external_experiment.gpu_info',return_value={'free_mib':7000,'total_mib':8151,'compute_processes':['123 existing']}):
                with self.assertRaisesRegex(RuntimeError,'GPU guard blocked'):extract(PREP,out)
            status=json.loads((out/'extraction.json').read_text());self.assertEqual(status['status'],'error')
            self.assertFalse((out/'features.npz').exists())
            self.assertEqual(status['gpu_before']['compute_processes'],['123 existing'])

if __name__=='__main__':unittest.main()
