import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import numpy as np
import run_quant_models as runner

class ModelSupervisorTests(unittest.TestCase):
    def exercise(self,case):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);base=root/'artifacts/quantization_v1';base.mkdir(parents=True)
            head=root/'artifacts/external_training_v1/ridge';head.mkdir(parents=True);np.savez(head/'ridge.npz',dummy=[1])
            calls=[];reference=np.ones((3,960),np.float32)
            def fake(command,env,cwd,log,result):
                mode=command[2];calls.append('start:'+mode)
                if mode=='fp16' and case=='failure':calls.append('exit:'+mode);return dict(status='error',child_exited=True)
                out=Path(command[-1]);out.mkdir()
                x=reference.copy()
                if mode=='fp16' and case=='drift':x+=.1
                np.savez(out/'features.npz',x=x,ids=np.array(['a','b','c']))
                rec=dict(status='complete',sample_ids=['a','b','c'],feature_sha256=runner.digest(out/'features.npz'),
                    input_hashes=[{'input':'same'}],prompt='same',peak_allocated_mib=1,peak_reserved_mib=1,parameter_bytes=1,latency_ms=[1,1,1],wall_time_s=1)
                if mode=='int8' and case=='input_mismatch':rec['input_hashes']=[{'input':'different'}]
                (out/'probe.json').write_text(json.dumps(rec));calls.append('exit:'+mode)
                return dict(status='complete',child_exited=True)
            with patch.object(runner,'ROOT',root),patch.object(runner,'load_input',return_value=([],reference,{})),patch.object(runner,'supervise',side_effect=fake),patch.object(runner,'scores',return_value=np.zeros((3,4))),contextlib.redirect_stdout(io.StringIO()):
                if case=='normal':runner.main()
                else:
                    with self.assertRaises((RuntimeError,ValueError)):runner.main()
            saved=json.loads((base/'model_probe1/comparison.json').read_text())
            return calls,saved
    def test_fp16_failure_never_starts_int8(self):
        calls,r=self.exercise('failure');self.assertEqual(calls,['start:fp16','exit:fp16']);self.assertEqual(r['status'],'error')
    def test_fp16_cache_drift_never_starts_int8(self):
        calls,r=self.exercise('drift');self.assertEqual(calls,['start:fp16','exit:fp16']);self.assertEqual(r['status'],'error')
    def test_sequential_children(self):
        calls,r=self.exercise('normal');self.assertEqual(calls,['start:fp16','exit:fp16','start:int8','exit:int8']);self.assertEqual(r['status'],'complete')
    def test_input_mismatch_stops_comparison(self):
        calls,r=self.exercise('input_mismatch');self.assertEqual(r['status'],'error');self.assertNotIn('feature_difference',r)

if __name__=='__main__':unittest.main()
