import json,subprocess,tempfile,unittest
from pathlib import Path
import numpy as np
from local_map_test import save
HERE=Path(__file__).resolve().parent
class Roundtrip(unittest.TestCase):
    def check(self,g):
        with tempfile.TemporaryDirectory() as t:
            root=Path(t)/'map';save(root,g,dict(resolution=.05,origin=[-1.,-2.,0.]))
            r=subprocess.run([str(HERE/'map_loader_roundtrip'),str(root/'local.yaml')],text=True,capture_output=True,check=True)
            d=json.loads(next(x[len('GRIDJSON '):] for x in r.stdout.splitlines() if x.startswith('GRIDJSON ')))
            actual=np.asarray(d['data']).reshape(d['height'],d['width']);np.testing.assert_array_equal(actual,g)
    def test_all_unknown_remains_unknown(self):self.check(np.full((4,5),-1))
    def test_mixed_states_preserved(self):self.check(np.array([[-1,0,100], [100,-1,0]]))
    def test_asymmetric_row_column_origin(self):self.check(np.array([[-1,100,100,100],[0,-1,0,100],[0,0,-1,100]]))
if __name__=='__main__':unittest.main()
