import unittest
import numpy as np
from diagnose_external_features import select_train,compare_array

class DiagnosticTests(unittest.TestCase):
    def test_train_only_deterministic_selection(self):
        rows=[dict(id='val:first',label='can',role='external_val')]
        for cls in ('can','pet','pack'):
            rows.extend([dict(id=cls+':b',label=cls,role='train'),dict(id=cls+':a',label=cls,role='train')])
        self.assertEqual([r['id'] for r in select_train(rows)],['can:a','pet:a','pack:a'])
        self.assertEqual(select_train(rows),select_train(rows[::-1]))
    def test_equality_tolerance_shape_dtype_nonfinite(self):
        a=np.zeros(4,np.float32)
        self.assertTrue(compare_array(a,a)['pass'])
        self.assertFalse(compare_array(a,a+1e-4,1e-5)['pass'])
        for b in (np.zeros(3,np.float32),np.zeros(4,np.float64),np.full(4,np.nan,np.float32)):
            with self.assertRaises(ValueError):compare_array(a,b)
    def test_missing_train_class_refuses(self):
        with self.assertRaises(ValueError):select_train([dict(id='v',label='can',role='external_val')])

if __name__=='__main__':unittest.main()
