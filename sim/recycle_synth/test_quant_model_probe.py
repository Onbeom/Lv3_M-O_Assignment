import unittest
import numpy as np
from quant_model_probe import compare_features
class CompareTests(unittest.TestCase):
    def test_identity_and_scaled(self):
        x=np.ones((3,960));r=compare_features(x,x*2)
        np.testing.assert_allclose(r['cosine'],1.);np.testing.assert_allclose(r['relative_l2'],1.)
    def test_reject_shape_nonfinite_and_zero(self):
        x=np.ones((3,960))
        for y in (np.ones((2,960)),x*float('nan'),x*0):
            with self.assertRaises(ValueError):compare_features(x,y)
if __name__=='__main__':unittest.main()
