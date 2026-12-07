import unittest
import numpy as np
from external_ridge import fit,predictions,scores,report

class RidgeTests(unittest.TestCase):
    def test_primal_dual_objective_and_normal_residual(self):
        rng=np.random.default_rng(31);x=rng.normal(size=(13,6));y=np.array([0]*5+[1]*3+[2]*3+[3]*2)
        model=fit(x,y);z=(x-model['mean'])/model['std'];w=len(y)/(4*np.bincount(y)[y])
        target=2*np.eye(4)[y]-1;design=np.column_stack([z,np.ones(len(z))])
        penalty=np.diag([1.]*x.shape[1]+[0.])
        primal=np.linalg.solve(design.T@(w[:,None]*design)+penalty,design.T@(w[:,None]*target))
        np.testing.assert_allclose(model['coef'],primal[:-1],atol=1e-10)
        np.testing.assert_allclose(model['intercept'],primal[-1],atol=1e-10)
        residual=design@primal-target
        expected=np.sum(w[:,None]*residual**2)+np.sum(primal[:-1]**2)
        self.assertAlmostEqual(float(model['objective']),expected,places=9)
        self.assertLess(float(model['gradient_max']),1e-9)
    def test_zero_variance_missing_class_nonfinite(self):
        x=np.column_stack([np.arange(8),np.ones(8)]);y=np.array([0,1,2,3]*2);m=fit(x,y)
        self.assertEqual(m['std'][1],1);self.assertTrue(np.isfinite(scores(m,x)).all())
        with self.assertRaises(ValueError):fit(x,np.zeros(8,dtype=int))
        x=x.astype(float);x[0,0]=np.nan
        with self.assertRaises(ValueError):fit(x,y)
    def test_val_cannot_change_train_statistics_and_tie_order(self):
        x=np.zeros((8,3));y=np.array([0,1,2,3]*2);m=fit(x,y)
        np.testing.assert_array_equal(m['mean'],[0,0,0])
        self.assertEqual(predictions(m,np.full((1,3),999))[0],0)
        self.assertEqual(scores(m,np.zeros((1,3))).shape,(1,4))
        with self.assertRaises(ValueError):scores(m,np.zeros((1,2)))
    def test_metrics_other_false_accept_and_confusion(self):
        r=report(np.array([0,1,2,3,3]),np.array([0,3,2,0,3]))
        self.assertEqual(r['correct'],3);self.assertEqual(r['other_false_accept']['rate'],.5)
        self.assertEqual(r['target_false_reject']['count'],1);self.assertEqual(r['per_class']['other']['n'],2)
        self.assertLess(r['accuracy_wilson95'][0],.6);self.assertGreater(r['accuracy_wilson95'][1],.6)

if __name__=='__main__':unittest.main()
