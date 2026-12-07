import unittest
import numpy as np
from quant_kernel_probe import relative_error

class KernelMathTests(unittest.TestCase):
    def test_exact_and_known_relative_error(self):
        self.assertEqual(relative_error([1,2],[1,2])['relative_l2'],0.)
        self.assertAlmostEqual(relative_error([1,2],[1.01,2.02])['relative_l2'],.01)
    def test_invalid_outputs_fail(self):
        for a,b in (([],[]),([0],[0]),([1],[float('nan')]),([1],[1,2])):
            with self.assertRaises(ValueError):relative_error(a,b)

if __name__=='__main__':unittest.main()
