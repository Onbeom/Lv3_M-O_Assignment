import unittest
import math
import numpy as np
from footprint_planning import World,overlaps
class FootprintTests(unittest.TestCase):
    def world(self):return World(np.zeros((80,80),bool),dict(resolution=.05,origin=[-2.,-2.,0]),(0,0,0),False)
    def test_sat_includes_touch_and_rotation(self):
        boxes=[[.3,0,.05,.05]]
        self.assertFalse(overlaps([0,0],0,.2,.1,boxes)[0]);self.assertTrue(overlaps([.1,0],0,.2,.1,boxes)[0])
        self.assertFalse(overlaps([.1,0],math.pi/2,.2,.1,boxes)[0])
    def test_asymmetric_rear_extent_and_unknown(self):
        w=self.world();w.blocked[40,35]=True # x[-.25,-.20],y[0,.05], intersects rear at-.205
        self.assertTrue(w.collides([0,0,0],0));self.assertFalse(w.collides([0,0,math.pi],0))
    def test_edge_checks_intermediate_obstacle_and_border(self):
        w=self.world();w.blocked[40,40]=True
        self.assertFalse(w.edge_clear((25,40,0),(55,40,0)))
        self.assertTrue(w.collides([1.99,0,0]))
    def test_free_rotation_edge(self):
        w=self.world();self.assertTrue(w.edge_clear((40,40,7),(40,40,0)))
if __name__=='__main__':unittest.main()
