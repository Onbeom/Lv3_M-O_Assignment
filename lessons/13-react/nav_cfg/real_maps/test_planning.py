import unittest
import numpy as np
from planning import to_layout,to_map,FITS,world_to_cell,cell_to_world,occupancy,astar,inflate
class PlanningTests(unittest.TestCase):
    def test_fit_and_cell_roundtrips(self):
        for fit in FITS.values():np.testing.assert_allclose(to_map(to_layout([.3,.4],fit),fit),[.3,.4])
        meta=dict(origin=[-.65,-.7,0],resolution=.05)
        for cell in ((0,0),(4,7),(-2,-3)):self.assertEqual(world_to_cell(cell_to_world(cell,meta),meta),cell)
    def test_unknown_blocked_vertical_flip(self):
        image=np.array([[0,205],[254,254]],np.uint8);meta=dict(mode='trinary',negate=0,origin=[0,0,0],free_thresh=.19)
        self.assertEqual(occupancy(image,meta).tolist(),[[False,False],[True,True]])
    def test_no_corner_cut_and_inflation(self):
        b=np.zeros((3,3),bool);b[0,1]=b[1,0]=True;self.assertIsNone(astar(b,(0,0),(2,2)))
        b=np.zeros((20,20),bool);b[10,10]=True;expanded=inflate(b,.1,.05)
        self.assertTrue(expanded[10,12]);self.assertFalse(expanded[10,15]);self.assertTrue(expanded[0,10])
if __name__=='__main__':unittest.main()
