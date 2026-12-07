import unittest,numpy as np
from live_gate_test import safe_path,command_clearance,path_connection
class Geometry(unittest.TestCase):
    def test_reviewer_fractional_cell_overlap(self):
        g=np.zeros((30,30));g[13,13]=100
        self.assertFalse(safe_path(g,[-1.,-1.],.1,[(.099,.099)],.3))
    def test_many_fractional_centres_match_exact_closed_cell_distance(self):
        # Check the issue across resolutions/offsets, independent analytic cell/point geometry.
        for res in (.02,.05,.1):
            for fraction in (.01,.49,.99):
                g=np.zeros((60,60));x=y=30*res+fraction*res;r=.30
                for ix,iy in ((33,33),(30,35),(36,30)):
                    dx=max(ix*res-x,0.,x-(ix+1)*res);dy=max(iy*res-y,0.,y-(iy+1)*res)
                    if dx*dx+dy*dy<=r*r:
                        g[iy,ix]=100;self.assertFalse(safe_path(g,[0.,0.],res,[(x,y)],r));g[iy,ix]=0
    def test_current_outside_safe_path_rejected(self):
        with self.assertRaises(ValueError):command_clearance(np.zeros((80,80)),[-2.,-2.],.05,[(0.,0.),(.2,0.)],[10.,10.,0.],.04,0.,0.,0.,.35,.5)
    def test_stopping_disk_independent_of_polyline(self):
        g=np.zeros((80,80));g[40,47]=100
        with self.assertRaises(ValueError):command_clearance(g,[-2.,-2.],.05,[(0.,0.),(.2,0.)],[0.,0.,0.],.04,0.,.04,0.,.35,.5)
    def test_heading_turn_only_permitted_but_forward_rejected(self):
        g=np.zeros((80,80))
        command_clearance(g,[-2.,-2.],.05,[(0.,0.),(.5,0.)],[0.,0.,1.],0.,.1,0.,0.,.35,.5)
        with self.assertRaises(ValueError):command_clearance(g,[-2.,-2.],.05,[(0.,0.),(.5,0.)],[0.,0.,1.],.04,.1,0.,0.,.35,.5)
    def test_progress_backwards_rejected(self):
        with self.assertRaises(ValueError):path_connection([.1,0.,0.],[(0.,0.),(1.,0.)],previous_progress=.5)
    def test_missing_measured_stop_bound_rejected(self):
        with self.assertRaises(ValueError):command_clearance(np.zeros((80,80)),[-2.,-2.],.05,[(0.,0.),(.5,0.)],[0.,0.,0.],.04,0.,0.,0.,.35,None)
if __name__=='__main__':unittest.main()
