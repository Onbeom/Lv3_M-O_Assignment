import unittest
import numpy as np
from camera_pose_search import project,search

class CameraStudyTest(unittest.TestCase):
    def test_behind_or_near_plane_rejected(self):
        self.assertIsNone(project(np.eye(4),[[0,0,-1]]))
        self.assertIsNone(project(np.eye(4),[[0,0,.01]]))
    def test_optical_projection(self):
        result=project(np.eye(4),[[0,0,1]])
        np.testing.assert_allclose(result,[[324.365814,245.139175]])
    def test_study_bounds(self):
        with self.assertRaises(ValueError):search('unused',0.)
        with self.assertRaises(ValueError):search('unused',.7,1000)

if __name__=='__main__':unittest.main()
