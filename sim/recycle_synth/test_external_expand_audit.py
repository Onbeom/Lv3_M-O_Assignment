import unittest
from external_expand_audit import capture,bucket,role,label_for

class AuditTests(unittest.TestCase):
    def test_both_separators_and_temporal_bucket(self):
        self.assertEqual(capture('prepared_data_all_MGS-05-Nov_00-52-04'),('prepared_data_all_MGS','05-Nov',3124))
        self.assertEqual(bucket('cam_05-Nov_01-10-00'),bucket('cam_05-Nov_01-19-59'))
        self.assertNotEqual(bucket('cam_05-Nov_01-19-59'),bucket('cam_05-Nov_01-20-00'))
    def test_invalid_and_fixed_partition(self):
        for stem in ('cam_05-Nov_25-00-00','unknown'):
            with self.assertRaises(ValueError):capture(stem)
        self.assertEqual(role('camera/day/001'),role('camera/day/001'))
        self.assertIn(role('camera/day/001'),('train','dev','holdout'))
    def test_carton_only_explicit_drink_subclasses(self):
        self.assertEqual(label_for(('Warp-C','train_crops','cardboard','milk-cardboard','x.jpg')),'pack')
        self.assertIsNone(label_for(('Warp-C','train_crops','cardboard','cardboard','x.jpg')))

if __name__=='__main__':unittest.main()
