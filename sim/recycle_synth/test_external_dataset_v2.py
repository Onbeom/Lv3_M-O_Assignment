import unittest
from external_dataset_v2 import normalize,validate
class RegistryTests(unittest.TestCase):
    def row(self,id='a',scene='cam_05-Nov_00-00-00',role='train'):
        return dict(id=id,role=role,review='accept',review_reason='fixture',label='can',license='CC0-1.0',source_type='external_real',official_split='train',source_scene=scene,sha256=id)
    def test_new_roles_preserved_old_val_becomes_reference(self):
        r=self.row();a=normalize(r,'expanded216');self.assertEqual(a['id'],'warp_expand:a');self.assertEqual(a['role'],'train')
        r.update(role='external_val',official_split='test',review={'decision':'accept'})
        a=normalize(r,'initial93');self.assertEqual(a['role'],'reference_val');self.assertFalse(a['training_candidate'])
    def test_official_test_training_and_fabricated_depth_rejected(self):
        r=self.row();r['official_split']='test'
        with self.assertRaises(ValueError):normalize(r,'expanded216')
        r=self.row();r['depth']='fake'
        with self.assertRaises(ValueError):normalize(r,'expanded216')
    def test_duplicate_and_near_time_cross_role_block(self):
        a=normalize(self.row(),'expanded216');b=normalize(self.row('b','cam_05-Nov_00-11-00','holdout'),'expanded216')
        self.assertEqual(validate([a,b])['total'],2)
        b['capture_second']=500
        with self.assertRaises(ValueError):validate([a,b])
        with self.assertRaises(ValueError):validate([a,a])
    def test_legacy_temporal_conflict_is_reported_without_relabeling(self):
        r=self.row();r['review']={'decision':'accept'};a=normalize(r,'initial93')
        r=self.row('b','cam_05-Nov_00-01-00','external_val');r.update(review={'decision':'accept'},official_split='test');b=normalize(r,'initial93')
        result=validate([a,b]);self.assertEqual(len(result['legacy_temporal_cross_role_pairs']),1)
        self.assertEqual(b['role'],'reference_val')

if __name__=='__main__':unittest.main()
