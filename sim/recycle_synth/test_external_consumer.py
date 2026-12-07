import copy
import json
from pathlib import Path
import tempfile
import unittest
from PIL import Image
from external_consumer import crop_input,validate_manifest,prepare,digest


class ConsumerTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup)
        self.root=Path(self.tmp.name);self.images=self.root/'originals';self.images.mkdir()
        self.im=self.images/'a.png';Image.new('RGB',(30,20),'red').save(self.im)
        self.row=dict(id='warp:a',source_type='external_real',dataset='WaRP-C',version=3,
            source_class='cans',label='can',source_group='warp:scene',source_scene='scene',role='train',
            official_split='train',sample_kind='classification_crop',image=str(self.im),
            rgb_sha256=digest(self.im),width=30,height=20,crop_xyxy=[0,0,30,20],
            training_candidate=True,license='CC0-1.0',archive_sha256='test',review={'decision':'accept'},
            depth=None,intrinsics=None,camera_pose=None,action=None)
    def test_fixed_aspect_padding(self):
        a=crop_input(Image.new('RGB',(30,20),'red'))
        self.assertEqual(a.size,(512,512));self.assertEqual(a.getpixel((0,0)),(0,0,0))
        self.assertEqual(a.getpixel((256,256)),(255,0,0))
        import numpy as np
        arr=np.asarray(a);ys,xs=np.where(arr[:,:,0]>127)
        self.assertAlmostEqual((xs.max()-xs.min()+1)/(ys.max()-ys.min()+1),1.5,delta=.02)
    def test_role_source_eligibility_rejected(self):
        cases=[{'role':'train','official_split':'test'}, {'training_candidate':False},
            {'source_type':'other'}, {'label':'unknown'}, {'source_class':'milk-cardboard'},
            {'review':{'decision':'quarantine'}}, {'depth':'fake'}, {'source_group':'different'},
            {'crop_xyxy':[0,0,29,20]}, {'width':31}]
        for changes in cases:
            r=copy.deepcopy(self.row);r.update(changes)
            with self.subTest(changes=changes),self.assertRaises(ValueError):validate_manifest([r],self.images)
    def test_geometry_excluded_not_reclassified(self):
        geometry=dict(id='geometry',source_type='isaac_synthetic',source_group='scene2',rgb_sha256='different',
            role='geometry_check_only',training_candidate=False,sample_kind='multi_object_scene')
        rows,excluded=validate_manifest([self.row,geometry],self.images)
        self.assertEqual(len(rows),1);self.assertEqual(excluded,['geometry'])
        geometry['training_candidate']=True
        with self.assertRaises(ValueError):validate_manifest([geometry],self.images)
    def test_tampered_image_and_decode_failure(self):
        self.im.write_bytes(b'broken')
        with self.assertRaisesRegex(ValueError,'SHA'):validate_manifest([self.row],self.images)
        self.row['rgb_sha256']=digest(self.im)
        with self.assertRaises(Exception):validate_manifest([self.row],self.images)
    def test_scene_or_sha_split_leakage(self):
        r=copy.deepcopy(self.row);r.update(id='warp:b',role='external_val',official_split='test',training_candidate=False)
        with self.assertRaisesRegex(ValueError,'leakage'):validate_manifest([self.row,r],self.images)
        r['source_scene']='scene2';r['source_group']='warp:scene2'
        with self.assertRaisesRegex(ValueError,'SHA split'):validate_manifest([self.row,r],self.images)
    def test_outside_image_directory_and_duplicate_id(self):
        with self.assertRaises(ValueError):validate_manifest([self.row],self.root/'other')
        with self.assertRaisesRegex(ValueError,'duplicate'):validate_manifest([self.row,self.row],self.images)
    def test_export_preserves_roles_and_refuses_overwrite(self):
        manifest=self.root/'manifest.jsonl';manifest.write_text(json.dumps(self.row)+'\n')
        out=self.root/'prepared';prepare(manifest,self.images,out)
        sample=json.loads((out/'samples.jsonl').read_text());self.assertEqual(sample['role'],'train')
        meta=json.loads((out/'preprocessing.json').read_text());self.assertEqual(meta['margin'],.25)
        with self.assertRaises(FileExistsError):prepare(manifest,self.images,out)

if __name__=='__main__':unittest.main()
