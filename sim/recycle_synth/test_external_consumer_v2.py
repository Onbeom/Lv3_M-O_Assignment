import json
from pathlib import Path
import tempfile
import unittest
from PIL import Image
from external_consumer_v2 import prepare,select_role
from external_consumer import digest

class ConsumerV2Tests(unittest.TestCase):
    def row(self,id,role='train',image='/does/not/exist'):
        return dict(id=id,role=role,cohort='expanded216',label='can',source_class='cans',source_scene='cam_01-Jan_'+('00-00-00' if role=='train' else '02-00-00'),temporal_group=id,
            capture_camera='cam',capture_day='01-Jan',capture_second=0 if role=='train' else 7200,sha256=id,
            sample_kind='classification_crop',source_type='external_real',license='CC0-1.0',review={'decision':'accept'},training_candidate=role=='train',official_split='train',image=image,width=20,height=30)
    def test_train_does_not_open_holdout_image(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);img=root/'train.png';Image.new('RGB',(20,30),'red').save(img)
            train=self.row('a',image=str(img));train['sha256']=digest(img);holdout=self.row('b','holdout')
            manifest=root/'manifest';manifest.write_text('\n'.join(json.dumps(r) for r in (train,holdout)))
            result=prepare(manifest,'train',[root],root/'prepared');self.assertEqual(result['count'],1);self.assertEqual(result['nonselected_image_open_count'],0)
            with Image.open(root/'prepared/images/0000.png') as im:self.assertEqual(im.size,(512,512))
    def test_bad_label_mapping_and_role_rejected(self):
        r=self.row('a');r['source_class']='cardboard'
        with self.assertRaises(ValueError):select_role([r],'train')
        with self.assertRaises(ValueError):select_role([r],'guess')
    def test_sha_or_path_mismatch_fails_before_output(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);im=root/'image.png';Image.new('RGB',(20,30)).save(im)
            r=self.row('wrong',image=str(im));manifest=root/'manifest';manifest.write_text(json.dumps(r))
            with self.assertRaises(ValueError):prepare(manifest,'train',[root],root/'out')
            self.assertFalse((root/'out').exists())
if __name__=='__main__':unittest.main()
