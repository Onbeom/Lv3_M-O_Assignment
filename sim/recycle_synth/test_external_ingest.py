import io
from pathlib import Path
import stat
import tempfile
import unittest
import zipfile
from external_ingest import copy_bounded,safe_inventory
from external_prepare import decode,scene_for,dhash,read_member
from external_finalize import validate
from PIL import Image
from unittest.mock import patch

class IngestTests(unittest.TestCase):
    def test_stream_bound(self):
        out=io.BytesIO();self.assertEqual(copy_bounded(io.BytesIO(b'abc'),out,3),3)
        self.assertEqual(out.getvalue(),b'abc')
        with self.assertRaises(ValueError):copy_bounded(io.BytesIO(b'abcd'),io.BytesIO(),3)
    def test_bad_paths_and_symlink(self):
        for name in ('../out.jpg','/abs.jpg','a\\b.jpg','C:/a.jpg'):
            with tempfile.TemporaryDirectory() as tmp:
                p=Path(tmp)/'a.zip'
                with zipfile.ZipFile(p,'w') as z:z.writestr(name,b'x')
                with self.assertRaises(ValueError):safe_inventory(p)
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp)/'a.zip';i=zipfile.ZipInfo('link');i.external_attr=(stat.S_IFLNK|0o777)<<16
            with zipfile.ZipFile(p,'w') as z:z.writestr(i,b'/tmp/elsewhere')
            with self.assertRaises(ValueError):safe_inventory(p)
    def test_inventory_does_not_extract_or_execute(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp)/'a.zip'
            with zipfile.ZipFile(p,'w') as z:z.writestr('run.py',b'raise Exception()');z.writestr('img/a.jpg',b'abc')
            self.assertEqual(len(safe_inventory(p)),2)
            self.assertFalse((Path(tmp)/'run.py').exists())

class PrepareTests(unittest.TestCase):
    def test_exact_scene_matching(self):
        self.assertEqual(scene_for('x/scene_01.jpg',{'scene'}),'scene')
        self.assertIsNone(scene_for('x/scene_01.jpg',{'different'}))
        self.assertIsNone(scene_for('x/scene.jpg',{'scene'}))
    def test_decode_dimension_bounds_and_hash(self):
        data=io.BytesIO();Image.new('RGB',(20,20),'red').save(data,format='PNG')
        im=decode(data.getvalue());self.assertEqual(im.size,(20,20));self.assertEqual(len(dhash(im)),16)
        with patch('external_prepare.MAX_PIXELS',100):
            with self.assertRaises(ValueError):decode(data.getvalue())
    def test_extraction_actual_budget_enforced(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp)/'a.zip'
            with zipfile.ZipFile(p,'w') as z:z.writestr('image.jpg',b'12345')
            with zipfile.ZipFile(p) as z,patch('external_prepare.MAX_EXTRACT',4):
                with self.assertRaises(ValueError):read_member(z,'image.jpg',[0])

class ManifestTests(unittest.TestCase):
    def row(self,ident='a',split='train',role='train',group='scene',digest='hash'):
        return dict(id=ident,official_split=split,role=role,source_group=group,rgb_sha256=digest,
                    source_type='external_real',label='can',depth=None,intrinsics=None,camera_pose=None,action=None)
    def test_no_test_as_train_or_fake_depth_or_carton(self):
        for changes in (dict(official_split='test'),dict(depth='fake.png'),dict(label='pack')):
            row=self.row();row.update(changes)
            with self.assertRaises(ValueError):validate([row])
    def test_scene_and_sha_leakage(self):
        a=self.row()
        for group,digest in [('scene','different'),('other','hash')]:
            b=self.row('b','test','external_val',group,digest)
            with self.assertRaises(ValueError):validate([a,b])
        validate([a,self.row('b','test','external_val','other','different')])

if __name__=='__main__':unittest.main()
