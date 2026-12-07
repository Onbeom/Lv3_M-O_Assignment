import unittest
import tempfile
from pathlib import Path
from unittest.mock import patch
import yaml
from PIL import Image
from prepare import classify,prepare,validate_map,sha

class MapTests(unittest.TestCase):
    def metadata(self,name='p3_A'):
        return dict(image=name+'.pgm',mode='trinary',resolution=.050000000745,origin=[-.6,-.7,0.],negate=0,occupied_thresh=.65,free_thresh=.25)
    def test_unknown_threshold(self):
        self.assertEqual([classify(v,.25,.65) for v in (0,205,254)],[100,0,0])
        self.assertEqual([classify(v,.19,.65) for v in (0,205,254)],[100,-1,0])
    def test_source_contract(self):
        for key,value in [('negate',1),('free_thresh',.2),('resolution',.04),('origin',[0,0,.1])]:
            m=self.metadata();m[key]=value
            with self.assertRaises(ValueError):validate_map(m,{0,205,254})
        with self.assertRaises(ValueError):validate_map(self.metadata(),{0,200,254})
    def test_copy_preserves_geometry_image_and_originals(self):
        with tempfile.TemporaryDirectory() as t:
            root=Path(t);src=root/'src';src.mkdir();out=root/'out'
            for n in 'ABC':
                name='p3_'+n;im=Image.new('L',(3,1));im.putdata([0,205,254]);im.save(src/(name+'.pgm'))
                (src/(name+'.yaml')).write_text(yaml.safe_dump(self.metadata(name)))
            before={p.name:sha(p) for p in src.iterdir()};r=prepare(src,out)
            self.assertEqual(r['status'],'complete');self.assertEqual(before,{p.name:sha(p) for p in src.iterdir()})
            for n in 'ABC':
                m=yaml.safe_load((out/f'p3_{n}.yaml').read_text());self.assertEqual(m['origin'],[-.6,-.7,0.]);self.assertEqual(m['free_thresh'],.19)
            with self.assertRaises(FileExistsError):prepare(src,out)

if __name__=='__main__':unittest.main()
