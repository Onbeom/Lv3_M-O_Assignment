import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
from PIL import Image
import external_baseline_v2 as b
from external_consumer import CLASSES,digest

SMALL={'train':{'can':2,'pet':2,'pack':2,'other':2},'holdout':{'can':1,'pet':1,'pack':1,'other':1}}
IDLE={'index':0,'free_mib':7000.,'total_mib':8151.,'compute_processes':[]}
SOURCE={'can':'cans','pet':'bottle-transp','pack':'milk-cardboard','other':'glass-dark'}
COLOR={'can':(200,30,30),'pet':(30,200,30),'pack':(30,30,200),'other':(120,120,120)}


def fake_featurizer(rows,summary,log):
    out=[]
    for r in rows:
        with Image.open(r['image']) as im:px=np.asarray(im.convert('RGB'),dtype=np.float32)[256,256]
        out.append(np.tile(px/255,320).astype(np.float32))
    return out


class Fixture:
    def __init__(self,root,make_holdout_images=True):
        self.root=Path(root);rows=[];n=0
        for role,hour in (('train',0),('holdout',5)):
            for label,k in SMALL[role].items():
                for i in range(k):
                    n+=1;img=self.root/'img'/f'{role}_{label}_{i}.png';img.parent.mkdir(exist_ok=True)
                    if role=='train' or make_holdout_images:
                        im=Image.new('RGB',(20,30),COLOR[label]);im.putpixel((0,0),(n,n,n));im.save(img)
                    sha=digest(img) if img.exists() else f'missing{n}'
                    rows.append(dict(id=f'x{n}',role=role,cohort='expanded216',label=label,source_class=SOURCE[label],
                        source_scene=f'cam_01-Jan_{hour:02d}-{n:02d}-00',temporal_group=f'g{n}',capture_camera='cam',
                        capture_day=f'{n:02d}-Jan',capture_second=hour*3600+n,sha256=sha,sample_kind='classification_crop',
                        source_type='external_real',license='CC0-1.0',review={'decision':'accept'},
                        training_candidate=role=='train',official_split='train',image=str(img),width=20,height=30))
        self.manifest=self.root/'manifest.jsonl';self.manifest.write_text(''.join(json.dumps(r)+'\n' for r in rows))
        self.lock=self.root/'lock/HOLDOUT.json'
        self.kw=dict(expected=SMALL)

    def trained(self):
        prep=self.root/'prep';b.prepare_role(self.manifest,'train',prep,SMALL,[self.root],None)
        with patch('external_baseline_v2.gpu_info',return_value=IDLE):
            b.extract(prep,'train',self.root/'feat',expected=SMALL,featurizer=fake_featurizer)
        b.fit(self.root/'feat',self.root/'fit',SMALL,self.lock);return self.root/'fit'

    def holdout(self,out='hold'):
        with patch('external_baseline_v2.gpu_info',return_value=IDLE),patch('external_baseline_v2.model_snapshot_ok',return_value='snap'):
            return b.holdout(self.root/'fit',self.manifest,self.root/out,expected=SMALL,roots=[self.root],
                             manifest_sha=None,lock=self.lock,featurizer=fake_featurizer)


class BaselineV2Tests(unittest.TestCase):
    def test_actual_index_v2_frozen_counts_metadata_only(self):
        m=b.REPO/'artifacts/external_waste_v2/index_v2/manifest.jsonl'
        self.assertEqual(len(b.check_selection(m,'train',b.EXPECTED,b.MANIFEST_SHA)),258)
        self.assertEqual(len(b.check_selection(m,'holdout',b.EXPECTED,b.MANIFEST_SHA)),14)

    def test_manifest_sha_and_count_change_rejected_before_output(self):
        with tempfile.TemporaryDirectory() as d:
            f=Fixture(d)
            with self.assertRaisesRegex(ValueError,'SHA mismatch'):b.prepare_role(f.manifest,'train',f.root/'p',SMALL,[f.root],'0'*64)
            wrong={'train':dict(SMALL['train'],can=3),'holdout':SMALL['holdout']}
            with self.assertRaisesRegex(ValueError,'counts changed'):b.prepare_role(f.manifest,'train',f.root/'p',wrong,[f.root],None)
            self.assertFalse((f.root/'p').exists())

    def test_busy_gpu_blocks_before_features(self):
        with tempfile.TemporaryDirectory() as d:
            f=Fixture(d);prep=f.root/'prep';b.prepare_role(f.manifest,'train',prep,SMALL,[f.root],None)
            called=[]
            busy=dict(IDLE,compute_processes=['123, isaac, 3000'])
            with patch('external_baseline_v2.gpu_info',return_value=busy):
                with self.assertRaisesRegex(RuntimeError,'GPU guard blocked'):
                    b.extract(prep,'train',f.root/'feat',expected=SMALL,featurizer=lambda *a:called.append(1))
            self.assertEqual(called,[]);self.assertFalse((f.root/'feat/features.npz').exists())
            self.assertEqual(json.loads((f.root/'feat/extraction.json').read_text())['status'],'error')

    def test_end_to_end_one_shot_holdout_and_lock(self):
        with tempfile.TemporaryDirectory() as d:
            f=Fixture(d);f.trained()
            r=f.holdout();self.assertEqual(r['status'],'complete');self.assertEqual(r['holdout_n'],4)
            self.assertEqual(r['correct'],4)  # colour-separable fake features
            self.assertTrue(f.lock.exists())
            with self.assertRaisesRegex(RuntimeError,'already attempted'):f.holdout('hold2')
            self.assertFalse((f.root/'hold2').exists())
            with self.assertRaisesRegex(RuntimeError,'already attempted'):b.fit(f.root/'feat',f.root/'fit2',SMALL,f.lock)

    def test_train_steps_never_open_holdout_images(self):
        with tempfile.TemporaryDirectory() as d:
            f=Fixture(d,make_holdout_images=False);f.trained()  # holdout files do not exist
            self.assertFalse(f.lock.exists())

    def test_tampered_freeze_rejected_without_lock(self):
        with tempfile.TemporaryDirectory() as d:
            f=Fixture(d);fit=f.trained()
            with np.load(fit/'ridge.npz') as z:m={k:z[k] for k in z.files}
            m['intercept']=m['intercept']+1;np.savez(fit/'ridge.npz',**m)
            with self.assertRaisesRegex(ValueError,'frozen model files changed'):f.holdout()
            self.assertFalse(f.lock.exists());self.assertFalse((f.root/'hold').exists())

    def test_failed_holdout_keeps_lock_no_auto_retry(self):
        with tempfile.TemporaryDirectory() as d:
            f=Fixture(d);f.trained()
            # passes the pre-lock check, then the GPU becomes busy inside extract -> attempt consumed (C1(c))
            states=iter([IDLE,dict(IDLE,free_mib=100.)])
            with patch('external_baseline_v2.gpu_info',side_effect=lambda:next(states,dict(IDLE,free_mib=100.))),\
                 patch('external_baseline_v2.model_snapshot_ok',return_value='snap'):
                with self.assertRaises(RuntimeError):
                    b.holdout(f.root/'fit',f.manifest,f.root/'hold',expected=SMALL,roots=[f.root],manifest_sha=None,
                              lock=f.lock,featurizer=fake_featurizer)
            self.assertTrue(f.lock.exists())
            self.assertEqual(json.loads((f.root/'hold/metrics.json').read_text())['status'],'error')
            with self.assertRaisesRegex(RuntimeError,'already attempted'):f.holdout('hold2')

    def test_busy_gpu_before_lock_keeps_attempt(self):
        with tempfile.TemporaryDirectory() as d:
            f=Fixture(d);f.trained();opened=[]
            real_open=Image.open
            def spy(p,*a,**k):
                opened.append(str(p));return real_open(p,*a,**k)
            busy=dict(IDLE,compute_processes=['999, isaac, 3000'])
            with patch('external_baseline_v2.gpu_info',return_value=busy),patch('external_baseline_v2.model_snapshot_ok',return_value='snap'),\
                 patch('PIL.Image.open',side_effect=spy):
                with self.assertRaisesRegex(RuntimeError,'GPU guard blocked'):
                    b.holdout(f.root/'fit',f.manifest,f.root/'hold',expected=SMALL,roots=[f.root],manifest_sha=None,
                              lock=f.lock,featurizer=fake_featurizer)
            self.assertFalse(f.lock.exists());self.assertFalse((f.root/'hold').exists())
            self.assertEqual([p for p in opened if 'holdout_' in p],[])
            with patch('external_baseline_v2.gpu_info',return_value=IDLE),patch('external_baseline_v2.SNAPSHOT',f.root/'no_snapshot'):
                with self.assertRaisesRegex(RuntimeError,'snapshot incomplete'):
                    b.holdout(f.root/'fit',f.manifest,f.root/'hold',expected=SMALL,roots=[f.root],manifest_sha=None,
                              lock=f.lock,featurizer=fake_featurizer)
            self.assertFalse(f.lock.exists())
            r=f.holdout();self.assertEqual(r['status'],'complete');self.assertTrue(f.lock.exists())
            with self.assertRaisesRegex(RuntimeError,'already attempted'):f.holdout('hold2')

if __name__=='__main__':unittest.main()
