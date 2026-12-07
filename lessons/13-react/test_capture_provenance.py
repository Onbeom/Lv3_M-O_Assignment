import hashlib,json,tempfile,unittest
from pathlib import Path
from types import SimpleNamespace as NS
from orbit_capture_ros import write_capture_provenance
class ProvenanceTests(unittest.TestCase):
    def test_original_profile_and_model_are_frozen_with_frame_and_offsets(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp);u=p/'input.urdf';u.write_text('<robot/>');dest=p/'capture';dest.mkdir();raw=b'{"fixture_only":true}'
            rig=NS(config=dict(urdf_sha256=hashlib.sha256(u.read_bytes()).hexdigest(),offsets=[.7563,.0245,.6243,.0276]))
            writer=NS(path=dest,meta=dict(split_group='one-run'))
            write_capture_provenance(writer,rig,raw,u)
            self.assertEqual((dest/'calibration_profile.json').read_bytes(),raw);self.assertEqual((dest/'nominal_model.urdf').read_bytes(),u.read_bytes())
            meta=json.loads((dest/'session.json').read_text());self.assertEqual(meta['frame_profile'],'r6-logical-v2');self.assertEqual(meta['offsets'],rig.config['offsets']);self.assertFalse(meta['training_eligible'])
            self.assertEqual(meta['calibration_profile_sha256'],hashlib.sha256(raw).hexdigest())
    def test_model_changed_before_recording_is_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp);u=p/'input.urdf';u.write_text('changed');dest=p/'capture';dest.mkdir()
            with self.assertRaises(ValueError):write_capture_provenance(NS(path=dest,meta={}),NS(config={'urdf_sha256':'bad','offsets':[0.]*4}),b'{}',u)
            self.assertEqual(list(dest.iterdir()),[])
if __name__=='__main__':unittest.main()
