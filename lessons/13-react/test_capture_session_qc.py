import json,tempfile,unittest
from pathlib import Path
from PIL import Image
from capture_session_qc import audit
class CaptureQCTests(unittest.TestCase):
    def fixture(self,p):
        (p/'session.json').write_text(json.dumps(dict(split_group='one-whole-run')))
        rows=[]
        for i in range(8):
            identity=f'{i:06d}';Image.new('RGB',(8,8),(i*20,0,0)).save(p/(identity+'_rgb.png'));Image.new('I;16',(8,8),1000).save(p/(identity+'_depth.png'))
            rows.append(dict(id=identity,rgb_stamp=float(i),depth_stamp=float(i),joints_status='matched',joints={n:0. for n in ('joint1','joint2','joint3','joint4')},session='control-one',width=8,height=8,target_annotation='scene_original_no_bbox_or_mask',command={'progress_rad':i*6.28318530718/8}))
        (p/'frames.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows));return rows
    def test_finalization_and_all_frames_one_split(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp);self.fixture(p)
            self.assertEqual(audit(p)['status'],'incomplete_or_failed')
            (p/'completion.json').write_text(json.dumps(dict(exit_code=0,reason='lap_complete',cleanup_errors=[],observed_base_stop=True,saved_frames=8)))
            result=audit(p);self.assertEqual(result['status'],'integrity_pass');self.assertEqual(len(result['view_sectors']),8);self.assertFalse(result['training_eligible']);self.assertEqual(result['split_group'],'one-whole-run')
    def test_corrupt_image_bad_sync_and_mixed_control_session_fail(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp);rows=self.fixture(p);(p/'000001_rgb.png').write_bytes(b'corrupt');rows[2]['rgb_stamp']='bad';rows[3]['session']='other'
            (p/'frames.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
            result=audit(p);self.assertEqual(result['status'],'incomplete_or_failed');self.assertTrue(any('invalid_image' in x for x in result['problems']));self.assertIn('mixed_control_sessions',result['problems'])
    def test_required_joints_control_split_and_actual_count(self):
        for fault in ('joints','control','split','count'):
            with tempfile.TemporaryDirectory() as tmp:
                p=Path(tmp);rows=self.fixture(p)
                if fault=='joints':
                    for row in rows:row['joints']={}
                if fault=='control':
                    for row in rows:row.pop('session')
                if fault=='split':(p/'session.json').write_text('{}')
                (p/'frames.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
                (p/'completion.json').write_text(json.dumps(dict(exit_code=0,reason='lap_complete',cleanup_errors=[],observed_base_stop=True,saved_frames=0 if fault=='count' else 8)))
                self.assertEqual(audit(p)['status'],'incomplete_or_failed',fault)
    def test_active_partial_manifest_is_reported_without_inventing_a_frame(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp);self.fixture(p)
            with (p/'frames.jsonl').open('a') as f:f.write('{"id":')
            result=audit(p);self.assertEqual(result['frames'],8);self.assertEqual(result['status'],'incomplete_or_failed');self.assertIn('active_manifest_tail_pending',result['warnings'])
if __name__=='__main__':unittest.main()
