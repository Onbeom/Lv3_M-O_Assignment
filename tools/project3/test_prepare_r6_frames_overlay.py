import hashlib,json,tempfile,unittest
from pathlib import Path
from prepare_r6_frames_overlay import prepare
from prepare_r6_overlay import CONTROL,YAML,hardware,initial_state
ROOT=Path(__file__).resolve().parents[2]
SOURCE=ROOT/'artifacts/r6_overlay_candidate_v1'
class FrameOverlayTests(unittest.TestCase):
    def test_only_three_frame_files_change_and_hardware_settings_preserved(self):
        manifest=json.loads((SOURCE/'manifest.json').read_text());before={r['path']:hashlib.sha256((SOURCE/r['path']).read_bytes()).hexdigest() for r in manifest['files']}
        with tempfile.TemporaryDirectory() as tmp:
            out=Path(tmp)/'new';result=prepare(SOURCE,out)
            changed={r['path'] for r in result['files'] if r.get('frame_patch_from_sha256')}
            self.assertEqual(changed,{'src/'+CONTROL,'src/turtlebot3_manipulation_description/urdf/turtlebot3_manipulation.urdf.xacro','src/turtlebot3_manipulation_bringup/launch/robot.launch.py'})
            self.assertEqual(hardware((SOURCE/'src'/CONTROL).read_text())[2],hardware((out/'src'/CONTROL).read_text())[2])
            self.assertEqual(initial_state((SOURCE/'src'/CONTROL).read_text()),initial_state((out/'src'/CONTROL).read_text()))
            self.assertEqual((SOURCE/'src'/YAML).read_bytes(),(out/'src'/YAML).read_bytes())
            self.assertFalse(result['activate_allowed']);self.assertEqual(result['frame_profile'],'r6-logical-v2')
        self.assertEqual(before,{r['path']:hashlib.sha256((SOURCE/r['path']).read_bytes()).hexdigest() for r in manifest['files']})
    def test_existing_output_is_not_overwritten(self):
        with tempfile.TemporaryDirectory() as tmp:
            out=Path(tmp)/'new';out.mkdir();(out/'sentinel').write_text('keep')
            with self.assertRaises(FileExistsError):prepare(SOURCE,out)
            self.assertEqual((out/'sentinel').read_text(),'keep')
if __name__=='__main__':unittest.main()
