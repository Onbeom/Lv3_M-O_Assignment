import copy
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from prepare_r6_overlay import prepare,observed,hardware,initial_state,CONTROL,YAML,DESC,BRINGUP,TOOLS
ROOT=Path(__file__).resolve().parents[2]
SNAP=ROOT/'artifacts/pi_readonly_v1/r6_overlay_inputs.json'
class OverlayTests(unittest.TestCase):
    def test_preserves_real_observed_hardware_yaml_and_source(self):
        d=json.loads(SNAP.read_text());paths=[CONTROL,YAML]
        before={n:(ROOT/n).read_bytes() for n in paths}
        with tempfile.TemporaryDirectory() as tmp:
            out=Path(tmp)/'new';m=prepare(ROOT,d,out,paths)
            _,control,_=observed(d,CONTROL.split('/',1)[1]);_,yaml,_=observed(d,YAML.split('/',1)[1])
            merged=(out/'src'/CONTROL).read_text()
            self.assertEqual(hardware(merged)[2],hardware(control)[2]);self.assertEqual((out/'src'/YAML).read_text(),yaml)
            self.assertEqual(initial_state(merged),initial_state(control));self.assertIn('0.25 if floor_pick',merged)
            self.assertFalse(m['build_allowed']);self.assertFalse(m['activate_allowed'])
            self.assertEqual(before,{n:(ROOT/n).read_bytes() for n in paths})
    def test_rejects_modified_observation_and_existing_destination(self):
        d=json.loads(SNAP.read_text());key=next(k for k in d['files'] if '/install/' in k and k.endswith(CONTROL.split('/',1)[1]))
        d['files'][key]['text']+='\n'
        with tempfile.TemporaryDirectory() as tmp:
            out=Path(tmp)/'new'
            with self.assertRaises(ValueError):prepare(ROOT,d,out,[CONTROL,YAML])
            self.assertFalse(out.exists())
            out.mkdir();(out/'sentinel').write_text('keep')
            with self.assertRaises(FileExistsError):prepare(ROOT,json.loads(SNAP.read_text()),out,[CONTROL,YAML])
            self.assertEqual((out/'sentinel').read_text(),'keep')
    def test_initial_state_difference_is_not_silently_merged(self):
        d=json.loads(SNAP.read_text());key=next(k for k in d['files'] if '/install/' in k and k.endswith(CONTROL.split('/',1)[1]))
        row=d['files'][key];row['text']=row['text'].replace('initial_value">0.0','initial_value">0.5',1);row['sha256']=hashlib.sha256(row['text'].encode()).hexdigest()
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(ValueError):prepare(ROOT,d,Path(tmp)/'new',[CONTROL,YAML])
if __name__=='__main__':unittest.main()
