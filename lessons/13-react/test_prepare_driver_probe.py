import hashlib,json
from pathlib import Path
import tempfile
import unittest
from prepare_driver_probe import prepare

ROOT=Path(__file__).resolve().parents[2]
HERE=Path(__file__).parent

class PreserveLiveCheckout(unittest.TestCase):
    def test_real_patch_only_changes_new_copy(self):
        manifest=HERE/'pi_driver_timing_probe.json'
        names=json.loads(manifest.read_text())['base_sha256']
        before={n:hashlib.sha256((ROOT/n).read_bytes()).hexdigest() for n in names}
        with tempfile.TemporaryDirectory() as temp:
            out=prepare(ROOT,HERE/'pi_driver_timing_probe.patch',manifest,Path(temp)/'overlay')
            cpp=out/'src/turtlebot3_manipulation_hardware/src/turtlebot3_manipulation_system.cpp'
            self.assertIn('IO_TIMING',cpp.read_text())
            self.assertTrue((out/'original_diff.patch').exists())
        self.assertEqual(before,{n:hashlib.sha256((ROOT/n).read_bytes()).hexdigest() for n in names})

    def test_wrong_source_hash_refuses_before_output_created(self):
        with tempfile.TemporaryDirectory() as temp:
            fake=Path(temp)/'bad.json';fake.write_text(json.dumps({'base_sha256':{'AGENTS.md':'incorrect'}}))
            out=Path(temp)/'overlay'
            with self.assertRaises(ValueError):prepare(ROOT,HERE/'pi_driver_timing_probe.patch',fake,out)
            self.assertFalse(out.exists())

    def test_cannot_prepare_inside_live_checkout(self):
        with self.assertRaises(ValueError):prepare(ROOT,HERE/'pi_driver_timing_probe.patch',HERE/'pi_driver_timing_probe.json',ROOT/'never_created_probe')
        self.assertFalse((ROOT/'never_created_probe').exists())

if __name__=='__main__':unittest.main()
