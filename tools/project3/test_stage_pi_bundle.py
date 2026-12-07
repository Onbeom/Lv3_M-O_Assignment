import json
from pathlib import Path
import tempfile
import unittest
from stage_pi_bundle import stage,FILES,digest
class BundleTests(unittest.TestCase):
    def fixture(self,root):
        src=root/'source';src.mkdir()
        for n in FILES:(src/n).write_text('PARAMS={"auto_home":True}\n')
        return src
    def test_hash_copy_and_blocked_manifest(self):
        with tempfile.TemporaryDirectory() as t:
            root=Path(t);src=self.fixture(root);r=stage(src,root/'out')
            self.assertFalse(r['deploy_allowed']);self.assertTrue(r['auto_home_default']);self.assertEqual(len(r['files']),len(FILES))
            for n in FILES:self.assertEqual(digest(src/n),digest(root/'out'/n))
    def test_existing_destination_preserved(self):
        with tempfile.TemporaryDirectory() as t:
            root=Path(t);src=self.fixture(root);(root/'out').mkdir();(root/'out/sentinel').write_text('keep')
            with self.assertRaises(FileExistsError):stage(src,root/'out')
            self.assertEqual((root/'out/sentinel').read_text(),'keep')
    def test_symlink_source_rejected(self):
        with tempfile.TemporaryDirectory() as t:
            root=Path(t);src=self.fixture(root);(src/FILES[0]).unlink();(src/FILES[0]).symlink_to(src/FILES[1])
            with self.assertRaises(ValueError):stage(src,root/'out')
            self.assertFalse((root/'out').exists())
if __name__=='__main__':unittest.main()
