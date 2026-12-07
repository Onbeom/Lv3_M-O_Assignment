import hashlib
import io
from pathlib import Path
import tempfile
import unittest
import zipfile
from unittest.mock import patch
from install_quant_deps import stream_copy,validate_wheel,install,wheel_manifest

class InstallerTests(unittest.TestCase):
    def test_stream_count_size_and_total_limits(self):
        self.assertEqual(stream_copy(io.BytesIO(b'abc'),io.BytesIO(),3,[0]),hashlib.sha256(b'abc').hexdigest())
        for data,size in [(b'ab',3),(b'abcd',3)]:
            with self.assertRaises(ValueError):stream_copy(io.BytesIO(data),io.BytesIO(),size,[0])
        with patch('install_quant_deps.LIMIT',2),self.assertRaises(ValueError):stream_copy(io.BytesIO(b'abc'),io.BytesIO(),3,[0])
    def test_target_overwrite_refused_before_network(self):
        with tempfile.TemporaryDirectory() as tmp:
            (Path(tmp)/'deps').mkdir()
            with patch('install_quant_deps.urllib.request.urlopen') as net:
                with self.assertRaises(FileExistsError):install(tmp)
                net.assert_not_called()
    def test_hash_bad_paths_and_unrelated_package_refused(self):
        for member in ('../bad.py','torch/__init__.py','/bad.py','bitsandbytes/ok.py'):
            with tempfile.TemporaryDirectory() as tmp:
                p=Path(tmp)/'a.whl'
                with zipfile.ZipFile(p,'w') as z:z.writestr(member,b'x')
                row=dict(name='bitsandbytes',version='0.50.2',sha256=hashlib.sha256(p.read_bytes()).hexdigest())
                if member=='bitsandbytes/ok.py':
                    self.assertEqual(validate_wheel(p,row),1);row['sha256']='wrong'
                with self.assertRaises(ValueError):validate_wheel(p,row)

if __name__=='__main__':unittest.main()
