import struct
import tempfile
import unittest
from pathlib import Path
import numpy as np
from camera_mesh_audit import stl_vertices,corners

class MeshAuditTests(unittest.TestCase):
    def test_binary_ascii_agree(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp)/'a.stl';q=Path(tmp)/'b.stl'
            p.write_bytes(b' '*80+struct.pack('<I',1)+struct.pack('<12fH',0,0,1,0,0,0,1,0,0,0,1,0,0))
            q.write_text('solid x\n vertex 0 0 0\n vertex 1 0 0\n vertex 0 1 0\nendsolid')
            np.testing.assert_equal(stl_vertices(p),stl_vertices(q))
    def test_invalid_mesh_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp)/'x.stl';p.write_text('solid empty\nendsolid')
            with self.assertRaises(ValueError):stl_vertices(p)
    def test_box_bounds_preserved(self):
        v=corners([-1,-2,-3],[1,2,3])
        self.assertEqual(v.shape,(8,3));np.testing.assert_equal(v.min(axis=0),[-1,-2,-3]);np.testing.assert_equal(v.max(axis=0),[1,2,3])

if __name__=='__main__':unittest.main()
