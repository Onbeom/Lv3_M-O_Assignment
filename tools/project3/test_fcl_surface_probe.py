import json
from pathlib import Path
import subprocess
import tempfile
import unittest

BINARY=Path(__file__).resolve().parents[2]/'artifacts/camera_pose_nominal_v1/fcl_surface_probe'
def run(text):
    with tempfile.TemporaryDirectory() as tmp:
        p=Path(tmp)/'input';p.write_text(text)
        return subprocess.run([str(BINARY),str(p)],text=True,capture_output=True,timeout=10.)
def box(name,x):return f'{name} 0 B 1 1 1\n1 0 0 {x} 0 1 0 0 0 0 1 0\n'
def closed_cube_mesh(name,half):
    v=[[-half,-half,-half],[half,-half,-half],[half,half,-half],[-half,half,-half],[-half,-half,half],[half,-half,half],[half,half,half],[-half,half,half]]
    faces=[(0,2,1),(0,3,2),(4,5,6),(4,6,7),(0,1,5),(0,5,4),(1,2,6),(1,6,5),(2,3,7),(2,7,6),(3,0,4),(3,4,7)]
    return f'{name} 0 M 12\n'+' '.join(str(c) for face in faces for i in face for c in v[i])+'\n'

class SurfaceProbeTests(unittest.TestCase):
    def test_closed_mesh_containment_has_no_surface_contact(self):
        # Inner closed cube is wholly inside outer: this qualifies the known
        # surface-only limitation, and must never be interpreted as solid safety.
        r=run('2\n'+closed_cube_mesh('outer',1.)+closed_cube_mesh('inner',.1))
        self.assertEqual(r.returncode,0);self.assertFalse(json.loads(r.stdout)['pairs'][0]['contact_reported'])
    def test_box_separated(self):
        r=run('2\n'+box('a',0)+box('b',2));self.assertEqual(r.returncode,0);self.assertFalse(json.loads(r.stdout)['pairs'][0]['contact_reported'])
    def test_box_overlap_contacts(self):
        r=run('2\n'+box('a',0)+box('b',.5));self.assertEqual(r.returncode,0);p=json.loads(r.stdout)['pairs'][0];self.assertTrue(p['contact_reported']);self.assertTrue(p['contacts'])
    def test_truncated_input_nonzero(self):
        self.assertNotEqual(run('2\na 0 M 1\n').returncode,0)
    def test_box_touch(self):
        r=run('2\n'+box('a',0)+box('b',1));self.assertEqual(r.returncode,0);self.assertTrue(json.loads(r.stdout)['pairs'][0]['contact_reported'])
    def test_primitive_containment(self):
        inner='b 0 B .1 .1 .1\n1 0 0 0 0 1 0 0 0 0 1 0\n'
        r=run('2\n'+box('a',0)+inner);self.assertEqual(r.returncode,0);self.assertTrue(json.loads(r.stdout)['pairs'][0]['contact_reported'])
    def test_triangle_surface_crossing(self):
        r=run('2\na 0 M 1\n-1 -1 0 1 -1 0 0 1 0\nb 0 M 1\n0 0 -1 0 0 1 1 0 0\n');self.assertEqual(r.returncode,0);self.assertTrue(json.loads(r.stdout)['pairs'][0]['contact_reported'])

if __name__=='__main__':unittest.main()
