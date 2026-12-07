import unittest
import numpy as np
from product_scene_plan import VARIANTS,plan_frame,ZONES,HALF,CLASSES

class PlanTests(unittest.TestCase):
    def data(self):
        # Distinct toy closed boxes; planning only, not a mesh validation fixture.
        return {c:np.tile(np.array([[x,y,z] for x in (-.02,.02) for y in (-.02,.02) for z in (0,.1)])[None],(41,1,1)) for c in CLASSES}
    def test_disjoint_variants_and_exact_three(self):
        sets=[set(v) for v in VARIANTS.values()]
        self.assertTrue(all(not a&b for i,a in enumerate(sets) for b in sets[i+1:]))
        for role in VARIANTS:
            r=plan_frame(0,role,self.data());self.assertEqual([o['cls'] for o in r['objects']],list(CLASSES))
            self.assertEqual({o['zone'] for o in r['objects']},{1,2,3})
            self.assertTrue(all(o['variant'] in VARIANTS[role] for o in r['objects']))
    def test_ground_tape_and_determinism(self):
        data=self.data();r=plan_frame(7,'train',data);self.assertEqual(r,plan_frame(7,'train',data))
        for o in r['objects']:
            lo,hi=np.array(o['world_aabb']);c=ZONES[o['zone']-1]
            self.assertAlmostEqual(lo[2],0.);self.assertTrue(np.all(lo[:2]>=c-HALF-1e-9));self.assertTrue(np.all(hi[:2]<=c+HALF+1e-9))
        rot=np.array(r['optical_rotation_world']);np.testing.assert_allclose(rot.T@rot,np.eye(3),atol=1e-10);self.assertAlmostEqual(np.linalg.det(rot),1.)
    def test_oversize_rejected_without_clipping(self):
        data={c:v*10 for c,v in self.data().items()}
        with self.assertRaises(ValueError):plan_frame(0,'train',data)
if __name__=='__main__':unittest.main()
