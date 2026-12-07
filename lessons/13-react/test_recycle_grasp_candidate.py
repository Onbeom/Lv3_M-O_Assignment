import math
import unittest
import numpy as np
import recycle_grasp_candidate as g

W,H=640,480;K=np.array([[457.6,0,320],[0,457.6,240],[0,0,1.]])
EYE=np.array([0.,0.,.30]);PITCH=math.atan2(.30,.47)


def camera(pitch=PITCH,eye=EYE):
    f=np.array([math.cos(pitch),0,-math.sin(pitch)]);x=np.array([0.,-1,0]);y=np.cross(f,x)
    t=np.eye(4);t[:3,:3]=np.stack([x,y,f],1);t[:3,3]=eye;return t


def cylinder(c,axis,r,hl):return ('cyl',np.asarray(c,float),np.asarray(axis,float)/np.linalg.norm(axis),r,hl)
def box(c,yaw,half):
    R=np.array([[math.cos(yaw),-math.sin(yaw),0],[math.sin(yaw),math.cos(yaw),0],[0,0,1]]);return ('box',np.asarray(c,float),R,np.asarray(half,float))


def hit(o,d,obj):
    """Ray o+s d (s = optical depth because d has optical z 1). Returns s array (inf = miss)."""
    s=np.full(d.shape[0],np.inf)
    if obj[0]=='cyl':
        _,c,a,r,hl=obj;oc=o-c;oa=oc@a;da=d@a;op=oc-oa*a;dp=d-np.outer(da,a)
        A=(dp*dp).sum(1);B=2*(dp@op);C=op@op-r*r;disc=B*B-4*A*C;ok=(disc>=0)&(A>1e-12)
        for sign in (-1,1):
            t=np.where(ok,(-B+sign*np.sqrt(np.where(ok,disc,0)))/(2*np.where(A>1e-12,A,1)),np.inf)
            good=ok&(t>0)&(np.abs(oa+t*da)<=hl);s=np.where(good&(t<s),t,s)
        for cap in (-hl,hl):
            t=np.where(np.abs(da)>1e-12,(cap-oa)/np.where(np.abs(da)>1e-12,da,1),np.inf)
            p=op+t[:,None]*dp;good=(t>0)&((p*p).sum(1)<=r*r);s=np.where(good&(t<s),t,s)
    else:
        _,c,R,half=obj;ol=(o-c)@R;dl=d@R
        with np.errstate(divide='ignore',invalid='ignore'):
            t1=(-half-ol)/dl;t2=(half-ol)/dl
        tmin=np.nanmax(np.minimum(t1,t2),1);tmax=np.nanmin(np.maximum(t1,t2),1)
        good=(tmax>=tmin)&(tmin>0);s=np.where(good,tmin,s)
    return s


def render(objs,sigma=0.,seed=0,t=None):
    t=camera() if t is None else t
    v,u=np.indices((H,W));rays=np.stack([u,v,np.ones_like(u)],-1).reshape(-1,3)@np.linalg.inv(K).T
    d=rays@t[:3,:3].T;o=t[:3,3]
    floor=np.where(d[:,2]<0,-o[2]/np.where(d[:,2]<0,d[:,2],-1),np.inf);depth=floor.copy();inst=np.zeros(len(d),int)
    for i,obj in enumerate(objs,1):
        s=hit(o,d,obj);closer=s<depth;depth[closer]=s[closer];inst[closer]=i
    depth=depth.reshape(H,W);inst=inst.reshape(H,W);depth[~np.isfinite(depth)]=0
    if sigma:depth=depth+np.random.default_rng(seed).normal(0,sigma,depth.shape)
    mm=np.round(depth*1000).clip(0,65535).astype(np.uint16)  # integer mm quantisation
    return mm,inst,t


def bbox(inst,i):
    ys,xs=np.nonzero(inst==i);return [int(xs.min()),int(ys.min()),int(xs.max()+1),int(ys.max()+1)]


def run(objs,regions=None,sigma=0.,seed=0,hints=None,mutate=None,**kw):
    mm,inst,t=render(objs,sigma,seed)
    if mutate:mutate(mm,inst)
    regions=regions if regions is not None else [bbox(inst,1)]
    args=dict(depth=mm,unit='mm',k=K,t_world_camera=t,plane=[0,0,1,0],usable_mask=np.ones((H,W),bool),
              stamps=dict(depth=10.,color=10.,info=10.,tf=10.),now=10.1,calibration_verified=True,label_hints=hints)
    args.update(kw);return g.grasp_candidates(regions,**args),inst


def yaw_err(a,b):
    e=abs((a-b)%math.pi);return min(e,math.pi-e)


COKE_STAND=cylinder([.47,.02,.0665],[0,0,1],.02625,.0665)
COKE_LIE=cylinder([.47,-.03,.02625],[math.cos(.5),math.sin(.5),0],.02625,.0665)
CHOCO_LIE=box([.46,.01,.0185],1.0,[.059,.025,.0185])
POKE_STAND=cylinder([.47,0,.085],[0,0,1],.0264,.085)
NOISE=[(0.,0),(.003,1),(.004,2)]


class GraspCandidateTests(unittest.TestCase):
    def check(self,obj,centre,posture,yaw=None,hint=None):
        for sigma,seed in NOISE:
            with self.subTest(sigma=sigma):
                r,_=run([obj],sigma=sigma,seed=seed,hints=[hint]);r=r[0]
                self.assertEqual(r['decision'],'candidate',r);self.assertEqual(r['posture'],posture)
                self.assertLessEqual(np.linalg.norm(np.array(r['centre_world'])-centre),.010,r['centre_world'])
                self.assertFalse(r['grasp_pose_certified'])
                if yaw is None:self.assertFalse(r['yaw_defined']);self.assertIsNone(r['yaw'])
                else:self.assertTrue(r['yaw_defined']);self.assertLessEqual(yaw_err(r['yaw'],yaw),math.radians(5))


    def test_standing_cylinder_centre_no_yaw(self):
        self.check(COKE_STAND,[.47,.02,.0665],'standing')

    def test_lying_cylinder_centre_and_yaw(self):
        self.check(COKE_LIE,[.47,-.03,.02625],'lying',yaw=.5)

    def test_lying_box_centre_and_yaw(self):
        self.check(CHOCO_LIE,[.46,.01,.0185],'lying',yaw=1.0)

    def test_standing_pet_and_decorated_ball_unknown(self):
        self.check(POKE_STAND,[.47,0,.085],'standing',hint='pet')
        decorated=cylinder([.47,0,.105],[0,0,1],.0264,.105)  # +40 mm decoration, height not measured
        for sigma,seed in NOISE:
            r,_=run([decorated],sigma=sigma,seed=seed);self.assertEqual(r[0]['reason'],'unknown_posture')

    def test_standing_carton_roof_does_not_lift_grasp_height(self):
        body=box([.46,.01,.0515],.3,[.025,.0185,.0515]);ridge=box([.46,.01,.110],.3,[.025,.003,.008])
        for sigma,seed in NOISE:
            mm,inst,t=render([body,ridge],sigma,seed);region=[min(a,b) if i<2 else max(a,b) for i,(a,b) in enumerate(zip(bbox(inst,1),bbox(inst,2)))]
            r,_=run([body,ridge],regions=[region],sigma=sigma,seed=seed);r=r[0]
            self.assertEqual(r['posture'],'standing',r);self.assertFalse(r['yaw_defined'])
            self.assertLess(r['grasp_point_world'][2],.103)  # below roof base
            self.assertLessEqual(np.linalg.norm(np.array(r['centre_world'][:2])-[.46,.01]),.010)

    def test_transparent_low_fill_reobserve(self):
        def drop(mm,inst):
            rng=np.random.default_rng(5);mm[(inst==1)&(rng.random(mm.shape)<.7)]=0
        r,_=run([POKE_STAND],mutate=drop);self.assertEqual(r[0]['reason'],'low_depth_fill')

    def test_frame_edge_and_ambiguous_and_none(self):
        r,_=run([cylinder([.40,.30,.0665],[0,0,1],.02625,.0665)]);self.assertEqual(r[0]['reason'],'frame_edge')
        a=cylinder([.47,-.04,.0665],[0,0,1],.02625,.0665);b=cylinder([.47,.04,.0665],[0,0,1],.02625,.0665)
        mm,inst,_=render([a,b]);ba,bb=bbox(inst,1),bbox(inst,2);union=[min(ba[0],bb[0]),min(ba[1],bb[1]),max(ba[2],bb[2]),max(ba[3],bb[3])]
        r,_=run([a,b],regions=[union]);self.assertEqual(r[0]['reason'],'ambiguous_association')
        r,_=run([a,b],regions=[ba,bb]);self.assertEqual([x['decision'] for x in r],['candidate','candidate'])
        r,_=run([COKE_STAND],regions=[[0,0,40,40]]);self.assertEqual(r[0]['reason'],'no_depth_cluster')

    def test_existing_hold_rules_kept(self):
        r,_=run([COKE_STAND],calibration_verified=False);self.assertEqual((r[0]['decision'],r[0]['reason']),('hold','unverified_calibration'))
        r,_=run([COKE_STAND],stamps=dict(depth=10.,color=10.,info=10.,tf=9.));self.assertEqual(r[0]['reason'],'missing_or_stale_sensor')

if __name__=='__main__':unittest.main()
