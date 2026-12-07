"""Offline separating-plane witnesses, retaining every unresolved contact pair."""
import hashlib
import itertools
from pathlib import Path
import numpy as np
from scipy.optimize import linprog
from scipy.spatial import ConvexHull,QhullError
from camera_mesh_audit import audit

def reduce_vertices(v):
    v=np.asarray(v,float)
    if v.ndim!=2 or v.shape[1]!=3 or len(v)<4 or not np.isfinite(v).all():raise ValueError('finite solid geometry required')
    try:return v[ConvexHull(v).vertices]
    except QhullError:return v # Degenerate geometry is never silently discarded.

def separation(a,b):
    a=reduce_vertices(a);b=reduce_vertices(b)
    # Maximize projected gap with bounded normal components, then independently
    # recompute a normalized support-plane witness. Infeasible/ambiguous fails closed.
    aa=np.column_stack((a,-np.ones(len(a)),np.zeros(len(a))))
    bb=np.column_stack((-b,np.ones(len(b)),np.ones(len(b))))
    result=linprog([0,0,0,0,-1],A_ub=np.vstack((aa,bb)),b_ub=np.zeros(len(a)+len(b)),bounds=[(-1,1)]*3+[(None,None)]*2,method='highs',options={'time_limit':2.})
    if not result.success:return dict(separated=False,reason='solver_incomplete',solver_status=int(result.status))
    n=result.x[:3];length=float(np.linalg.norm(n))
    if not np.isfinite(n).all() or length<1e-9:return dict(separated=False,reason='no_separating_witness')
    n=n/length;amax=float(np.max(a@n));bmin=float(np.min(b@n));gap=bmin-amax
    if not np.isfinite(gap) or gap<=1e-6:return dict(separated=False,reason='hulls_overlap_or_touch_numerically')
    return dict(separated=True,normal=n.tolist(),a_support_max=amax,b_support_min=bmin,projected_gap_m=gap,reason='nominal_support_plane_witness')

def screen(urdf,repo,q,grip=.01):
    raw=audit(urdf,repo,q,grip,include_vertices=True)
    if raw['missing']:raise ValueError('incomplete geometry cannot be screened')
    removed=[r for r in raw['geometry'] if r['link']=='pi_camera_link']
    geometry=[r for r in raw['geometry'] if r['link']!='pi_camera_link']
    prepared={};pairs=[]
    for r in geometry:prepared[(r['link'],r['index'])]=reduce_vertices(r['vertices'])
    for a,b in itertools.combinations(geometry,2):
        if a['link']==b['link']:continue # One rigid link's components are the same body.
        keya=(a['link'],a['index']);keyb=(b['link'],b['index'])
        w=separation(prepared[keya],prepared[keyb]);w.update(pair=[list(keya),list(keyb)])
        pairs.append(w)
    srdf=Path(repo)/'turtlebot3_manipulation_moveit_config/config/turtlebot3_manipulation.srdf'
    return dict(status='nominal_convex_envelope_screen',execution_allowed=False,physical_pose_certified=False,logical=q,assumed_gripper_m=grip,urdf_sha256=hashlib.sha256(Path(urdf).read_bytes()).hexdigest(),mesh_sha256=raw['mesh_sha256'],removed_nonphysical_links=[r['link'] for r in removed],geometry_count=len(geometry),pairs=pairs,separated_pairs=sum(x['separated'] for x in pairs),unresolved_pairs=[x for x in pairs if not x['separated']],clearance_below_5mm=[x for x in pairs if x['separated'] and x['projected_gap_m']<.005],limitations=['All unresolved inter-link contacts retained, including neighbors: no allowed-contact exclusions','Positive witness means nominal convex-envelope separation only; transformed cylinder bounding boxes are conservative','Mesh concavity may create false positives; no global clearance/swept path certificate','Floor/support/cables, physical TF, calibration and current start pose remain unverified','Original URDF is unchanged; absent Pi camera link excluded from this derived screen only'])
