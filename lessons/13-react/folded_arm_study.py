"""Offline local sensitivity about a measured folded pose, never a motion plan."""
import hashlib
import json
from pathlib import Path
import numpy as np
from scipy.optimize import linprog
from scipy.spatial import ConvexHull
from camera_mesh_audit import audit,corners
from camera_surface_audit import probe
from nominal_urdf_fk import Tree

def common_hull_radius(a,b):
    equations=np.vstack((ConvexHull(np.unique(np.asarray(a,float),axis=0)).equations,ConvexHull(np.unique(np.asarray(b,float),axis=0)).equations))
    normals=equations[:,:3];lengths=np.linalg.norm(normals,axis=1)
    if not np.isfinite(equations).all() or np.any(lengths<1e-9):raise ValueError('invalid convex hull planes')
    normals=normals/lengths[:,None];offset=equations[:,3]/lengths
    result=linprog([0,0,0,-1],A_ub=np.column_stack((normals,np.ones(len(normals)))),b_ub=-offset,bounds=[(None,None)]*4,method='highs',options={'time_limit':2.})
    if not result.success:raise ValueError('common hull LP incomplete')
    residual=normals@result.x[:3]+result.x[3]+offset
    if not np.isfinite(result.x).all() or np.max(residual)>1e-7:raise ValueError('invalid common hull witness')
    return dict(common_hull_insphere_radius_m=float(result.x[3]),centre=result.x[:3].tolist(),maximum_plane_violation=float(np.max(residual)),interpretation='Convex envelope overlap proxy only, NOT actual mesh penetration, contact force or safe detachment')

def run(urdf,repo,snapshot,binary):
    saved=json.loads(Path(snapshot).read_text());sample=saved['classification']['samples'][-1];q=np.array(sample['logical_joints'],float);grip=sample['gripper_m'];tree=Tree(urdf)
    variations={'baseline':[0,0,0,0],'q2_plus':[0,.03,0,0],'q2_minus':[0,-.03,0,0],'q3_plus':[0,0,.03,0],'q3_minus':[0,0,-.03,0],'q4_plus':[0,0,0,.03],'q4_minus':[0,0,0,-.03],'combined_plus2_minus3_minus4':[0,.03,-.03,-.03]}
    pairs=[(('link2',0),('link4',0)),(('link2',0),('link5',0)),(('base_link',0),('link3',0)),(('base_scan',0),('gripper_left_link',0)),(('base_scan',0),('gripper_right_link',0))]
    cases=[]
    for name,delta in variations.items():
        candidate=(q+delta).tolist();geometry=audit(urdf,repo,candidate,grip,include_vertices=True)
        records={(r['link'],r['index']):r for r in geometry['geometry']};response=[]
        for a,b in pairs:
            response.append(dict(pair=[list(a),list(b)],proxy=common_hull_radius(records[a]['vertices'],records[b]['vertices'])))
        positions=dict(zip(('joint1','joint2','joint3','joint4'),candidate))
        origins={link:tree.transform(link,positions,root='base_footprint')[:3,3].tolist() for link in ('link4','link5','camera_color_optical_frame')}
        result=probe(urdf,repo,candidate,binary,grip)
        contacts=[dict(a=p['a'],b=p['b'],count=len(p['contacts']),saturated=len(p['contacts'])>=p['contact_limit']) for p in result['probe']['pairs'] if p['contact_reported']]
        cases.append(dict(name=name,virtual_delta_rad=delta,logical=candidate,origins=origins,proxy_responses=response,surface_contacts=contacts))
    return dict(status='folded_pose_virtual_sensitivity_only',execution_allowed=False,physical_pose_certified=False,source_snapshot=str(snapshot),snapshot_sha256=hashlib.sha256(Path(snapshot).read_bytes()).hexdigest(),urdf_sha256=hashlib.sha256(Path(urdf).read_bytes()).hexdigest(),binary_sha256=hashlib.sha256(Path(binary).read_bytes()).hexdigest(),cases=cases,limitations=['All variations are mathematical counterfactuals around a measured pose, NOT movement instructions','Source pose violates R6 limits; no recovery exemption or limit change','Contact hull radius is an enclosing-volume proxy, not actual penetration or contact unloading','No support normal, friction, load, motor effort, cable or physical-frame validation','Surface counts can saturate and cannot establish contact-area bounds','No allowed-contact matrix or dynamically safe detachment/trajectory proof','No current motor feedback for execution and no device access'])

if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser();p.add_argument('--urdf',required=True);p.add_argument('--repo',required=True);p.add_argument('--snapshot',required=True);p.add_argument('--binary',required=True);p.add_argument('--out',required=True);a=p.parse_args();r=run(a.urdf,a.repo,a.snapshot,a.binary)
    with Path(a.out).open('x') as f:json.dump(r,f,indent=2)
    print(json.dumps(dict(status=r['status'],execution_allowed=False,cases=len(r['cases']))))
