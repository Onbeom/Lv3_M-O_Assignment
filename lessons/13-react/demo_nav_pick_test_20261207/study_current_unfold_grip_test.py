"""NEW CPU-only sensitivity study: measured gripper tick interpreted by nominal driver conversion.
No device calls, no execution approval. Existing original geometry/functions remain unchanged.
"""
import hashlib,json,math,subprocess,sys,tempfile,time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve().parent;LESSON=HERE.parent;REPO=LESSON.parents[1]
sys.path.insert(0,str(LESSON))
import capture_move_plan as P1,capture_move_plan_v2 as P2,capture_lidar_measured as LM,capture_pose_v2_geometry as G
from camera_surface_audit import export_geometry
GRIP=None

def check_pose(args):
    urdf,q=args;data,_=export_geometry(str(urdf),str(REPO),q,GRIP);n,rest=data.split('\n',1)
    with tempfile.TemporaryDirectory(prefix='demo-grip-fcl-') as t:
        p=Path(t)/'geo';p.write_text(str(int(n)+1)+'\n'+rest+P1.FLOOR)
        result=json.loads(subprocess.run([str(P2.F.BIN),str(p)],capture_output=True,text=True,check=True,timeout=60).stdout)
    rel={}
    for x in result['pairs']:
        a,b=x['a'][0],x['b'][0]
        if P2.F.relevant(a,b) or ('floor' in (a,b) and (a in P2.F.ARM or b in P2.F.ARM)):
            k='~'.join(sorted((a,b)));rel[k]=min(rel.get(k,9.),x['min_distance_m'])
    geo=P2._URDF_GEO[str(urdf)];center=np.array(geo['box_center']);half=np.array(geo['box'])/2
    tree,meshes,_,_=G._cache();pos=dict(zip(('joint1','joint2','joint3','joint4'),q))
    pos.update(gripper_left_joint=GRIP,gripper_right_joint=GRIP,wheel_left_joint=0.,wheel_right_joint=0.)
    penetration={}
    for name,parts in meshes.items():
        tf=tree.transform(name,pos,root='base_footprint');verts=np.vstack([v@(tf@o)[:3,:3].T+(tf@o)[:3,3] for o,v in parts])
        d=half-np.abs(verts-center);inside=np.all(d>0,axis=1)
        penetration['~'.join(sorted(('base_scan',name)))]=float(d[inside].min(axis=1).max()) if inside.any() else 0.
    return rel,penetration

def main():
    global GRIP
    began=time.monotonic();out=HERE/'current_unfold_measured_grip_study';out.mkdir(exist_ok=False)
    actual=json.loads((HERE/'new_physical_read_result.json').read_text());last=actual['samples'][-1];start=last['present_ticks']
    GRIP=(last['gripper_tick']-2047)*math.pi/2048*(-.015)
    p=json.loads((REPO/'artifacts/pi_capture_release_v13m/move_plan_unfold_B.json').read_text());target=p['target_ticks'];off=p['offsets']
    specs=[(2,P1.to_tick(math.radians(80.)+off[2]))]+[(j,target[j]) for j in (3,2,1,0)]
    urdfs={}
    for mm in (75.,83.,91.):
        u=out/('robot_lidar_'+str(mm)+'mm.urdf');geo=LM.make_urdf(u,mm/1000.);P2._URDF_GEO[str(u)]=P2.lidar_geometry(geo);urdfs[str(mm)]=u
    P2.check_pose=check_pose
    with ProcessPoolExecutor(4) as ex:result,samples=P2.analyse(start,specs,urdfs,ex)
    report=dict(gripper_m=GRIP,gripper_tick=last['gripper_tick'],nominal_path_result=result,execution_allowed=False,
       limitations=['nominal driver conversion, current actual driver source equivalence not certified here',
         'gripper fixed at one measured nominal value; tolerance/compensation/cable/start Goal/Drive Mode not certified'],elapsed_s=time.monotonic()-began)
    (out/'study.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(dict(out=str(out),nominal_ok=result['ok'],gripper_m=GRIP,execution_allowed=False,elapsed_s=report['elapsed_s'])),flush=True)
if __name__=='__main__':main()
