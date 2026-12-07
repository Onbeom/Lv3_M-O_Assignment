"""NEW CPU-only study of the existing v13m order from CURRENT read. No device, execution or certification."""
import hashlib,importlib.util,json,math,sys,time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
HERE=Path(__file__).resolve().parent;LESSON=HERE.parent;REPO=LESSON.parents[1]
sys.path.insert(0,str(LESSON))
import capture_move_plan as P1
import capture_move_plan_v2 as P2
import capture_lidar_measured as LM

def main():
    start_time=time.monotonic();out=HERE/'current_unfold_study';out.mkdir(exist_ok=False)
    actual=json.loads((HERE/'new_physical_read_result.json').read_text());start=actual['samples'][-1]['present_ticks']
    planpath=REPO/'artifacts/pi_capture_release_v13m/move_plan_unfold_B.json';p=json.loads(planpath.read_text());target=p['target_ticks'];off=p['offsets']
    pre=P1.to_tick(math.radians(80.)+off[2]);specs=[]
    if start[2]>pre:specs.append((2,pre))
    specs +=[(j,target[j]) for j in (3,2,1,0)]
    urdfs={}
    for mm in (75.,83.,91.):
        u=out/('robot_lidar_'+str(int(mm))+'mm.urdf');geo=LM.make_urdf(u,mm/1000.)
        P2._URDF_GEO[str(u)]=P2.lidar_geometry(geo);urdfs[str(mm)]=u
    with ProcessPoolExecutor(4) as ex:result,samples=P2.analyse(start,specs,urdfs,ex)
    report=dict(actual_snapshot_sha=hashlib.sha256((HERE/'new_physical_read_result.json').read_bytes()).hexdigest(),
      original_v13m_plan_sha=hashlib.sha256(planpath.read_bytes()).hexdigest(),start_ticks=start,target_ticks=target,
      nominal_path_result=result,execution_allowed=False,physical_motion=False,elapsed_s=time.monotonic()-start_time,
      limitations=['nominal gripper .01m; current physical gripper not modelled here',
       'actual v13m compensation/bias envelope not covered; no approval from nominal centerline',
       'cables/support/real tolerances and motor Goal/Drive Mode unverified',
       'old from_present user operator-watch exception is history, not new review approval'])
    (out/'study.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(dict(out=str(out),nominal_ok=result['ok'],n_samples=result['n_samples'],current_max=result['load']['max_expected_current_ma'],execution_allowed=False,elapsed_s=report['elapsed_s'])))
if __name__=='__main__':main()
