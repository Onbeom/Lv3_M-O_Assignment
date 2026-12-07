#!/usr/bin/env python3
"""SIMULATION ONLY: user text -> actual cached LLM -> actual Nav2 -> mock navigation, optional live RViz.
Perception and grasp are synthetic; no actual arm moves. Never a physical demo adapter.
"""
import argparse,hashlib,json,os,sys,time,uuid
from pathlib import Path
HERE=Path(__file__).resolve().parent;LESSON=HERE.parent;COMPARE=LESSON/'nav_cfg/compare_dwb_rpp'
sys.path.insert(0,str(COMPARE))
from compare_runtime import Supervisor
from compare_map import write_map

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--text');p.add_argument('--view',action='store_true');p.add_argument('--domain',type=int,choices=(77,78),default=78);a=p.parse_args()
 text=a.text or input('텍스트 지시(모의 로봇): ').strip()
 if not text:raise SystemExit('empty instruction; nothing started')
 if a.view and not os.environ.get('DISPLAY'):raise SystemExit('DISPLAY missing; omit --view, no ROS started')
 out=HERE/'runs'/('interactive_'+time.strftime('%Y%m%d-%H%M%S')+'_'+uuid.uuid4().hex[:8]);out.mkdir(parents=True,exist_ok=False)
 s=Supervisor(out,a.domain);s.env.update(P3_DEMO_NAV_SIM='1',PYTHONDONTWRITEBYTECODE='1',P3_DEMO_SUPERVISED='1',P3_DEMO_OWNER_MANIFEST=str(out/'processes.json'))
 error=None
 try:
  s.preflight();write_map(out/'map')
  commands=[('mock',[sys.executable,'-B',str(COMPARE/'compare_mock.py'),'--truth',str(out/'truth.jsonl')]),
    ('pi_mock_executor',[sys.executable,'-B',str(LESSON/'pi_exec_cont.py')]),
    ('nav',['ros2','launch',str(LESSON/'nav2_lab.launch.py'),'loc:=amcl',f'map:={out}/map/rooms.yaml',f'params:={COMPARE}/rpp_draft.yaml'])]
  if a.view:commands +=[('visual_robot',[sys.executable,'-B',str(HERE/'simulation_robot_view_test.py')]),('rviz',['rviz2','-d',str(HERE/'simulation_view_test.rviz')])]
  commands +=[('mission',[sys.executable,'-B',str(HERE/'mission_test.py'),'--mode','nav2-sim','--text',text,'--scene',str(HERE/'scene_SIMULATION_ONLY.json'),'--out',str(out/'mission_result.json')])]
  sources=[Path(__file__),HERE/'simulation_robot_view_test.py',HERE/'simulation_view_test.rviz',HERE/'mission_test.py',HERE/'nav2_sim_port.py',HERE/'nav_goal_ledger.py',HERE/'zero_observation.py',LESSON/'nav2_lab.launch.py',LESSON/'nav_bridge.py',LESSON/'pi_exec_cont.py',COMPARE/'rpp_draft.yaml',COMPARE/'compare_mock.py']
  (out/'manifest.json').write_text(json.dumps(dict(simulation_only=True,physical_navigation=False,physical_pick=False,
      synthetic_perception=True,synthetic_grasp=True,text=text,commands=commands,source_sha256={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}),ensure_ascii=False,indent=2))
  print('SIMULATION ONLY | 실제 LLM / Nav2, 모의 물품 위치와 집기 ACK, 실물 미실행',flush=True)
  print('로그: '+str(out),flush=True)
  for name,command in commands:
   child=s.start(name,command)
   if name=='mission':s.wait(child,240.)
 except BaseException as e:error=type(e).__name__+':'+str(e)
 finally:
  try:s.cleanup()
  except BaseException as e:error=str(error)+' cleanup:'+str(e)
 (out/'run_result.json').write_text(json.dumps(dict(error=error,out=str(out),simulation_only=True),indent=2))
 print(json.dumps(dict(error=error,out=str(out)),ensure_ascii=False),flush=True)
 return 1 if error else 0
if __name__=='__main__':raise SystemExit(main())
