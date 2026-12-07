#!/usr/bin/env python3
"""Owned, bounded ROS Nav2 simulation. Reuses existing launch WITHOUT changing it.

Only domains 77/78, LOCALHOST loopback, no static peers. All outputs under a new test run folder.
The mock robot is moved by actual Nav2; detection and grasp are synthetic, explicitly recorded.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import time
import uuid

HERE = Path(__file__).resolve().parent
LESSON = HERE.parent
COMPARE = LESSON / 'nav_cfg/compare_dwb_rpp'
sys.path.insert(0, str(COMPARE))
from compare_runtime import Supervisor
from compare_map import write_map


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--domain', type=int, choices=(77,78), default=78)
    ap.add_argument('--fixture-plan', action='store_true', help='No LLM call; mark plan as synthetic')
    ap.add_argument('--preview-only',action='store_true',help='Validate isolated no-bridge preview endpoints, no mock motion')
    a = ap.parse_args()
    out = HERE / 'runs' / (time.strftime('%Y%m%d-%H%M%S')+'_'+uuid.uuid4().hex[:8])
    out.mkdir(parents=True, exist_ok=False)
    supervisor = Supervisor(out, a.domain)
    supervisor.env.update(P3_DEMO_NAV_SIM='1', PYTHONDONTWRITEBYTECODE='1',P3_DEMO_SUPERVISED='1',
                          P3_DEMO_OWNER_MANIFEST=str(out/'processes.json'))
    error = None
    try:
        supervisor.preflight()
        write_map(out/'map')
        text = '입구를 확인한 뒤 먼 쪽까지 탐색해서 초코에몽을 찾아 Nav2로 이동하고 집기를 시도해'
        observer = [sys.executable, '-B', str(HERE/'mission_test.py'), '--mode', 'nav2-sim',
                    '--text', text, '--scene', str(HERE/'scene_SIMULATION_ONLY.json'),
                    '--out', str(out/'mission_result.json')]
        if a.fixture_plan:
            observer += ['--plan', str(HERE/'plan_FIXTURE_NOT_LLM.json')]
        # Planning is text-only. Visual localisation belongs to the separate perception stage.
        commands = [
            ('mock',[sys.executable,'-B',str(COMPARE/'compare_mock.py'),'--truth',str(out/'truth.jsonl')]),
            ('pi_mock_executor',[sys.executable,'-B',str(LESSON/'pi_exec_cont.py')]),
            ('nav',['ros2','launch',str(LESSON/'nav2_lab.launch.py'),'loc:=amcl',
                    f'map:={out}/map/rooms.yaml',f'params:={COMPARE}/rpp_draft.yaml']),
            ('mission',observer)]
        if a.preview_only:
            commands=[('preview',['ros2','launch',str(HERE/'demo_nav2_test.launch.py'),f'map:={out}/map/rooms.yaml']),
                      ('mission',[sys.executable,'-B',str(HERE/'preview_observer_test.py'),'--out',str(out/'preview_result.json')])]
        sources = [HERE/'mission_test.py',HERE/'nav2_sim_port.py',Path(__file__),
                   LESSON/'nav2_lab.launch.py',LESSON/'nav_bridge.py',LESSON/'pi_exec_cont.py',
                   COMPARE/'rpp_draft.yaml',COMPARE/'compare_mock.py',HERE/'nav_goal_ledger.py',HERE/'zero_observation.py',
                   HERE/'demo_nav2_test.launch.py',HERE/'preview_isolation.py',HERE/'preview_observer_test.py']
        (out/'manifest.json').write_text(json.dumps(dict(
            simulation_only=True,physical_demonstration=False,domain=a.domain,
            perception='synthetic_depth_fixture',grasp='synthetic_ACK_no_arm_motion',
            commands=commands,source_sha256={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}),indent=2))
        for name,cmd in commands:
            child = supervisor.start(name,cmd)
            if name=='preview':
                until=time.monotonic()+8.
                while time.monotonic()<until:
                    if child.poll() is not None:raise RuntimeError('preview preflight refused')
                    if 'TEST_PREVIEW_EMPTY_DOMAIN_OK' in (out/'preview.log').read_text(errors='replace'):break
                    supervisor.snapshot();supervisor.sleep(.05)
                else:raise TimeoutError('preview isolation preflight timeout')
            if name == 'mission': supervisor.wait(child,240)
    except BaseException as exc:
        error = f'{type(exc).__name__}: {exc}'
    finally:
        try: supervisor.cleanup()
        except BaseException as exc: error = str(error)+' cleanup:'+str(exc)
    (out/'run_result.json').write_text(json.dumps(dict(error=error,out=str(out)),indent=2))
    print(json.dumps(dict(error=error,out=str(out)),ensure_ascii=False),flush=True)
    return 1 if error else 0


if __name__ == '__main__':
    sys.exit(main())
