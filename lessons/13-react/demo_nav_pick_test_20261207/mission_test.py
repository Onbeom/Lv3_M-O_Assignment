#!/usr/bin/env python3
"""Isolated text -> planner -> localisation -> search/Nav2 -> locate -> pick-attempt test.

No production module is modified/imported. All supplied actuator adapters are SIMULATION ONLY.
An actual robot adapter needs a separate Lv3 review, drive/pick pose transitions and Pi capability checks.
No short-distance cap is imposed: the registered map zones and Nav2 determine route length.
"""
import argparse
import base64
import json
import math
from pathlib import Path
import threading
import time
import uuid
from urllib.request import Request, urlopen

LABELS = ('can', 'pet', 'pack')
PLAN_SCHEMA = {'type': 'object', 'additionalProperties': False, 'properties': {
    'target': {'type': 'string', 'enum': list(LABELS)},
    'zones': {'type': 'array', 'minItems': 1, 'maxItems': 8, 'items': {'type': 'string'}},
    'pick': {'type': 'boolean'}, 'reason': {'type': 'string'}},
    'required': ['target', 'zones', 'pick', 'reason']}


def finite_vector(x, n):
    if not isinstance(x, (tuple, list)) or len(x) != n or any(isinstance(v, bool) for v in x):
        raise ValueError('bad vector shape')
    if not all(isinstance(v, (float, int)) and math.isfinite(v) for v in x):
        raise ValueError('nonfinite vector')
    return tuple(float(v) for v in x)


def validate_plan(plan, zones):
    if not isinstance(plan, dict) or set(plan) != {'target', 'zones', 'pick', 'reason'}:
        raise ValueError('Planner may only choose target and registered zones, not coordinates or commands')
    if plan['target'] not in LABELS or type(plan['pick']) is not bool or not isinstance(plan['reason'], str):
        raise ValueError('Invalid target/intent')
    names = plan['zones']
    if (not isinstance(names, list) or not 1 <= len(names) <= 8 or any(not isinstance(z, str) for z in names)
            or len(set(names)) != len(names) or any(z not in zones for z in names)):
        raise ValueError('Unknown/duplicate/too many search zones')
    for name in names:
        finite_vector(zones[name], 3)
    return plan


def plan_with_ollama(text, zones, image=None):
    """Local cached model only. No model pull or installation; failure is reported, not fabricated."""
    prompt = (
        'You plan a recycling robot TEST. Interpret this Korean text: ' + text + '\n'
        'Choose target can (콜라/캔), pet (페트병), or pack (초코에몽/종이팩). '
        'Choose an ordered subset of registered search zones: ' + json.dumps(list(zones), ensure_ascii=False)
        + '. Do not invent coordinates, velocities or arm commands. pick=true only if instructed to grasp. '
        'Return target,zones,pick,reason as JSON. No claim that an object was found or grasped.')
    msg = {'role': 'user', 'content': prompt}
    if image:
        msg['images'] = [base64.b64encode(Path(image).read_bytes()).decode()]
    body = dict(model='gemma4:e4b', stream=False, think=False, format=PLAN_SCHEMA,
                options={'num_ctx': 4096, 'num_predict': 256, 'temperature': .0}, messages=[msg])
    t0 = time.monotonic()
    req = Request('http://127.0.0.1:11434/api/chat', data=json.dumps(body).encode(),
                  headers={'Content-Type': 'application/json'})
    with urlopen(req, timeout=60) as response:
        raw = json.load(response)
    plan = validate_plan(json.loads(raw['message']['content']), zones)
    return plan, dict(source='ollama', model=body['model'], seconds=time.monotonic()-t0,
                      output_tokens=raw.get('eval_count'))


class Halt(RuntimeError):
    pass


def target_point(d, label, now):
    if (not isinstance(d, dict) or d.get('label') != label or d.get('frame') != 'map'
            or d.get('depth_valid') is not True or d.get('ambiguous') is not False
            or not isinstance(d.get('stamp'), (int, float)) or not 0 <= now-d['stamp'] <= .5):
        raise Halt('unusable_or_stale_target')
    return finite_vector(d.get('point'), 3)


def approach_goal(robot_pose, point, stand_off=.40):
    x, y, _ = finite_vector(robot_pose, 3)
    tx, ty, _ = finite_vector(point, 3)
    d = math.hypot(tx-x, ty-y)
    if d < stand_off + .03:
        raise Halt('already_near_target_reobserve_before_arm')
    angle = math.atan2(ty-y, tx-x)
    return (tx-stand_off*math.cos(angle), ty-stand_off*math.sin(angle), angle)


class Mission:
    def __init__(self, port, clock=time.monotonic, stop=None):
        self.port, self.clock = port, clock
        self.stop = stop if stop is not None else threading.Event()
        self.events = []
        self.run_id = uuid.uuid4().hex

    def event(self, stage, **values):
        d = dict(t=self.clock(), stage=stage, **values)
        self.events.append(d)
        return d

    def check(self):
        if self.stop.is_set():
            raise Halt('cancelled')

    def nav(self, pose, purpose, timeout):
        self.check()
        self.port.require_ready()
        self.event('nav_goal', pose=list(pose), purpose=purpose, transport=self.port.nav_transport)
        result = self.port.navigate(pose, timeout, self.stop)
        self.event('nav_result', **result)
        self.check()
        if result.get('status') != 'succeeded':
            raise Halt('navigation_' + str(result.get('status')))

    def run(self, text, plan, zones, nav_timeout=900.):
        # Even an invalid plan is followed by stop/cancel, with an auditable terminal result.
        status, found = 'error', None
        try:
            if not isinstance(nav_timeout, (int, float)) or not math.isfinite(nav_timeout) or not 1 <= nav_timeout <= 3600:
                raise Halt('invalid_navigation_timeout')
            validate_plan(plan, zones)
            self.event('text', text=text)
            self.event('plan', plan=plan)
            self.check()
            pose = self.port.localize()
            self.event('localized', pose=list(finite_vector(pose, 3)), source=self.port.localisation_source)
            for name in plan['zones']:
                self.nav(zones[name], 'search:' + name, nav_timeout)
                self.check()
                d = self.port.detect(plan['target'])
                if d is None:
                    self.event('not_found', zone=name)
                    continue
                point = target_point(d, plan['target'], self.clock())
                self.event('located', point=list(point), detection_source=d.get('source'), frame='map')
                found = d
                break
            if found is None:
                raise Halt('target_not_found')
            if not plan['pick']:
                status = 'located_only'
            else:
                goal = approach_goal(self.port.localize(), point)
                self.nav(goal, 'approach_target', nav_timeout)
                self.check()
                # Do not grasp at the stale position observed before a potentially long Nav2 trip.
                fresh = self.port.detect(plan['target'])
                current = target_point(fresh, plan['target'], self.clock())
                if math.dist(point, current) > .08:
                    raise Halt('target_moved_or_wrong_instance')
                self.port.require_ready()
                command_id = uuid.uuid4().hex
                self.event('pick_requested', command_id=command_id, point=list(current),
                           frame='map', method=self.port.pick_method)
                result = self.port.pick(fresh, command_id, self.stop)
                self.event('pick_result', **result)
                self.check()
                if result.get('command_id') != command_id:
                    raise Halt('pick_ack_mismatch')
                state = result.get('state')
                if state not in ('picked', 'missed', 'not_ready', 'unconfirmed'):
                    raise Halt('invalid_pick_ack')
                status = state
                # A grasp attempt terminates the demonstration. No implicit loaded return/navigation/open.
        except (Halt, ValueError) as exc:
            status = str(exc)
            self.event('halt', reason=status)
        except Exception as exc:
            status = 'exception'
            self.event('halt', reason=repr(exc))
        finally:
            try:
                self.port.cancel_and_stop()
            except Exception as exc:
                status = 'stop_unconfirmed'
                self.event('stop_error', reason=repr(exc))
        report = dict(run_id=self.run_id, status=status, environment=self.port.environment,
                      physical_demonstration=False, events=self.events,
                      note='Simulation results are never physical grasp/motion evidence.')
        return report


class FakePort:
    """Explicit synthetic test observations and synthetic grasp result, never hardware feedback."""
    environment = 'pure_simulation'
    nav_transport = 'fake_nav2_port'
    localisation_source = 'synthetic_pose'
    pick_method = 'synthetic_ack_no_arm_motion'

    def __init__(self, clock=time.monotonic, found_after=2, nav_result='succeeded', pick_result='missed'):
        self.clock, self.found_after = clock, found_after
        self.nav_result, self.pick_result = nav_result, pick_result
        self.pose = (0., 0., 0.)
        self.navigations = []; self.detections = 0; self.picks = []; self.stopped = False

    def localize(self): return self.pose
    def require_ready(self): return None
    def navigate(self, pose, timeout, stop):
        self.navigations.append(tuple(pose))
        if stop.is_set(): return {'status': 'cancelled'}
        if self.nav_result == 'succeeded': self.pose = tuple(pose)
        return dict(status=self.nav_result, distance_is_not_limited_to_short_demo=True)
    def detect(self, label):
        self.detections += 1
        if self.detections < self.found_after: return None
        return dict(label=label, point=[4.8, 2., .06], frame='map', stamp=self.clock(),
                    depth_valid=True, ambiguous=False, source='synthetic_depth_fixture')
    def pick(self, observation, command_id, stop):
        self.picks.append(command_id)
        return dict(command_id=command_id, state=self.pick_result, physical_arm_motion=False)
    def cancel_and_stop(self): self.stopped = True


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--mode', choices=('pure-sim', 'plan-only', 'nav2-sim'), default='pure-sim')
    ap.add_argument('--text', required=True)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--scene', type=Path, required=True)
    ap.add_argument('--plan', type=Path, help='Explicit fixture plan (NOT a live LLM call)')
    ap.add_argument('--image', type=Path, help='Optional image for local cached planner')
    a = ap.parse_args()
    scene = json.loads(a.scene.read_text())
    zones = scene['zones']
    try:
        if a.plan:
            plan = validate_plan(json.loads(a.plan.read_text()), zones)
            planner = dict(source='fixture_plan_not_llm')
        else:
            plan, planner = plan_with_ollama(a.text, zones, a.image)
    except Exception as exc:
        # Planning precedes ROS construction. An unavailable/slow model cannot trigger movement.
        result = dict(status='planner_error',error=f'{type(exc).__name__}: {exc}',
                      environment='planning_only',physical_demonstration=False,
                      robot_commands_sent=0)
        a.out.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
        print(json.dumps(result,ensure_ascii=False),flush=True)
        return 2
    if a.mode == 'plan-only':
        result = dict(environment='planning_only', physical_demonstration=False, plan=plan)
    else:
        if a.mode == 'nav2-sim':
            from nav2_sim_port import Nav2SimPort
            port = Nav2SimPort()
        else:
            port = FakePort()
        mission = Mission(port)
        try:
            result = mission.run(a.text, plan, zones)
        except KeyboardInterrupt:
            mission.stop.set(); port.cancel_and_stop()
            result = dict(status='ctrl_c', environment=port.environment, physical_demonstration=False,
                          events=mission.events)
        finally:
            if hasattr(port, 'close'): port.close()
    result['planner'] = planner
    a.out.write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
