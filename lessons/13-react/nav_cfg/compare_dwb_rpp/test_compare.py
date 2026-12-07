import copy
import json
import math
from pathlib import Path
import signal
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
import yaml
from compare_map import load_rooms, write_map, cell, center, clearance, validate, GOALS, polygon_distance
from compare_metrics import assess
from compare_runtime import Supervisor, isolated_env, owned, TOKEN_KEY


class MapTests(unittest.TestCase):
    def test_native_map_roundtrip_and_flip(self):
        with tempfile.TemporaryDirectory() as tmp:
            out=Path(tmp)/'map';report=write_map(out)
            y=yaml.safe_load((out/'rooms.yaml').read_text());self.assertEqual(y['resolution'],.02)
            head,payload=(out/'rooms.pgm').read_bytes().split(b'255\n',1)
            self.assertEqual(head,b'P5\n300 250\n')
            image=np.frombuffer(payload,dtype=np.uint8).reshape(250,300)
            grid,res,start=load_rooms()
            np.testing.assert_array_equal(image[::-1]==0,grid)
            self.assertEqual(report['extent_m'],[6.,5.])
            for row,col in ((0,0),(0,299),(249,0),(249,299),(76,171)):
                self.assertEqual(cell(*center(row,col,res),res),(row,col))
            self.assertEqual(y['origin'],[0.,0.,0.]);self.assertEqual(start,(1.,1.,.3))
    def test_wall_and_goal_connectivity(self):
        g,r,s=load_rooms();validate(g,r,s)
        self.assertTrue(g[cell(3.42,1.,r)])
        self.assertFalse(g[cell(3.42,2.05,r)])
        self.assertTrue(all(clearance(g,r,p)>0 for p in [s,*GOALS]))
    def test_closed_door_and_collision_goals_rejected(self):
        g,r,s=load_rooms(door=0.)
        with self.assertRaisesRegex(ValueError,'disconnected'):validate(g,r,s)
        g,r,s=load_rooms()
        with self.assertRaisesRegex(ValueError,'collision'):validate(g,r,s,[(3.42,1.,0.)])
    def test_rectangle_cell_distance_rotation(self):
        a=np.array([[0,0],[1,0],[1,1],[0,1]],dtype=float)
        self.assertAlmostEqual(polygon_distance(a,a+[2,0]),1)
        self.assertEqual(polygon_distance(a,a+[.5,.5]),0)
        self.assertAlmostEqual(polygon_distance(a,a+[2,2]),math.sqrt(2))
        g,r,_=load_rooms();self.assertEqual(clearance(g,r,(.1,.1,math.pi/4)),0)
    def test_existing_output_not_overwritten(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(FileExistsError):write_map(tmp)


class FakeClock:
    def __init__(self):self.t=0.
    def __call__(self):return self.t
    def sleep(self,n):self.t+=n


class FakeProc:
    def __init__(self):self.data={};self.sent=[]
    def records(self):return list(self.data.values())
    def get(self,pid):return self.data.get(pid)
    def send(self,pid,sig):self.sent.append((pid,sig));self.data.pop(pid,None)


class Child:
    def __init__(self,pid):self.pid=pid;self.returncode=None
    def poll(self):return self.returncode


class RuntimeTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.proc=FakeProc();self.clock=FakeClock();self.spawn_count=0
        self.s=Supervisor(self.temp.name,77,env={},proc=self.proc,popen=self.spawn,
                          clock=self.clock,sleep=self.clock.sleep)
    def spawn(self,*args,**kw):
        self.spawn_count+=1;pid=100+self.spawn_count
        self.proc.data[pid]={'pid':pid,'start':pid*10,'state':'S','env':dict(kw['env'])}
        return Child(pid)
    def test_network_settings_not_inherited(self):
        env=isolated_env({'ROS_DOMAIN_ID':'23','ROS_STATIC_PEERS':'10.2.150.121',
            'CYCLONEDDS_URI':'real.xml','ROS_DISCOVERY_SERVER':'real','FASTRTPS_DEFAULT_PROFILES_FILE':'real'},78,'abc','/tmp/a')
        self.assertEqual(env['ROS_DOMAIN_ID'],'78');self.assertNotIn('ROS_STATIC_PEERS',env)
        self.assertNotIn('ROS_DISCOVERY_SERVER',env);self.assertNotIn('FASTRTPS_DEFAULT_PROFILES_FILE',env)
        self.assertIn('name="lo"',env['CYCLONEDDS_URI']);self.assertNotIn('real',env['CYCLONEDDS_URI'])
        self.assertEqual(env['RMW_IMPLEMENTATION'],'rmw_cyclonedds_cpp')
        for domain in (23,0,79):
            with self.assertRaises(ValueError):isolated_env({},domain,'abc','/tmp/a')
    def test_domain_in_use_refuses_without_signal(self):
        self.proc.data[9]={'pid':9,'start':1,'state':'S','env':{'ROS_DOMAIN_ID':'77'}}
        with self.assertRaises(RuntimeError):self.s.preflight()
        self.assertEqual(self.proc.sent,[])
    def test_cleanup_only_owned_roots_and_descendants(self):
        self.s.start('first',['fake'])
        self.proc.data[200]={'pid':200,'start':2000,'state':'S','env':dict(self.s.env)}
        for pid,env in ((201,{'ROS_DOMAIN_ID':'77',TOKEN_KEY:'other'}),(202,{'ROS_DOMAIN_ID':'23',TOKEN_KEY:self.s.token})):
            self.proc.data[pid]={'pid':pid,'start':2000,'state':'S','env':env}
        self.s.cleanup()
        self.assertEqual(set(p for p,s in self.proc.sent),{101,200})
        self.assertEqual(set(self.proc.data),{201,202})
        self.assertEqual(json.loads((Path(self.temp.name)/'cleanup.json').read_text())['remaining'],[])
    def test_reused_pid_start_time_never_signaled(self):
        self.s.start('first',['fake']);self.proc.data[101]['start']+=1
        self.s.cleanup();self.assertEqual(self.proc.sent,[])
        old={'pid':101,'start':1010}
        self.assertFalse(owned(self.proc.get(101),old,self.s.token,77))
    def test_partial_start_failure_cleans_first_child(self):
        self.s.start('first',['fake'])
        self.s.popen=lambda *a,**kw:(_ for _ in ()).throw(OSError('spawn failed'))
        try:
            with self.assertRaises(OSError):self.s.start('second',['fake'])
        finally:self.s.cleanup()
        self.assertEqual(self.proc.sent,[(101,signal.SIGINT)])
        self.assertTrue(all(h.closed for h in self.s.logs))
    def test_timeout_and_early_child_exit(self):
        support=self.s.start('support',['fake']);target=self.s.start('observer',['fake'])
        with self.assertRaises(TimeoutError):self.s.wait(target,.3)
        support.returncode=1
        with self.assertRaisesRegex(RuntimeError,'early'):self.s.wait(target,.3)
        self.s.cleanup()
    def test_manifest_write_failure_does_not_skip_signals(self):
        self.s.start('first',['fake'])
        original=Path.write_text
        def fail_manifest(path,*a,**kw):
            if path.name=='processes.json':raise OSError('disk full')
            return original(path,*a,**kw)
        with patch.object(Path,'write_text',fail_manifest):
            with self.assertRaisesRegex(RuntimeError,'persistence'):self.s.cleanup()
        self.assertEqual(self.proc.sent,[(101,signal.SIGINT)])


class PreparationTests(unittest.TestCase):
    def test_initialpose_precedes_planner_and_delayed_response(self):
        from compare_prepare import prepare
        c=FakeClock();events=[];diag={}
        def amcl():
            if c.t<1.4:return False
            if 'amcl' not in events:events.append('amcl')
            return True
        def init():events.append('initialpose');return True
        def stable():return c.t>2.
        def active(name):
            self.assertIn('initialpose',events)
            if name not in events:events.append(name)
            return True
        prepare(amcl,init,stable,active,lambda:True,lambda:c.sleep(.1),diag,clock=c)
        self.assertEqual(events,['amcl','initialpose','controller_server','planner_server','bt_navigator'])
        self.assertEqual(diag['phase'],'ready')
    def test_shared_total_deadline_and_diagnostic_stage(self):
        from compare_prepare import prepare
        c=FakeClock();diag={'last_lifecycle_state':{'planner_server':2}}
        with self.assertRaisesRegex(TimeoutError,'planner_server/get_state'):
            prepare(lambda:c.t>1,lambda:True,lambda:c.t>2,
                lambda name:name!='planner_server',lambda:True,lambda:c.sleep(.1),diag,
                seconds=3.,clock=c)
        self.assertLess(c.t,3.2);self.assertEqual(diag['target'],'planner_server/get_state')
        self.assertEqual(diag['last_lifecycle_state']['planner_server'],2)
    def test_slow_service_has_only_one_outstanding_request(self):
        from compare_prepare import LifecyclePoll
        from types import SimpleNamespace
        calls=[]
        class Future:
            ready=False
            def done(self):return self.ready
            def result(self):return SimpleNamespace(current_state=SimpleNamespace(id=3))
        f=Future()
        service=SimpleNamespace(service_is_ready=lambda:True,
            call_async=lambda req:(calls.append(req) or f))
        diag={'last_lifecycle_state':{}}
        poll=LifecyclePoll({'amcl':service},object,diag)
        for _ in range(100):self.assertFalse(poll.active('amcl'))
        self.assertEqual(len(calls),1)
        f.ready=True;self.assertTrue(poll.active('amcl'))
        self.assertEqual(poll.pending,{});self.assertEqual(diag['last_lifecycle_state']['amcl'],3)
    def test_support_process_exit_during_preparation(self):
        from compare_prepare import prepare
        c=FakeClock()
        def spin():raise RuntimeError('support exited')
        with self.assertRaisesRegex(RuntimeError,'support exited'):
            prepare(lambda:False,lambda:False,lambda:False,lambda n:False,
                    lambda:False,spin,{},clock=c)


class SignalTests(unittest.TestCase):
    def test_term_and_int_run_finally_cleanup(self):
        import run_compare as runner
        for sig in (signal.SIGINT,signal.SIGTERM):
            calls=[];handlers={};old_handlers={s:object() for s in (signal.SIGINT,signal.SIGTERM)}
            def install(s,handler):handlers[s]=handler
            class FakeSupervisor:
                def __init__(self,out,domain):self.env={};self.token='test'
                def preflight(self):pass
                def start(self,*args):handlers[sig](sig,None)
                def cleanup(self):calls.append('cleanup')
            with tempfile.TemporaryDirectory() as tmp, patch.object(runner,'OUTPUT_ROOT',Path(tmp)), \
                    patch.object(runner,'write_map'),patch.object(runner,'Supervisor',FakeSupervisor), \
                    patch.object(signal,'getsignal',side_effect=lambda s:old_handlers[s]), \
                    patch.object(signal,'signal',side_effect=install):
                status=runner.signal_guard(lambda:runner.run('rpp',77))
            self.assertEqual(status,2);self.assertEqual(calls,['cleanup'])
            self.assertEqual(handlers,old_handlers)


class MetricsTests(unittest.TestCase):
    def test_complete_and_gaps_including_boundaries(self):
        streams={k:list(np.arange(0,1.001,.1)) for k in ('scan','tf','cmd','truth')}
        good=assess(streams,0,1);self.assertTrue(good['valid'])
        self.assertIsNone(good['controller_compute_time_s']);self.assertIsNone(good['recovery_count'])
        streams['cmd']=[0,.1,1]
        self.assertFalse(assess(streams,0,1)['valid'])
        streams['cmd']=[.6,.7,.8,.9,1]
        delayed=assess(streams,0,1)
        self.assertTrue(delayed['valid']);self.assertEqual(delayed['first_command_delay_s'],.6)
        self.assertEqual(delayed['action_window_s']['duration'],1)
        self.assertEqual(delayed['active_command_window_s']['start'],.6)
    def test_all_window_sensors_and_internal_command_gaps_kept(self):
        streams={k:list(np.arange(0,2.001,.1)) for k in ('scan','tf','cmd','truth')}
        for key in ('scan','tf','truth'):
            changed=copy.deepcopy(streams);changed[key]=changed[key][6:]
            self.assertFalse(assess(changed,0,2)['valid'])
        changed=copy.deepcopy(streams);changed['cmd']=[.6,.7,1.4,1.5,1.6,1.7,1.8,1.9,2.]
        self.assertFalse(assess(changed,0,2)['valid'])
        changed['cmd']=[.1,.2]
        self.assertFalse(assess(changed,0,2)['valid'])
        changed['cmd']=[]
        result=assess(changed,0,2);self.assertFalse(result['valid'])
        self.assertIsNone(result['first_command_delay_s']);self.assertIsNone(result['active_command_window_s'])
    def test_missing_reverse_time_invalid_window(self):
        self.assertFalse(assess({},0,1)['valid'])
        streams={k:[0,.2,.1,.8,1] for k in ('scan','tf','cmd','truth')}
        self.assertTrue(any('reversed' in r for r in assess(streams,0,1)['reasons']))
        self.assertFalse(assess(streams,1,0)['valid'])


if __name__=='__main__':unittest.main()
