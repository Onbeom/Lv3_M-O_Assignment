"""Device-free regressions for R1-R3. Real Launcher/GuardedIO and Pi method bodies.
Pi class is AST-loaded without __init__/ROS scheduling; middleware and hardware remain untested.
"""
import ast
from collections import deque
import json
import math
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

import pc_all as p
from vla_core import RobotIO
from pick_r6_guard import validate_arm,arrived


def launcher(**kw):
    opts=dict(execute=True,mock='unit',log_dir=tempfile.mkdtemp(prefix='p3_safety_'),
              max_vx=.08,max_wz=.20,pi_abort_wait=.1,confirm_timeout=.3,confirm='always',
              no_robot=False,no_explain=True,stt_device='cpu',stt_model='small',
              stt_compute_type='int8',bridge_arg=[])
    opts.update(kw)
    l=p.Launcher(NS(**opts));l.io=p.FakeIO(l,.02)
    l.make_executor=lambda j, owner:NS(io=p.GuardedIO(l.io,j,l))
    return l


class Safety(unittest.TestCase):
    def tearDown(self):
        for l in getattr(self,'launchers',[]):
            if l.job and l.job.thread:l.job.thread.join(1)
            if l.io.worker:l.io.worker.join(1)
            l.log_f.close()

    def make(self,**kw):
        l=launcher(**kw)
        self.launchers=getattr(self,'launchers',[])+[l]
        return l

    def test_legacy_pi_blocks_first_motion(self):
        l=self.make();l.io.send_json=lambda pub,d:None
        with patch.object(p.vla_agent,'agent_loop') as loop:
            l.gen=1;l.start_job('first',1);l.job.thread.join(.5)
            self.assertEqual(l.job.result,'pi_not_idle');loop.assert_not_called()
            self.assertFalse(l.pi_ready);self.assertIsNotNone(l.pi_pending)

    def test_first_probe_before_any_motion(self):
        l=self.make()
        def loop(ex,*a,**kw):ex.io.twist(.03,0);return 'done'
        with patch.object(p.vla_agent,'agent_loop',side_effect=loop):
            l.gen=1;l.start_job('first',1);l.job.thread.join(.5)
        self.assertEqual(l.job.result,'done')
        self.assertEqual(l.io.sent[0]['d']['action'],'idle_query')
        self.assertTrue(l.pi_ready)
        self.assertTrue(any(x['d'].get('vx') for x in l.io.sent))

    def test_pending_survives_third_job_and_timeout(self):
        l=self.make(pi_abort_wait=.05);l.pi_ready=True;l.io.pi_s=.5;l.io.cleanup_s=.35
        a=p.Job(1,'A');l.job=a
        old_io=p.GuardedIO(l.io,a,l)
        old_io.send_json(l.io.pick_task,{'action':'move'})
        command=l.pi_pending['command_id']
        def loop(ex,*a,**kw):ex.io.twist(.03,0);return 'done'
        with patch.object(p.vla_agent,'agent_loop',side_effect=loop):
            l.gen=1;l.start_job('B',1);b=l.job
            l.gen=2;l.start_job('C',2);c=l.job
            b.thread.join(.3);c.thread.join(.3)
            self.assertTrue(c.wait_pi);self.assertEqual(c.result,'pi_not_idle')
            self.assertEqual(l.pi_pending['command_id'],command)
            self.assertFalse(any(x['d'].get('vx') for x in l.io.sent))
            # The cancelled B timeout must not release the global pending either.
            l.gen=3;l.start_job('D',3);d=l.job;d.thread.join(.2)
            self.assertTrue(d.wait_pi);self.assertEqual(d.result,'pi_not_idle')
            self.assertIsNotNone(l.pi_pending)

    def test_stale_or_mismatched_ack_cannot_release(self):
        l=self.make();l.pi_ready=True;j=p.Job(1,'test')
        l.pi_pending={'command_id':'new','cancel_id':'latest','seq0':0}
        l.io._status('idle',0,idle_protocol=1,command_id='old',cancel_id='latest')
        l.io._status('idle',0,idle_protocol=1,command_id='new',cancel_id='old-cancel')
        self.assertFalse(l.wait_pi_idle(j,.03));self.assertIsNotNone(l.pi_pending)
        l.io._status('idle',0,idle_protocol=1,command_id='new',cancel_id='latest')
        self.assertTrue(l.wait_pi_idle(j,.03));self.assertIsNone(l.pi_pending)

    def test_normal_terminal_waits_for_cleanup_and_latest_state_does_not_hide_it(self):
        l=self.make(pi_abort_wait=.5);l.pi_ready=True;l.io.cleanup_s=.10
        j=p.Job(1,'skill');io=p.GuardedIO(l.io,j,l)
        seq=l.io.latest['pick_seq'];io.send_json(l.io.pick_task,{'action':'move'})
        start=time.monotonic();d=io.pick_result(seq,('moved',),.5)
        self.assertEqual(d['state'],'moved');self.assertGreaterEqual(time.monotonic()-start,.10)
        self.assertIsNone(l.pi_pending)
        self.assertEqual(l.io.sent[-1]['pub'],'pi_base')

    def test_cancelled_jobs_cannot_send_late_stop(self):
        l=self.make();l.pi_ready=True;j=p.Job(1,'old');io=p.GuardedIO(l.io,j,l);j.cancelled=True
        io.stop_base();io.send_json(l.io.pick_task,{'action':'stop'})
        self.assertEqual(l.io.sent,[])
        l.emergency_stop('unit')
        self.assertTrue(any(x['d'].get('action')=='stop' for x in l.io.sent))

    def test_r3_queue_playback_failure_and_no_pending_positive(self):
        l=self.make();l.gen=1
        class Bridge:
            def say(self,text,listen,pre=None):
                if pre:pre('q')
                return 'q'
        l.bridge=Bridge()
        l.ask_confirm('pick',1)
        with patch.object(l,'start_job') as start:
            l.handle_utterance({'text':'네'},1);start.assert_not_called()
            l.on_msg({'type':'said','id':'q','completed':True,'failed':True})
            self.assertIsNone(l.pending)
            l.handle_utterance({'text':'네'},1);start.assert_not_called()
            l.ask_confirm('pick',1)
            l.on_msg({'type':'said','id':'q','completed':False})
            l.handle_utterance({'text':'네'},1);start.assert_not_called()

    def test_r3_receipt_time_and_atomic_consumption(self):
        l=self.make();l.gen=1;l.pi_ready=True
        stamp=time.monotonic();q={'text':'pick','t':stamp,'created':stamp,'say_id':'q'};l.pending=q
        with patch.object(p.vla_agent,'agent_loop',return_value='done'):
            l.handle_utterance({'text':'네','_received_at':stamp-.01},1)
            self.assertEqual(l.summary['jobs'],[])
            self.assertFalse(l.start_job('pick',1,consume=q,response_t=stamp-.01))
            l.handle_utterance({'text':'네','_received_at':stamp+.001},1)
            l.job.thread.join(.3)
            self.assertEqual(len(l.summary['jobs']),1)
            self.assertFalse(l.start_job('pick',1,consume=q,response_t=stamp+.001))

    def test_robotio_history_terminal_followed_by_record_end(self):
        io=RobotIO.__new__(RobotIO);io.lock=threading.Lock();io.pick_events=deque(maxlen=2048)
        io.latest={'pick_seq':0};io.pick_log=[]
        for state in ['aborted','record_end','idle']:
            io._pick(NS(data=json.dumps(dict(state=state,command_id='A',cancel_id='C',idle_protocol=1))))
        self.assertEqual(io.pick_result(0,('aborted',),.02,command_id='A')['state'],'aborted')
        self.assertIsNone(io.pick_result(0,('idle',),.02,command_id='B'))
        self.assertEqual(io.pick_result(0,('idle',),.02,cancel_id='C')['state'],'idle')


def pi_class():
    tree=ast.parse((Path(__file__).with_name('pi_pick_ik.py')).read_text())
    classes=[n for n in tree.body if isinstance(n,ast.ClassDef) and n.name in ('Abort','WorkerPublisher','PickIK')]
    cls=next(n for n in classes if n.name=='PickIK')
    namespace={'Node':object,'threading':threading,'json':json,'String':lambda **kw:NS(**kw),'math':math,'uuid':__import__('uuid'),'time':time,'validate_arm':validate_arm,'arrived':arrived}
    exec(compile(ast.Module(body=classes,type_ignores=[]),'pi_methods','exec'),namespace)
    namespace['PickIK']._worker_publisher_class=namespace['WorkerPublisher']
    return namespace['PickIK']


def pi_fixture():
    cls=pi_class();x=cls.__new__(cls)
    x.task_lock=threading.Lock();x.worker_active=False;x.cancel_waiters=[]
    x.abort=threading.Event();x.command_id=None;x.worker=None;x.output_lock=threading.RLock()
    x.events=[];x.outputs=[]
    x.require_r6=lambda:dict(status_seq=1) # Protocol-only fixture; real guard has separate failure tests.
    x.arm={'status_seq':1};x.expected_arm_task=None
    x.status=lambda state,**kw:x.events.append(dict(state=state,**kw))
    x.drive_pub=x._worker_publisher_class(x,NS(publish=lambda msg:x.outputs.append(json.loads(msg.data))))
    x.arm_pub=x._worker_publisher_class(x,NS(publish=lambda msg:x.outputs.append(json.loads(msg.data))))
    x.episode_end=lambda success:None
    x.get_logger=lambda:NS(error=lambda msg:None)
    return x


def task(x,**d):x.on_task(NS(data=json.dumps(d)))


class PiProtocol(unittest.TestCase):
    def test_idle_only_after_cleanup_and_acceptance(self):
        x=pi_fixture();cleanup=threading.Event();entered=threading.Event()
        x.run=lambda d:x.events.append(dict(state='aborted',command_id=d['command_id']))
        def end(_):entered.set();cleanup.wait(1)
        x.episode_end=end
        task(x,action='move',command_id='A');entered.wait(.3)
        # Finalizer holds task_lock while cleaning; a new request cannot be accepted.
        t=threading.Thread(target=task,args=(x,),kwargs=dict(action='stop',cancel_id='C',target_command_id='A'))
        t.start();time.sleep(.02)
        self.assertFalse(any(e['state']=='idle' for e in x.events));self.assertTrue(x.worker_active)
        cleanup.set();x.worker.join(.3);t.join(.3)
        self.assertTrue(any(e.get('cancel_id')=='C' and e['state']=='idle' for e in x.events))
        self.assertFalse(x.worker_active);self.assertEqual(x.outputs[-1]['action'],'stop')
        x.run=lambda d:None;task(x,action='move',command_id='B');x.worker.join(.3)
        self.assertEqual(x.command_id,'B')

    def test_active_cancel_mismatch_and_busy_identity(self):
        x=pi_fixture();release=threading.Event();x.run=lambda d:release.wait(1)
        task(x,action='move',command_id='A')
        task(x,action='move',command_id='B')
        self.assertTrue(any(e.get('command_id')=='B' and e.get('active_command_id')=='A' for e in x.events))
        task(x,action='stop',cancel_id='bad',target_command_id='X')
        task(x,action='stop',cancel_id='C1',target_command_id='A')
        task(x,action='stop',cancel_id='C2',target_command_id='A')
        release.set();x.worker.join(.3)
        self.assertFalse(any(e['state']=='idle' and e.get('cancel_id')=='bad' for e in x.events))
        for cid in ['C1','C2']:self.assertTrue(any(e.get('cancel_id')==cid and e['state']=='idle' for e in x.events))

    def test_stop_before_worker_starts_blocks_home(self):
        x=pi_fixture();entered=threading.Event();release=threading.Event()
        def run(d):entered.set();release.wait(.5);x.arm_task(action='home')
        x.run=run
        task(x,action='move',command_id='A');entered.wait(.2)
        task(x,action='stop',cancel_id='C',target_command_id='A')
        cut=len(x.outputs);release.set();x.worker.join(.3)
        self.assertFalse(any(d.get('action')=='home' for d in x.outputs[cut:]))
        self.assertTrue(any(e.get('cancel_id')=='C' and e['state']=='idle' for e in x.events))

    def test_abort_check_publish_race_is_serialized(self):
        x=pi_fixture();checked=threading.Event();release=threading.Event()
        def run(d):x.check();checked.set();release.wait(.5);x.drive_pub.publish(NS(data=json.dumps({'action':'forward'})))
        x.run=run
        task(x,action='move',command_id='A');checked.wait(.2)
        task(x,action='stop',cancel_id='C',target_command_id='A');cut=len(x.outputs)
        release.set();x.worker.join(.3)
        self.assertFalse(any(d.get('action')=='forward' for d in x.outputs[cut:]))

    def test_cleanup_exception_never_acknowledges_idle(self):
        x=pi_fixture();x.worker_active=True;x.run=lambda d:None
        def fail(_):raise OSError('cleanup failed')
        x.episode_end=fail
        with self.assertRaises(OSError):x._run_task({'command_id':'A'})
        self.assertTrue(x.worker_active);self.assertFalse(any(e['state']=='idle' for e in x.events))

    def test_idle_query_does_not_move_and_idle_stop_ack(self):
        x=pi_fixture();task(x,action='idle_query',probe_id='P')
        self.assertEqual(x.outputs,[]);self.assertEqual(x.events[-1]['probe_id'],'P')
        task(x,action='stop',cancel_id='C',target_command_id='done')
        self.assertEqual(x.outputs[-1]['action'],'stop')
        self.assertEqual(x.events[-1]['command_id'],'done')
        self.assertEqual(x.events[-1]['cancel_id'],'C')


class MotionLimits(unittest.TestCase):
    def test_pick_parameters_are_capped_and_invalid_rejected(self):
        x=pi_fixture();x.get_parameter=lambda key:NS(value=3.0)
        self.assertEqual(x.motion_parameter('ang_speed'),.20)
        self.assertEqual(x.motion_parameter('search_wz'),.20)
        self.assertEqual(x.motion_parameter('servo_speed'),.08)
        for value in [0,-1,float('nan'),float('inf')]:
            x.get_parameter=lambda key:NS(value=value)
            with self.assertRaises(ValueError):x.motion_parameter('ang_speed')

    def test_turn_wait_uses_same_default_speed_and_is_interruptible(self):
        import vla_agent
        ex=vla_agent.Executor.__new__(vla_agent.Executor);ex.execute=True
        sent=[]
        ex.io=NS(base='base',motion_latency=[],mark_motion=lambda *a:None,
                 send_json=lambda pub,d:sent.append(d))
        seconds=[];stop=NS(wait=lambda t:seconds.append(t) or True)
        self.assertEqual(ex.run('turn','',90,stop),'interrupted')
        self.assertAlmostEqual(seconds[0],math.pi/2/.20+1)
        self.assertEqual(sent[0]['then'],'stop')


if __name__=='__main__':unittest.main()
