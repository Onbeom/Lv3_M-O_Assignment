import unittest
from concurrent.futures import Future
from types import SimpleNamespace as N
import uuid
from unittest.mock import patch
from nav_goal_ledger import GoalLedger
from preview_isolation import preview_environment,check_empty_snapshot
from zero_observation import ZeroWindow
import nav2_sim_port as ros_port


class Handle:
    accepted=True
    def __init__(self,goal_id,missing_result=False):
        self.goal_id=N(uuid=list(uuid.UUID(goal_id).bytes));self.result=Future();self.cancel_result=Future()
        self.cancel_calls=0;self.missing_result=missing_result
    def get_result_async(self):
        if self.missing_result:raise RuntimeError('result request failed')
        return self.result
    def cancel_goal_async(self):self.cancel_calls+=1;return self.cancel_result


class GoalTests(unittest.TestCase):
    def setup_goal(self,missing_result=False):
        g=GoalLedger();request=Future();g.bind(request);h=Handle(g.goal_id,missing_result)
        return g,request,h

    def test_pending_cancel_follows_late_acceptance(self):
        g,f,h=self.setup_goal();g.cancel();g.unconfirmed('acceptance_timeout')
        self.assertIs(g.pending_future,f);self.assertFalse(g.stopped)
        f.set_result(h)
        self.assertEqual(h.cancel_calls,1)
        h.cancel_result.set_result(N(return_code=0,goals_canceling=[N(goal_id=h.goal_id)]))
        g.zero_confirmed=True
        self.assertFalse(g.stopped)  # Cancellation accepted != action terminal.
        h.result.set_result(N(status=5))
        self.assertTrue(g.stopped)

    def test_terminal_result_still_needs_measured_zero(self):
        g,f,h=self.setup_goal();f.set_result(h);h.result.set_result(N(status=4))
        self.assertFalse(g.stopped);g.zero_confirmed=True;self.assertTrue(g.stopped)

    def test_goal_rejection_is_tracked_but_zero_not_invented(self):
        g,f,h=self.setup_goal();h.accepted=False;f.set_result(h)
        self.assertTrue(g.terminal_known);self.assertFalse(g.stopped)
        g.zero_confirmed=True;self.assertTrue(g.stopped)

    def test_cancel_rejected_without_result_retains_unconfirmed_goal(self):
        g,f,h=self.setup_goal(missing_result=True);f.set_result(h);g.cancel()
        h.cancel_result.set_result(N(return_code=1,goals_canceling=[]));g.zero_confirmed=True
        self.assertFalse(g.stopped);self.assertIs(g.handle,h)

    def test_wrong_cancel_uuid_not_accepted(self):
        g,f,h=self.setup_goal();f.set_result(h);g.cancel()
        wrong=N(uuid=list(uuid.uuid4().bytes))
        h.cancel_result.set_result(N(return_code=0,goals_canceling=[N(goal_id=wrong)]))
        self.assertFalse(g.cancel_accepted);self.assertFalse(g.stopped)

    def test_never_cancel_foreign_handle(self):
        g,f,_=self.setup_goal();foreign=Handle(uuid.uuid4().hex);g.cancel();f.set_result(foreign)
        self.assertEqual(foreign.cancel_calls,0);self.assertFalse(g.terminal_known)

    def test_nonterminal_and_result_errors_do_not_clear(self):
        for value in (N(status=2),RuntimeError('transport')):
            g,f,h=self.setup_goal();f.set_result(h)
            if isinstance(value,Exception):h.result.set_exception(value)
            else:h.result.set_result(value)
            g.zero_confirmed=True;self.assertFalse(g.stopped);self.assertIs(g.handle,h)

    def test_late_terminal_after_cancel_rejection_can_resolve_with_zero(self):
        g,f,h=self.setup_goal();f.set_result(h);g.cancel()
        h.cancel_result.set_result(N(return_code=1,goals_canceling=[]))
        self.assertFalse(g.stopped)
        h.result.set_result(N(status=6));g.zero_confirmed=True;self.assertTrue(g.stopped)

    def test_preview_cannot_use_robot_domain_or_remote_peers(self):
        good=dict(ROS_DOMAIN_ID='78',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
        self.assertIn('name="lo"',preview_environment(good)['CYCLONEDDS_URI'])
        for extra in ({'ROS_DOMAIN_ID':'23'},{'ROS_STATIC_PEERS':'10.2.150.147'},
                      {'ROS_AUTOMATIC_DISCOVERY_RANGE':'SUBNET'}):
            with self.subTest(extra=extra),self.assertRaises(ValueError):preview_environment({**good,**extra})

    def port(self,ledger,respond=None,zero=True):
        class Clock:
            t=100.
            def monotonic(self):return self.t
        clock=Clock();p=ros_port.Nav2SimPort.__new__(ros_port.Nav2SimPort)
        p.ledger=ledger;p.stopped=False
        p.odom_t=p.command_t=None;p.String=lambda **k:N(**k)
        p.source_now=clock.monotonic
        p.packets=[];p.stop_pub=N(publish=lambda msg:p.packets.append(msg.data))
        def spin():
            clock.t+=.05;p.odom_t=p.command_t=clock.t
            for w in p.zero_windows.values():
                seq=0 if w.last_sequence is None else w.last_sequence+1
                w.add(clock.t,clock.t,seq,clock.t,zero)
            if respond:respond(clock.t)
        p.spin=spin
        return p,clock

    def test_adapter_pending_response_timeout_never_claims_stop(self):
        g,f,h=self.setup_goal();p,c=self.port(g)
        with patch.object(ros_port,'time',c),self.assertRaises(ros_port.Halt):p.cancel_and_stop()
        self.assertFalse(p.stopped);self.assertIs(g.pending_future,f)
        f.set_result(h)  # Still alive after timeout: the SAME late accepted goal gets cancel.
        self.assertEqual(h.cancel_calls,1)
        self.assertFalse(g.stopped)

    def test_adapter_late_accept_cancel_and_terminal_are_distinct(self):
        g,f,h=self.setup_goal()
        def respond(t):
            if t>100.6 and not f.done():f.set_result(h)
            if t>100.9 and not h.cancel_result.done():
                h.cancel_result.set_result(N(return_code=0,goals_canceling=[N(goal_id=h.goal_id)]))
            if t>101.2 and not h.result.done():h.result.set_result(N(status=5))
        p,c=self.port(g,respond)
        with patch.object(ros_port,'time',c):p.cancel_and_stop()
        self.assertTrue(p.stopped);self.assertEqual(h.cancel_calls,1)

    def test_adapter_terminal_without_actual_zero_is_unconfirmed(self):
        g,f,h=self.setup_goal();f.set_result(h);h.result.set_result(N(status=5))
        p,c=self.port(g,zero=False)
        with patch.object(ros_port,'time',c),self.assertRaises(ros_port.Halt):p.cancel_and_stop()
        self.assertFalse(p.stopped)

    def test_standalone_ros_adapter_rejected_before_ros_initialization(self):
        good=dict(ROS_DOMAIN_ID='78',P3_DEMO_NAV_SIM='1',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
        with self.assertRaises(ValueError):ros_port.simulation_environment(good)

    def test_zero_gap_cannot_reuse_previous_window(self):
        w=ZeroWindow(9.,9.)
        w.add(10.,10.,1,10.,True);w.add(11.,11.,2,11.,True)
        self.assertFalse(w.ready(11.,11.))
        for i in range(1,4):w.add(11+i*.1,11+i*.1,2+i,11+i*.1,True)
        self.assertTrue(w.ready(11.3,11.3))

    def test_source_gap_replay_or_stale_even_if_receive_is_fresh(self):
        for receive,source,seq,source_now in ((10.1,11.,2,11.),(10.1,10.,2,10.1),(10.1,10.1,1,10.1),
                                               (10.1,9.9,2,10.1),(10.1,10.05,2,10.5)):
            w=ZeroWindow(9.,9.);w.add(10.,10.,1,10.,True)
            w.add(receive,source,seq,source_now,True)
            with self.subTest(case=(receive,source,seq,source_now)):self.assertFalse(w.ready(receive,source_now))

    def test_nonzero_and_invalid_sample_discard_zero_window(self):
        for iszero,stamp in ((False,10.4),(True,float('nan'))):
            w=ZeroWindow(9.,9.)
            for i in range(4):w.add(10+i*.1,10+i*.1,i,10+i*.1,True)
            self.assertTrue(w.ready(10.3,10.3))
            w.add(10.4,stamp,4,10.4,iszero)
            self.assertFalse(w.ready(10.4,10.4))

    def test_preterminal_queued_samples_do_not_make_new_window(self):
        w=ZeroWindow(10.,20.)
        for i in range(5):w.add(10.1+i*.05,19.9, i,20.1+i*.05,True)
        self.assertFalse(w.ready(10.4,20.4))

    def test_probe_excludes_one_instance_not_all_names(self):
        own=('unique_probe','/demo_preview_check')
        check_empty_snapshot([own],own)
        for entries in ([own,own],[own,('unique_probe','/other')],[],[('foreign','/')],
                        [own,('new_node','/')]):
            with self.subTest(entries=entries),self.assertRaises(ValueError):check_empty_snapshot(entries,own)

    def test_malformed_zero_sample_or_clock_fails_closed(self):
        for value in (None,'bad',float('inf'),float('nan'),True):
            w=ZeroWindow(9.,9.)
            for i in range(4):w.add(10+i*.1,10+i*.1,i,10+i*.1,True)
            w.add(10.4,value,4,10.4,True)
            self.assertFalse(w.ready(10.4,10.4))
            self.assertFalse(w.ready(value,10.4))


if __name__=='__main__':unittest.main()
