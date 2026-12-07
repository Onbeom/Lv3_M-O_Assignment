import copy
import threading
import unittest

from mission_test import FakePort, Mission, approach_goal, validate_plan
from nav2_sim_port import simulation_environment

ZONES = {'entrance': [1., 1., 0.], 'far_side': [4., 2., 0.]}
PLAN = dict(target='pack', zones=['entrance', 'far_side'], pick=True, reason='초코에몽을 찾아 집기 시도')


class MissionTests(unittest.TestCase):
    def run_case(self, port=None, plan=None, stop=None):
        port = port or FakePort()
        report = Mission(port, stop=stop).run('초코에몽을 찾아 이동해서 집어', plan or copy.deepcopy(PLAN), ZONES)
        self.assertTrue(port.stopped)
        self.assertFalse(report['physical_demonstration'])
        return port, report

    def test_long_navigation_and_missed_pick_is_reported(self):
        port, report = self.run_case()
        self.assertEqual(report['status'], 'missed')
        self.assertEqual(len(port.navigations), 3)
        self.assertGreater(port.navigations[1][0], 3.)
        self.assertEqual(len(port.picks), 1)

    def test_no_object_no_pick(self):
        port, report = self.run_case(FakePort(found_after=100))
        self.assertEqual(report['status'], 'target_not_found')
        self.assertEqual(port.picks, [])

    def test_aborted_nav_no_pick(self):
        port, report = self.run_case(FakePort(nav_result='aborted'))
        self.assertEqual(report['status'], 'navigation_aborted')
        self.assertEqual(len(port.navigations), 1)
        self.assertEqual(port.picks, [])

    def test_cancel_before_nav(self):
        stop = threading.Event(); stop.set()
        port, report = self.run_case(stop=stop)
        self.assertEqual(report['status'], 'cancelled')
        self.assertEqual(port.navigations, [])

    def test_cancel_during_nav_does_not_grasp(self):
        class P(FakePort):
            def navigate(self, pose, timeout, stop):
                stop.set(); return {'status': 'succeeded'}
        port, report = self.run_case(P())
        self.assertEqual(report['status'], 'cancelled')
        self.assertEqual(port.picks, [])

    def test_stale_target_not_used(self):
        class P(FakePort):
            def detect(self, label):
                d = super().detect(label)
                if d: d['stamp'] -= 1
                return d
        port, report = self.run_case(P())
        self.assertEqual(report['status'], 'unusable_or_stale_target')
        self.assertEqual(port.picks, [])

    def test_target_moves_during_long_nav_rejected(self):
        class P(FakePort):
            def detect(self, label):
                d = super().detect(label)
                if d and self.detections >= 3: d['point'][0] += .2
                return d
        port, report = self.run_case(P())
        self.assertEqual(report['status'], 'target_moved_or_wrong_instance')
        self.assertEqual(port.picks, [])

    def test_pick_ack_must_match(self):
        class P(FakePort):
            def pick(self, observation, command_id, stop):
                return dict(command_id='old_command', state='picked')
        _, report = self.run_case(P())
        self.assertEqual(report['status'], 'pick_ack_mismatch')

    def test_no_navigation_after_pick_even_if_success(self):
        port, report = self.run_case(FakePort(pick_result='picked'))
        self.assertEqual(report['status'], 'picked')
        self.assertEqual(len(port.navigations), 3)
        self.assertEqual(len(port.picks), 1)

    def test_localization_failure_no_motion(self):
        class P(FakePort):
            def localize(self): raise ValueError('localization_missing')
        port, report = self.run_case(P())
        self.assertEqual(report['status'], 'localization_missing')
        self.assertEqual(port.navigations, [])

    def test_fake_llm_coordinates_and_unknown_zones_rejected(self):
        for change in ({'velocity': .2}, {'zones': ['invented']}, {'zones': ['entrance', 'entrance']},
                       {'target': 'anything'}, {'pick': 1}):
            plan = {**PLAN, **change}
            with self.subTest(change=change), self.assertRaises(ValueError): validate_plan(plan, ZONES)

    def test_approach_is_nav_goal_not_open_loop_drive(self):
        self.assertEqual(approach_goal([0, 0, 0], [5., 0., .06]), (4.6, 0., 0.))

    def test_simulated_ack_cannot_claim_physical_success(self):
        _, report = self.run_case(FakePort(pick_result='picked'))
        self.assertEqual(report['environment'], 'pure_simulation')
        self.assertFalse(report['physical_demonstration'])

    def test_stop_failure_is_explicit(self):
        class P(FakePort):
            def cancel_and_stop(self):
                self.stopped = True
                raise RuntimeError('no_stop_ack')
        _, report = self.run_case(P())
        self.assertEqual(report['status'], 'stop_unconfirmed')

    def test_real_robot_domain_and_remote_peers_rejected_before_ros(self):
        good = dict(ROS_DOMAIN_ID='78', P3_DEMO_NAV_SIM='1', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                    P3_DEMO_SUPERVISED='1',P3_NAV_COMPARE_RUN='unit_test_only')
        simulation_environment(good)
        for change in ({'ROS_DOMAIN_ID':'23'}, {'ROS_STATIC_PEERS':'10.2.150.147'},
                       {'ROS_AUTOMATIC_DISCOVERY_RANGE':'SUBNET'}, {'P3_DEMO_NAV_SIM':''}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                simulation_environment({**good, **change})


if __name__ == '__main__':
    unittest.main()
