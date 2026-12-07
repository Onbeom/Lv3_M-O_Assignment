import unittest
from mission_mock_io import MockIO

class IntegrationFixtureTests(unittest.TestCase):
    def test_three_classes_with_timed_sensor_and_executor_mapping(self):
        io=MockIO()
        for label in ('can','pet','pack'):result=io.collect_fixture(label)
        self.assertEqual(result['kind'],'mission_complete');self.assertFalse(io.stopped)
        self.assertEqual(io.mission.done,{'can','pet','pack'})
        self.assertGreater(io.now,12.)
        self.assertTrue(any(e['event']=='segment_request' for e in io.events))
    def test_new_obstacle_stops_before_first_displacement(self):
        io=MockIO();result=io.collect_fixture('can',invalidate_before_segment=True)
        self.assertEqual(result['kind'],'stop');self.assertTrue(io.mission.held)
        self.assertEqual(len(io.ledger.locked['actual_trace']),1) # stationary pick sensor observations only
        self.assertTrue(all(abs(p[0]-1.2)<1e-6 for p in io.ledger.locked['actual_trace']))
    def test_expired_evidence_prevents_pick(self):
        io=MockIO();io.now=31.;io.mission.deadline=100.
        # A fresh current localization sample does not refresh old camera evidence.
        io.ledger.record_traversed_pose([1.2,0],'fixture',True,stamp=31.)
        result=io.collect_fixture('can');self.assertEqual(result['kind'],'stop');self.assertFalse(io.mission.held)

if __name__=='__main__':unittest.main()
