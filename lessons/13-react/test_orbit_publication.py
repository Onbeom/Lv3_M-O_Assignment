import time, unittest
from types import SimpleNamespace as NS
from orbit_capture_ros import publication_issue

class PublicationTests(unittest.TestCase):
    def fixture(self,age):
        now=time.monotonic();scan=NS(header=NS(stamp=NS(sec=100,nanosec=0)))
        rt=NS(alive=lambda:True,node=NS(get_clock=lambda:NS(now=lambda:NS(nanoseconds=100_000_000_000))),get_extra=lambda:{k:(scan,now) for k in ('scan','odom','arm')})
        return rt,NS(config={'scene_check_mode':'operator_observed'}),NS(time=100-age)
    def test_processing_delay_is_not_reported_as_obstacle(self):
        rt,rig,s=self.fixture(.2153)
        self.assertIsNone(publication_issue(rt,rig,s))
    def test_expired_camera_has_specific_reason(self):
        rt,rig,s=self.fixture(.51)
        self.assertIn('camera snapshot age',publication_issue(rt,rig,s))
    def test_missing_scan_has_specific_reason(self):
        rt,rig,s=self.fixture(.1);rt.get_extra=lambda:{}
        self.assertEqual(publication_issue(rt,rig,s),'scan missing before publication')
if __name__=='__main__':unittest.main()
