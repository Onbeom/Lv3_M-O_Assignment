import contextlib
import io
from pathlib import Path
from types import SimpleNamespace as NS
import tempfile
import unittest
from orbit_capture_adapter import Coordinator
from orbit_capture_ros import finish_resources

class CleanupTests(unittest.TestCase):
    def test_base_send_failure_still_attempts_arm_and_retry(self):
        calls=[];fail=[True]
        def send(topic,data):
            calls.append(topic)
            if topic=='/robot_task' and fail[0]:raise OSError('transport failed')
        c=Coordinator(NS(),[0.]*4,send,None,lambda:0.,None,execute=True);c.state='running'
        c.stop('cancel');self.assertEqual(calls,['/robot_task','/arm_task']);self.assertEqual(c.state,'stopped')
        self.assertEqual(c.stop_pending,{'/robot_task'});self.assertEqual(len(c.stop_errors),1)
        fail[0]=False;c.stop('shutdown');self.assertEqual(calls[-1],'/robot_task');self.assertEqual(c.stop_pending,set())
    def test_each_cleanup_failure_and_zero_frames_forbid_success(self):
        for fault in ('none','zero','writer_raise','writer_return','ros_raise','ros_return','stop_send','completion'):
            with tempfile.TemporaryDirectory() as tmp:
                calls=[]
                def close_ros():
                    calls.append('ros')
                    if fault=='ros_raise':raise OSError('ROS failed')
                    return ['ROS failed'] if fault=='ros_return' else []
                def close_writer(stats):
                    calls.append('writer')
                    if fault=='writer_raise':raise OSError('writer failed')
                    return ['writer failed'] if fault=='writer_return' else []
                path=Path(tmp)/'missing' if fault=='completion' else Path(tmp)
                writer=NS(path=path,count=0 if fault=='zero' else 2,close=close_writer)
                coord=NS(stop=lambda reason:calls.append('stop'),stop_errors=[{'error':'failed'}] if fault=='stop_send' else [],stop_pending=set(),events=[])
                with contextlib.redirect_stdout(io.StringIO()):
                    code=finish_resources(NS(close=close_ros),writer,coord,dict(reason='lap_complete',observed_base_stop=True,saved_while_applied_motion=writer.count),0)
                self.assertEqual(calls,['stop','ros','writer'])
                self.assertEqual(code,0 if fault=='none' else 2,fault)
if __name__=='__main__':unittest.main()
