import json
from pathlib import Path
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch
import numpy as np
from PIL import Image
from capture_products import Writer,decode,pair,run_capture,RosRuntime


def message(data,encoding='rgb8',t=10.,big=False):
    array=np.asarray(data)
    return NS(header=NS(stamp=NS(sec=int(t),nanosec=round((t-int(t))*1e9)),frame_id='camera'),
              data=array.tobytes(),height=array.shape[0],width=array.shape[1],
              step=array.strides[0],encoding=encoding,is_bigendian=big)


class CaptureTests(unittest.TestCase):
    def setUp(self):
        self.color=message(np.zeros((2,2,3),np.uint8))
        self.depth=message(np.ones((2,2),np.uint16)*500,'16UC1',10.01)
        self.info=NS(header=self.color.header,k=[1,0,1,0,1,1,0,0,1])
        self.joint=NS(header=self.color.header,name=['joint1'],position=[.1])

    def test_sync_and_missing_inputs_are_explicit(self):
        sample,why=pair(self.color,[self.depth],[self.info],[self.joint],.035)
        self.assertIsNone(why);self.assertAlmostEqual(sample[2]['depth_delta_s'],.01)
        self.assertEqual(sample[2]['joints_status'],'matched')
        for depths,infos,reason in [([],[self.info],'depth_sync_missing'),([self.depth],[],'camera_info_sync_missing')]:
            sample,why=pair(self.color,depths,infos,[],.035);self.assertIsNone(sample);self.assertEqual(why,reason)
        sample,_=pair(self.color,[self.depth],[self.info],[],.035)
        self.assertIsNone(sample[2]['joints']);self.assertEqual(sample[2]['joints_status'],'missing_or_outside_0.1s')
        self.depth.header.stamp.sec+=1
        self.assertIsNone(pair(self.color,[self.depth],[self.info],[],.035)[0])

    def test_padded_bgr_and_big_endian_depth(self):
        self.color.encoding='bgr8';self.color.step=8
        self.color.data=bytes([1,2,3,4,5,6,99,99]*2)
        self.assertEqual(decode(self.color)[0].tolist(),[[3,2,1],[6,5,4]])
        depth=message(np.array([[256,500],[0,65535]],dtype='>u2'),'16UC1',big=True)
        self.assertEqual(decode(depth).tolist(),[[256,500],[0,65535]])

    def test_writer_units_native_depth_and_split_group(self):
        with tempfile.TemporaryDirectory() as root:
            writer=Writer(root,'pet','lying',min_free_mb=0)
            depth=message(np.array([[.5,float('nan')],[66.,0]],np.float32),'32FC1')
            writer.save(self.color,depth,{'tf_status':'missing_or_extrapolated','joints':None})
            writer.close({'tf_missing':1})
            saved=np.asarray(Image.open(writer.path/'000000_depth.png'))
            self.assertEqual(saved.tolist(),[[500,0],[0,0]])
            self.assertTrue((writer.path/'000000_depth_native_m.npy').exists())
            row=json.loads((writer.path/'frames.jsonl').read_text())
            self.assertEqual(row['depth_overflow_pixels'],1)
            self.assertEqual(row['tf_status'],'missing_or_extrapolated')
            other=Writer(root,'pet','lying',min_free_mb=0);other.close({})
            self.assertNotEqual(writer.path,other.path)
            self.assertEqual(writer.meta['split_group'],writer.meta['run_id'])

    def test_disk_and_encoding_failure_are_not_success(self):
        with tempfile.TemporaryDirectory() as root:
            with patch('capture_products.shutil.disk_usage',return_value=NS(free=0)):
                with self.assertRaises(OSError):Writer(root,'can','standing')
            writer=Writer(root,'can','standing',min_free_mb=0)
            self.depth.encoding='wrong'
            with self.assertRaises(ValueError):writer.save(self.color,self.depth,{})
            writer.close({'save_failures':1})
            self.assertEqual(writer.count,0);self.assertEqual((writer.path/'frames.jsonl').read_text(),'')


class MainFailures(unittest.TestCase):
    setUp=CaptureTests.setUp
    def capture(self, runtime, writer_type=Writer):
        root=tempfile.TemporaryDirectory();self.addCleanup(root.cleanup)
        args=NS(out=Path(root.name),product='can',pose='standing',seconds=.005,hz=2,sync_ms=35)
        factory=lambda *a:writer_type(*a,min_free_mb=0)
        code=run_capture(args,runtime_factory=lambda:runtime,writer_factory=factory,sleep=lambda s:None)
        summaries=list(Path(root.name).rglob('summary.json'))
        return code,json.loads(summaries[0].read_text()) if summaries else None

    def runtime(self, **kw):
        sample={'color':[self.color],'depth':[self.depth],'info':[self.info],'joints':[self.joint]}
        values=dict(start=lambda:None,alive=lambda:True,snapshot=lambda:sample,
                    transform=lambda c:{'tf_status':'matched'},counters=lambda:{},close=lambda:[])
        values.update(kw);return NS(**values)

    def test_main_save_failure_nonzero_and_summary(self):
        class BadWriter(Writer):
            def save(self,*a):raise OSError('write failed')
        code,summary=self.capture(self.runtime(),BadWriter)
        self.assertEqual(code,2);self.assertEqual(summary['save_failures'],1)

    def test_main_zero_frames_nonzero(self):
        rt=self.runtime(snapshot=lambda:{k:[] for k in ['color','depth','info','joints']})
        code,summary=self.capture(rt);self.assertEqual(code,2);self.assertEqual(summary['saved'],0)

    def test_main_spin_error_is_failure(self):
        code,summary=self.capture(self.runtime(alive=lambda:False,counters=lambda:{'spin_error':'failed'}))
        self.assertEqual(code,2);self.assertTrue(summary['spin_failed'])

    def test_main_partial_startup_and_cleanup_exceptions_keep_summary(self):
        calls=[]
        def start():raise RuntimeError('init failed after resource acquired')
        code,summary=self.capture(self.runtime(start=start,close=lambda:calls.append('closed') or ['cleanup failed']))
        self.assertEqual(code,2);self.assertEqual(calls,['closed'])
        self.assertIn('init failed',summary['initialization_error']);self.assertEqual(summary['cleanup_errors'],['cleanup failed'])

    def test_runtime_attempts_every_cleanup_even_if_one_raises(self):
        rt=RosRuntime();called=[]
        def bad(**kw):called.append('executor');raise RuntimeError('shutdown failed')
        rt.executor=NS(shutdown=bad)
        rt.thread=NS(join=lambda t:called.append('thread'),is_alive=lambda:False)
        rt.node=NS(destroy_node=lambda:called.append('node'))
        rt.started=True;rt.rclpy=NS(try_shutdown=lambda:called.append('rclpy'))
        errors=rt.close();self.assertEqual(called,['executor','thread','node','rclpy']);self.assertTrue(errors)


if __name__=='__main__':unittest.main()
