#!/usr/bin/env python3
"""NEW TEST producer wrapper for unchanged PiArmExec. No receiver re-timestamping.
Adds generation metadata inside the actual producer callback; all motion guards/code unchanged.
Only a separate new test launch may use it after review; never edits the original runtime.
"""
import copy,hashlib,json,math,sys
from pathlib import Path


def stamp_body(body,callback_start_ros_s,boot_id,wrapper_sha):
    if (type(body) is not dict or type(body.get('status_seq')) is not int or
        type(callback_start_ros_s) not in (int,float) or not math.isfinite(callback_start_ros_s)):
        raise ValueError('actual_producer_callback_context_required')
    d=copy.deepcopy(body)
    d['test_status_source']=dict(schema='demo_actual_producer_generation_v1',generated_ros_s=callback_start_ros_s,
      boot_id=boot_id,wrapper_sha256=wrapper_sha,source_seq=d['status_seq'],
      note='callback_START_before_computing_joint_and_gripper_age; conservative_elapsed_includes_entire_callback')
    return d


def main():
    import os
    runtime=Path(os.environ.get('DEMO_ORIGINAL_RUNTIME','')).resolve()
    expected=os.environ.get('DEMO_ORIGINAL_ARM_SHA','')
    file=runtime/'pi_arm_exec.py'
    if (not expected or not file.is_file() or hashlib.sha256(file.read_bytes()).hexdigest()!=expected):
        raise SystemExit('explicit_exact_original_PiArmExec_required')
    sys.path.insert(0,str(runtime))
    import rclpy
    from std_msgs.msg import String
    from pi_arm_exec import PiArmExec
    boot=Path('/proc/sys/kernel/random/boot_id').read_text().strip();sha=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    class StampedPublisher:
        def __init__(self,pub,owner):self.pub=pub;self.owner=owner
        def publish(self,msg):
            start=self.owner._actual_status_callback_start
            if start is None:raise RuntimeError('cannot_stamp_messages_received_or_outside_producer_callback')
            d=stamp_body(json.loads(msg.data),start,boot,sha)
            self.pub.publish(String(data=json.dumps(d,allow_nan=False)))
    class Producer(PiArmExec):
        def __init__(self):self._actual_status_callback_start=None;super().__init__()
        def create_publisher(self,msg_type,topic,*a,**kw):
            pub=super().create_publisher(msg_type,topic,*a,**kw)
            return StampedPublisher(pub,self) if topic=='/arm_status' else pub
        def pub_status(self):
            self._actual_status_callback_start=self.get_clock().now().nanoseconds/1e9
            try:return super().pub_status()
            finally:self._actual_status_callback_start=None
    rclpy.init();node=Producer()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
