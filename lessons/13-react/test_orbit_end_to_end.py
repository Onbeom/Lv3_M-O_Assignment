"""Actual Pi callback code + controller + coordinator in non-ROS perfect-sensor fixture."""
import json
import math
import unittest
from types import SimpleNamespace as NS
import test_pi_arm_r6 as arm_fixture
from test_orbit_pi_nodes import base_node
from test_orbit_capture_model import fixture,snap
from orbit_capture_adapter import Coordinator
from orbit_capture_model import wrap

class EndToEndTests(unittest.TestCase):
    def test_complete_lap_through_actual_pi_callbacks(self):
        f=arm_fixture.R6ExecutorTests();f.setUp()
        try:
            f.saved.update(_j1_front=0.,_offsets=[0.,0.,0.]);f.file.write_text(json.dumps(f.saved))
            arm=f.node();base=base_node();rig,target,b,q,controller=fixture()
            f.observe(arm,q);sent=[];recorded=[];indices={'arm':0,'base':0}
            def send(topic,d):
                sent.append((topic,d));(arm if topic=='/arm_task' else base).on_task(NS(data=json.dumps(d)))
            c=Coordinator(controller,[0.]*4,send,lambda s,d:recorded.append(s.time),lambda:arm_fixture.Node.now,lambda s:True,execute=True)
            c.start()
            for i in range(14000):
                arm_fixture.Node.now=10.+i*.1;base.orbit_scan_received=arm_fixture.Node.now;base.scan_ns=int(arm_fixture.Node.now*1e9)
                # Perfect measured plant follows last published arm target; joint observations are fresh.
                if arm.arm_pub.sent:q=tuple(arm.arm_pub.sent[-1].points[0].positions)
                f.observe(arm,q);arm.orbit_tick();base.loop()
                for name,node in [('arm',arm),('base',base)]:
                    values=node.orbit_pub.sent
                    for message in values[indices[name]:]:c.on_ack(name,json.loads(message.data),arm_fixture.Node.now)
                    indices[name]=len(values)
                state=snap(rig,target,b,q,i*.1);state.base_velocity=(base.vx,base.wz);c.update(state)
                if c.state=='stopped':break
                v,w=base.vx,base.wz;x,y,yaw=b
                if abs(w)>1e-8:b=(x+v/w*(math.sin(yaw+w*.1)-math.sin(yaw)),y-v/w*(math.cos(yaw+w*.1)-math.cos(yaw)),wrap(yaw+w*.1))
                else:b=(x+v*.1*math.cos(yaw),y+v*.1*math.sin(yaw),yaw)
            self.assertEqual(c.reason,'lap_complete',(c.reason,controller.progress,i))
            self.assertGreater(len(recorded),10);self.assertTrue(all(topic!='/cmd_vel' for topic,d in sent))
            self.assertEqual((base.vx,base.wz),(0.,0.))
        finally:f.tearDown()
if __name__=='__main__':unittest.main()
