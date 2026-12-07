import sys,json
from pathlib import Path
from types import ModuleType
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import preview_isolation as M
class Clock:
 t=0.
 def monotonic(self):return self.t
c=Clock()
class Context:
 def ok(self):return True
 def shutdown(self):pass
class Node:
 def get_name(self):return 'demo_preview_empty_domain_probe'
 def get_node_names(self):return [self.get_name(),self.get_name()] # own + existing same-named node
 def destroy_node(self):pass
class Executor:
 def __init__(self,**kw):pass
 def add_node(self,n):pass
 def spin_once(self,timeout_sec):c.t+=timeout_sec
 def shutdown(self):pass
ros=ModuleType('rclpy');ros.init=lambda **kw:None;ros.create_node=lambda *a,**kw:Node()
ctx=ModuleType('rclpy.context');ctx.Context=Context
ex=ModuleType('rclpy.executors');ex.SingleThreadedExecutor=Executor
with patch.dict(sys.modules,{'rclpy':ros,'rclpy.context':ctx,'rclpy.executors':ex}),patch.object(M,'time',c):
 safe=M.empty_preview_graph(dict(ROS_DOMAIN_ID='78',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST'))
print(json.dumps(dict(existing_same_named_node=True,guard_accepted=True,domain=safe['ROS_DOMAIN_ID']),indent=2))
