import sys,json,threading
from pathlib import Path
from types import SimpleNamespace as N
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from nav2_sim_port import Nav2SimPort
from mission_test import Halt
p=Nav2SimPort.__new__(Nav2SimPort)
p.require_ready=lambda:None;p.navigations=[];p.distance=0
p.Goal=lambda:N(pose=N(header=N(),pose=N(position=N(),orientation=N())))
p.node=N(get_clock=lambda:N(now=lambda:N(to_msg=lambda:None)))
p.goal_handle=p.result_future=None
future=N(accepted_later=False)
p.client=N(send_goal_async=lambda goal:future)
def wait(f,s):raise Halt('nav_action_response_timeout')
p.wait=wait
try:p.navigate((1.,1.,0.),10,threading.Event())
except Halt:pass
future.accepted_later=True # server accepts after local response timeout; no retained handle/callback
sent=[];p.stop_pub=N(publish=lambda msg:sent.append(msg));p.String=lambda **kw:N(**kw);p.spin=lambda:None
p.cancel_and_stop()
r1=dict(case='late_accept_after_send_timeout',server_accepted_later=future.accepted_later,goal_handle=p.goal_handle,stop_packets=len(sent),claimed_stopped=p.stopped,cancel_requested=False)
# Already accepted handle, but no result future (e.g. get_result_async raised): cancellation denial is ignored.
p.goal_handle=N(accepted=True,cancel_goal_async=lambda:N(return_code=1,goals_canceling=[]));p.result_future=None
p.wait=lambda f,s:f
p.cancel_and_stop()
r2=dict(case='cancel_denied_no_result_future',claimed_stopped=p.stopped,goal_handle_cleared=p.goal_handle is None)
print(json.dumps([r1,r2],indent=2));assert r1['claimed_stopped'] and r2['claimed_stopped']
