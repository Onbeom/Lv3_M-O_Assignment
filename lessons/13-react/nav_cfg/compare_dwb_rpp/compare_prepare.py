"""ROS-free preparation order with one shared deadline and diagnostic context."""
import time


def prepare(amcl_active,initialize,stable,active,action_ready,spin,diagnostics,
            seconds=30.,clock=time.monotonic):
    start=clock();deadline=start+seconds
    def wait(predicate,phase,target):
        diagnostics.update(phase=phase,target=target)
        while clock()<deadline:
            diagnostics['elapsed_s']=clock()-start
            if predicate():return
            spin()
        diagnostics['elapsed_s']=clock()-start
        raise TimeoutError(f'prepare timeout: {diagnostics}')
    wait(amcl_active,'localization','amcl/get_state')
    wait(initialize,'initialpose','amcl initialpose subscriber')
    wait(stable,'localization stability','scan/TF/initial position')
    for name in ('controller_server','planner_server','bt_navigator'):
        wait(lambda n=name:active(n),'navigation lifecycle',name+'/get_state')
    wait(action_ready,'navigation action','navigate_to_pose')
    diagnostics.update(phase='ready',target=None,elapsed_s=clock()-start)


class LifecyclePoll:
    """One outstanding request per lifecycle service, even when responses are slow."""
    def __init__(self,services,request_factory,diagnostics):
        self.services=services;self.request_factory=request_factory
        self.diagnostics=diagnostics;self.pending={}

    def active(self,name):
        service=self.services[name]
        if not service.service_is_ready():return False
        f=self.pending.get(name)
        if f is None:
            self.pending[name]=service.call_async(self.request_factory());return False
        if not f.done():return False
        response=f.result();self.pending.pop(name)
        self.diagnostics['last_lifecycle_state'][name]=response.current_state.id
        return response.current_state.id==3
