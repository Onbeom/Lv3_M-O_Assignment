"""Test preview must never bind the physical ROS graph. Pure guard runs before ROS imports."""
import os
import time
import uuid

LOOPBACK='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces><AllowMulticast>true</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>120</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'


def preview_environment(env):
    if (env.get('ROS_DOMAIN_ID') not in ('77','78')
            or env.get('ROS_AUTOMATIC_DISCOVERY_RANGE')!='LOCALHOST' or env.get('ROS_STATIC_PEERS','')):
        raise ValueError('Preview requires domain77/78, LOCALHOST and no remote peers before launch')
    result=dict(env)
    for key in list(result):
        if key.startswith(('CYCLONEDDS_','FASTRTPS_','FASTDDS_')) or key in (
                'ROS_DISCOVERY_SERVER','ROS_SUPER_CLIENT','ROS_LOCALHOST_ONLY'):result.pop(key)
    result.update(RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',CYCLONEDDS_URI=LOOPBACK)
    return result


def check_empty_snapshot(entries,own):
    # Exclude exactly ONE own (name, namespace), never every node sharing the name.
    if len(entries)!=1 or tuple(entries[0])!=tuple(own):
        raise ValueError('Preview domain occupied or own probe ambiguous: '+repr(entries))


def empty_preview_graph(env):
    """Temporary graph reader on loopback; zero actuator publishers. Never kills another node."""
    safe=preview_environment(env)
    old=dict(os.environ)
    node=context=executor=None
    try:
        os.environ.clear();os.environ.update(safe)
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        context=Context();rclpy.init(context=context)
        node=rclpy.create_node('demo_preview_probe_'+uuid.uuid4().hex,namespace='/demo_preview_check',context=context)
        executor=SingleThreadedExecutor(context=context);executor.add_node(node)
        until=time.monotonic()+1.5
        own=(node.get_name(),node.get_namespace())
        while time.monotonic()<until:
            executor.spin_once(timeout_sec=.05)
            check_empty_snapshot(node.get_node_names_and_namespaces(),own)
        check_empty_snapshot(node.get_node_names_and_namespaces(),own)
    finally:
        if executor is not None:executor.shutdown()
        if node is not None:node.destroy_node()
        if context is not None and context.ok():context.shutdown()
        os.environ.clear();os.environ.update(old)
    return safe
