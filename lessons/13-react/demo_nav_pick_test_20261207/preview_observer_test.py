"""Read-only executable check of the isolated preview launch graph. No goal/velocity publishers."""
import argparse
import json
import os
from pathlib import Path
import time
from preview_isolation import preview_environment


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--out',type=Path,required=True);a=ap.parse_args()
    preview_environment(os.environ)
    import rclpy
    rclpy.init();node=rclpy.create_node('demo_isolated_preview_observer')
    deadline=time.monotonic()+20.;result={}
    try:
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.1)
            result={topic:len(node.get_publishers_info_by_topic(topic))
                    for topic in ('/nav_cmd_vel','/cmd_vel','/robot_task')}
            if result['/cmd_vel'] or result['/robot_task']:
                raise RuntimeError('unexpected actuator publication endpoint in preview graph')
            if result['/nav_cmd_vel']:
                result['nav_output_subscribers']=len(node.get_subscriptions_info_by_topic('/nav_cmd_vel'))
                if result['nav_output_subscribers']:
                    raise RuntimeError('unexpected consumer of preview navigation output')
                result.update(simulation_only=True,domain=os.environ['ROS_DOMAIN_ID'],
                              nodes=node.get_node_names(),passed=True)
                a.out.write_text(json.dumps(result,indent=2)+'\n');return 0
        raise TimeoutError('isolated preview did not expose expected Nav2 output')
    finally:
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':raise SystemExit(main())
