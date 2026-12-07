#!/usr/bin/env python3
"""Instrument existing mock with true-pose JSONL; no new command publisher."""
import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from lidar_explore_mock import Mock
import rclpy


def main():
    p=argparse.ArgumentParser();p.add_argument('--truth',required=True);a=p.parse_args()
    from types import SimpleNamespace
    args=SimpleNamespace(world='rooms',door=.9,body='rect',odom_noise=.02,range_min=.12,
                         stuck_after=0.,fake_body='',obstacle='none',no_items=False)
    rclpy.init(); node=None
    with open(a.truth,'x',buffering=1) as out:
        try:
            node=Mock(args)
            def record():
                out.write(json.dumps(dict(t=time.monotonic(),x=node.x,y=node.y,yaw=node.th,
                    distance=node.dist,collisions=node.collisions))+ '\n')
            node.create_timer(.1,record)
            rclpy.spin(node)
        except KeyboardInterrupt: pass
        finally:
            if node: node.destroy_node()
            if rclpy.ok(): rclpy.shutdown()

if __name__=='__main__':main()
