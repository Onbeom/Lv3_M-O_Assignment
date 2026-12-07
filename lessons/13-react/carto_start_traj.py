#!/usr/bin/env python3
"""carto_continue.launch.py로 불러온 지도 위에 새 궤적을 '어디서 시작하는지' 알려 주며 시작 (PC).

기본 시작 위치 = 지난 lidar_explore 실행이 끝난 위치(<지도>_raw.npz의 pose, 옛 지도 map 좌표).
로봇을 옮겼으면 --pose x y yaw_deg 로 직접(옛 지도 map 좌표, rviz에서 확인), 처음 시작점에 다시 뒀으면 --pose 0 0 0.

  python3 carto_start_traj.py                       # ~/lab_map_raw.npz 의 끝 위치
  python3 carto_start_traj.py --pose 0 0 0          # 처음 시작점·처음 방향
  python3 carto_start_traj.py --npz ~/lab_map2_raw.npz
"""
import argparse
import math
import os
import sys

import numpy as np
import rclpy
from cartographer_ros_msgs.srv import StartTrajectory, GetTrajectoryStates

NAMES = {0: 'ACTIVE', 1: 'FINISHED', 2: 'FROZEN', 3: 'DELETED'}


def call(node, cli, req, timeout=15.0):
    if not cli.wait_for_service(timeout_sec=10.0):
        sys.exit(f'서비스 없음: {cli.srv_name} — carto_continue.launch.py가 떠 있는지, ROS_DOMAIN_ID 확인')
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
    if fut.result() is None:
        sys.exit(f'{cli.srv_name} 응답 없음')
    return fut.result()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--npz', default='~/lab_map_raw.npz', help='지난 실행 끝 위치를 읽을 파일')
    ap.add_argument('--pose', type=float, nargs=3, metavar=('X', 'Y', 'YAW_DEG'), help='직접 지정(옛 지도 map 좌표)')
    ap.add_argument('--relative-to', type=int, default=0, help='기준 궤적 번호(불러온 지도 = 0)')
    ap.add_argument('--config-dir', default=None, help='기본: turtlebot3_manipulation_cartographer/config')
    ap.add_argument('--config', default='turtlebot3_2d.lua')
    a = ap.parse_args()

    if a.pose:
        x, y, yaw = a.pose[0], a.pose[1], math.radians(a.pose[2])
        src = '직접 지정'
    else:
        p = os.path.expanduser(a.npz)
        z = np.load(p)
        if len(z['pose']) < 3:
            sys.exit(f'{p}에 끝 위치가 없음 → --pose 로 지정')
        x, y, yaw = (float(v) for v in z['pose'][:3])
        src = f'{p} 끝 위치'
    if a.config_dir is None:
        from ament_index_python.packages import get_package_share_directory
        a.config_dir = os.path.join(get_package_share_directory('turtlebot3_manipulation_cartographer'), 'config')

    rclpy.init()
    node = rclpy.create_node('carto_start_traj')
    st = call(node, node.create_client(GetTrajectoryStates, '/get_trajectory_states'), GetTrajectoryStates.Request())
    ts = st.trajectory_states
    print('불러온 궤적:', ', '.join(f'{i}={NAMES.get(s, s)}' for i, s in zip(ts.trajectory_id, ts.trajectory_state)) or '없음')
    if any(s == 0 for s in ts.trajectory_state):
        print('이미 ACTIVE 궤적이 있음 — 새로 시작하지 않음(launch를 다시 켜고 시작하세요)')
        return

    req = StartTrajectory.Request()
    req.configuration_directory, req.configuration_basename = a.config_dir, a.config
    req.use_initial_pose = True
    req.initial_pose.position.x, req.initial_pose.position.y = x, y
    req.initial_pose.orientation.z, req.initial_pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    req.relative_to_trajectory_id = a.relative_to
    r = call(node, node.create_client(StartTrajectory, '/start_trajectory'), req)
    print(f'시작 위치({src}): x={x:.2f} y={y:.2f} yaw={math.degrees(yaw):.0f}° (궤적 {a.relative_to} 기준)')
    print(f'start_trajectory: code={r.status.code} {r.status.message} → 새 궤적 번호 {r.trajectory_id}')
    if r.status.code != 0:
        sys.exit(1)
    print('이제 rviz에서 스캔이 옛 지도 벽과 겹치는지 확인한 뒤 lidar_explore.py를 실행하세요.')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
