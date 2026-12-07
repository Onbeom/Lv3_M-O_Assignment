"""Nav2 — 저장한 실습실 지도(~/lab_map2) 위에서 경유점 이동 (PC에서 실행).

PC는 /cmd_vel을 내지 않음(사용자 결정): Nav2 최종 속도 → /nav_cmd_vel → nav_bridge.py → /robot_task twist → Pi.
이 launch는 nav_bridge.py도 같이 띄움(bridge:=false로 끔 — 그러면 Nav2가 계산만 하고 로봇은 안 움직임).

위치 추정(loc):
  amcl  (기본) map_server + AMCL. 시작 위치는 nav_waypoints.py init(=/initialpose)로 알려 줌.
  carto        map_server(Nav2용 지도) + Cartographer 순수 위치 추정(state:=~/lab_map2.pbstream 고정,
               nav_cfg/turtlebot3_2d_loc.lua). 궤적은 carto_start_traj.py로 시작(아래 순서).
               SLAM 때 실물에서 검증된 스캔 매칭을 그대로 씀. continue_node 빌드 필요(carto_continue.launch.py 설명).

시작 전 관문(launch가 자동 검사, check:=false로 끔): SLAM용 Cartographer(cartographer.launch.py, carto_continue.launch.py)를 끄고
  `ros2 node list | grep -iE 'carto|amcl|map_server'` 가 비어 있어야 함(map→odom TF가 둘이면 위치가 튐).

순서(amcl):
  ros2 launch lessons/13-react/nav2_lab.launch.py                       # (map:=~/lab_map2.yaml)
  python3 lessons/13-react/nav_waypoints.py init                         # ~/lab_map2_raw.npz 끝 위치. 그 뒤 로봇을 옮겼으면 --pose x y yaw 필수
  rviz2 -d /opt/ros/lyrical/share/nav2_bringup/rviz/nav2_default_view.rviz   # 스캔이 지도 벽과 겹치는지(관문)
                                                                          # AMCL 입자(Amcl Particle Swarm)가 로봇 둘레로 모였는지도
  python3 lessons/13-react/nav_waypoints.py tour                         # 경유점 순회
순서(carto): map(.yaml/.pgm)과 state(.pbstream)는 같은 실행에서 저장한 쌍이어야 좌표가 맞음(예: lab_map2.yaml + lab_map2.pbstream)
  ros2 launch lessons/13-react/nav2_lab.launch.py loc:=carto
  python3 lessons/13-react/carto_start_traj.py --npz ~/lab_map2_raw.npz \
      --config-dir lessons/13-react/nav_cfg --config turtlebot3_2d_loc.lua
  python3 lessons/13-react/nav_waypoints.py tour --loc carto
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from launch_ros.descriptions import ParameterFile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
CARTO_EXE = os.path.expanduser('~/carto_continue_ws/install/carto_continue/lib/carto_continue/continue_node')
NAV_NODES = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator',
             'waypoint_follower', 'velocity_smoother']


def setup(context):
    loc = LaunchConfiguration('loc').perform(context)
    if loc not in ('amcl', 'carto'):
        raise RuntimeError(f'loc:={loc} — amcl 또는 carto')
    params = ParameterFile(os.path.expanduser(LaunchConfiguration('params').perform(context)), allow_substs=True)
    map_yaml = os.path.expanduser(LaunchConfiguration('map').perform(context))
    if not os.path.isfile(map_yaml):
        raise RuntimeError(f'지도 없음: {map_yaml}')
    sim = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    if LaunchConfiguration('check').perform(context).lower() == 'true':
        from launch_guard import refuse_if_running
        refuse_if_running(['cartographer', 'occupancy_grid', 'amcl', 'map_server', 'bt_navigator',
                           'controller_server'], 'nav2_lab')

    acts = [SetParameter('use_sim_time', sim)]
    loc_nodes = ['map_server']
    acts.append(Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
                     parameters=[params, {'yaml_filename': map_yaml}]))
    if loc == 'amcl':
        loc_nodes.append('amcl')
        acts.append(Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen', parameters=[params]))
    else:
        state = os.path.expanduser(LaunchConfiguration('state').perform(context))
        if not os.path.isfile(CARTO_EXE):
            raise RuntimeError(f'{CARTO_EXE} 없음 — carto_continue.launch.py 설명대로 빌드')
        if not os.path.isfile(state):
            raise RuntimeError(f'pbstream 없음: {state}')
        if os.path.splitext(state)[0] != os.path.splitext(map_yaml)[0]:
            print(f'[nav2_lab] 경고: map {map_yaml} 와 state {state} 이름이 다름 — 같은 실행에서 저장한 쌍이어야 좌표가 맞음')
        # /map은 map_server(저장 지도)만 냄 → occupancy 노드는 안 띄움
        acts.append(ExecuteProcess(
            name='carto_localization', output='screen',
            cmd=[CARTO_EXE, '--ros-args', '-r', '__node:=cartographer_node',
                 '-p', f'configuration_directory:={os.path.join(HERE, "nav_cfg")}',
                 '-p', 'configuration_basename:=turtlebot3_2d_loc.lua',
                 '-p', f'load_state_filename:={state}',
                 '-p', 'load_frozen_state:=true',
                 '-p', 'start_trajectory_with_default_topics:=false',
                 '-p', f'use_sim_time:={"true" if sim else "false"}']))

    acts.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                     name='lifecycle_manager_localization', output='screen',
                     parameters=[{'autostart': True, 'node_names': loc_nodes, 'bond_timeout': 10.0}]))

    acts += [
        Node(package='nav2_controller', executable='controller_server', output='screen',
             parameters=[params], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server', output='screen',
             parameters=[params]),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server', output='screen',
             parameters=[params], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator', output='screen',
             parameters=[params]),
        Node(package='nav2_waypoint_follower', executable='waypoint_follower', name='waypoint_follower',
             output='screen', parameters=[params]),
        # 최종 출력 = /nav_cmd_vel (절대 /cmd_vel 아님)
        Node(package='nav2_velocity_smoother', executable='velocity_smoother', name='velocity_smoother',
             output='screen', parameters=[params],
             remappings=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', '/nav_cmd_vel')]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'autostart': True, 'node_names': NAV_NODES, 'bond_timeout': 10.0}]),
    ]
    if LaunchConfiguration('bridge').perform(context).lower() == 'true':
        acts.append(ExecuteProcess(
            name='nav_bridge', output='screen',
            cmd=['python3', os.path.join(HERE, 'nav_bridge.py')]
            + LaunchConfiguration('bridge_args').perform(context).split()))
    return [GroupAction(acts)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('loc', default_value='amcl', description='amcl | carto'),
        DeclareLaunchArgument('map', default_value='~/lab_map2.yaml'),
        DeclareLaunchArgument('state', default_value='~/lab_map2.pbstream', description='loc:=carto 일 때'),
        DeclareLaunchArgument('params', default_value=os.path.join(HERE, 'nav2_lab_params.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('bridge', default_value='true', description='nav_bridge.py 같이 실행'),
        DeclareLaunchArgument('bridge_args', default_value='', description='예: "--dry"'),
        DeclareLaunchArgument('check', default_value='true', description='false = 중복 노드 검사 건너뜀'),
        OpaqueFunction(function=setup),
    ])
