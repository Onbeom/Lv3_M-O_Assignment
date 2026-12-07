"""Cartographer 이어 그리기 — 저장한 지도(.pbstream)를 불러와 남은 곳만 덧칠 (PC에서 실행).

기존 cartographer.launch.py(online_node)는 불러오기를 못 하고, 기본 cartographer_node는 Lyrical 패키지에서
gflags 'collect_metrics' 중복 정의로 시작하자마자 죽음 → online_node에 불러오기만 더한 continue_node
(소스 lessons/13-react/carto_continue_pkg, 빌드 ~/carto_continue_ws)를 같은 설정(turtlebot3_2d.lua)으로 띄움.
  - state: 불러올 .pbstream (기본 ~/lab_map.pbstream)
  - frozen:=true(기본): 옛 지도는 고정, 새 궤적만 옛 지도에 맞춰 붙음(덧칠)
  - 궤적은 자동으로 안 시작함 → carto_start_traj.py가 '옛 지도의 어디서 시작하는지'와 함께 시작시킴

continue_node 빌드(한 번, lyrical_env 적용 후). 소스 폴더엔 COLCON_IGNORE가 있어 저장소 루트 빌드엔 안 섞임:
  rsync -a --delete --exclude COLCON_IGNORE ~/waffle-mpx-lyrical/lessons/13-react/carto_continue_pkg/ ~/carto_continue_ws/src/carto_continue/
  cd ~/carto_continue_ws && colcon build

시작 전 관문(launch가 자동 검사, check:=false로 끔): 기존 Cartographer(cartographer.launch.py의 online_node·occupancy 노드)를 먼저 끄고
  `ros2 node list | grep -i carto` 가 비어 있는지 확인(둘이 같이 뜨면 /map·map→odom TF가 겹침).

순서:
  ros2 launch lessons/13-react/carto_continue.launch.py                    # (state:=~/lab_map.pbstream)
  python3 lessons/13-react/carto_start_traj.py                             # 로봇 위치 = 지난 실행 끝 위치
  python3 lessons/13-react/lidar_explore.py --map-out ~/lab_map2           # 남은 프런티어만 탐색
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
EXE = os.path.expanduser('~/carto_continue_ws/install/carto_continue/lib/carto_continue/continue_node')


def guard(context):
    # 시작 전 관문을 코드로: 기존 Cartographer·occupancy·AMCL이 떠 있으면 거부(중복이면 map→odom TF·/map 겹침)
    if LaunchConfiguration('check').perform(context).lower() == 'true':
        from launch_guard import refuse_if_running
        refuse_if_running(['cartographer', 'occupancy_grid', 'amcl'], 'carto_continue')
    return []


def generate_launch_description():
    if not os.path.isfile(EXE):
        raise RuntimeError(f'{EXE} 없음 — 이 파일 위쪽 설명대로 ~/carto_continue_ws에서 빌드를 먼저 하세요')
    cfg_dir = PathJoinSubstitution([FindPackageShare('turtlebot3_manipulation_cartographer'), 'config'])
    return LaunchDescription([
        DeclareLaunchArgument('state', default_value=os.path.expanduser('~/lab_map.pbstream'),
                              description='불러올 .pbstream'),
        DeclareLaunchArgument('frozen', default_value='true',
                              description='true=옛 지도 고정(덧칠), false=옛 지도도 최적화 대상'),
        DeclareLaunchArgument('resolution', default_value='0.05'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('check', default_value='true', description='false = 중복 노드 검사 건너뜀'),
        OpaqueFunction(function=guard),
        ExecuteProcess(
            name='continue_node', output='screen',
            cmd=[EXE, '--ros-args', '-r', '__node:=cartographer_node',
                 '-p', ['configuration_directory:=', cfg_dir],
                 '-p', 'configuration_basename:=turtlebot3_2d.lua',
                 '-p', ['load_state_filename:=', LaunchConfiguration('state')],
                 '-p', ['load_frozen_state:=', LaunchConfiguration('frozen')],
                 '-p', 'start_trajectory_with_default_topics:=false',
                 '-p', ['use_sim_time:=', LaunchConfiguration('use_sim_time')]]),
        Node(
            package='cartographer_ros', executable='cartographer_occupancy_grid_node', output='screen',
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
            arguments=['-resolution', LaunchConfiguration('resolution')]),
    ])
