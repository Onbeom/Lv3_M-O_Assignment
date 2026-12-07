"""TEST Nav2 PLANNER ONLY, scoped map/plan outputs; no controller, BT, bridge or actuator node.

Uses odom-frame measured local map, not arena AMCL localization. Requires separate review before ROS23.
Existing A/B/C, production launch and Pi are unchanged. No NavigateToPose or cmd_vel path is created.
"""
import json,os,re
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(c):
    ns=LaunchConfiguration('namespace').perform(c)
    if not re.fullmatch(r'demo_preview_[a-f0-9]{8}',ns):raise RuntimeError('unique test namespace required')
    params=Path(LaunchConfiguration('params').perform(c)).expanduser().resolve()
    mapfile=Path(LaunchConfiguration('map').perform(c)).expanduser().resolve()
    if not params.is_file() or not mapfile.is_file():raise RuntimeError('measured local map and explicit generated test params required')
    # Only immutable scoped names: absolutely no controller, smoother, behaviour or executable bridge.
    return [
      Node(package='nav2_map_server',executable='map_server',name='map_server',namespace=ns,
           parameters=[str(params),{'yaml_filename':str(mapfile),'frame_id':'odom','use_sim_time':False}],output='screen'),
      Node(package='nav2_planner',executable='planner_server',name='planner_server',namespace=ns,
           parameters=[str(params),{'use_sim_time':False}],remappings=[('tf','/tf'),('tf_static','/tf_static')],output='screen'),
      Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='lifecycle',namespace=ns,
           parameters=[{'autostart':True,'node_names':['map_server','planner_server'],'bond_timeout':5.}],output='screen')]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('namespace'),DeclareLaunchArgument('params'),
                              DeclareLaunchArgument('map'),OpaqueFunction(function=setup)])
