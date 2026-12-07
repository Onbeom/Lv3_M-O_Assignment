"""NEW TEST scoped Nav2 outputs only. No bridge, Pi launch, arm commands or TF broadcaster.
May only run on actual23 after separate review; launch does not grant bridge publication permission.
"""
import re
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(c):
    scope=LaunchConfiguration('scope').perform(c);params=Path(LaunchConfiguration('params').perform(c)).expanduser().resolve()
    if not re.fullmatch('demo_live_[a-f0-9]{8}',scope) or not params.is_file():raise RuntimeError('unique scoped test and explicit params required')
    ns='/'+scope;acts=[];names=[]
    for package,exe in [('nav2_map_server','map_server'),('nav2_planner','planner_server'),('nav2_controller','controller_server'),('nav2_behaviors','behavior_server'),('nav2_bt_navigator','bt_navigator'),('nav2_velocity_smoother','velocity_smoother')]:
        remap=[('tf','/tf'),('tf_static','/tf_static')]
        if exe in ('controller_server','behavior_server'):
            remap += [('cmd_vel',ns+'/cmd_vel_nav'),('/cmd_vel',ns+'/cmd_vel_nav')]
        if exe=='velocity_smoother':
            remap += [('cmd_vel',ns+'/cmd_vel_nav'),('cmd_vel_smoothed',ns+'/nav_cmd_vel'),('/cmd_vel',ns+'/cmd_vel_nav'),('/cmd_vel_smoothed',ns+'/nav_cmd_vel')]
        acts.append(Node(package=package,executable=exe,name=exe,namespace=ns,parameters=[str(params)],remappings=remap,output='screen'))
        names.append(exe)
    acts.append(Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='lifecycle',namespace=ns,
        parameters=[{'autostart':True,'node_names':names,'bond_timeout':5.}],output='screen'))
    return acts


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('scope'),DeclareLaunchArgument('params'),OpaqueFunction(function=setup)])
