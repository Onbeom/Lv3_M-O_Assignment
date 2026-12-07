"""Pi에서 한 번에 켜기: bringup + 바퀴·팔 실행기 + 집기(IK 교사·확인) + 카메라 중계.

  ros2 launch ~/pi_all.launch.py                     # 기본
  ros2 launch ~/pi_all.launch.py record:=true        # 시연 기록 모드
  ros2 launch ~/pi_all.launch.py cam_width:=240      # 영상이 PC에 안 오면 더 작게
  ros2 launch ~/pi_all.launch.py extras:=false       # bringup만(점검용)

준비: PC에서 lessons/13-react의 pi_*.py, arm_ik.py, 이 파일과 arm_r6_safety.py를 Pi 홈(~)에 복사.
Ctrl+C 한 번이면 전부 종료(팔 실행기는 종료 직전 home 명령 없음 → R6: 시작/종료 자동 home 없음; 검증 전 팔 동작 차단).
바퀴·팔·집기 노드는 컨트롤러가 뜬 뒤 시작하도록 bringup 후 `delay`초(기본 12) 늦게 켬.
"""
import os
from pathlib import Path
from r6_launch_guard import checked_setup
from arm_frames import PROFILE

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction,
                            LogInfo)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as C
from ament_index_python.packages import get_package_share_directory

HOME = str(Path.home())
SCRIPT_DIR = str(Path(__file__).resolve().parent)


def script(name, *params, extra_cond=None):
    cmd = ['python3', os.path.join(SCRIPT_DIR, name)]
    if params:
        cmd += ['--ros-args'] + [x for p in params for x in ('-p', p)]
    return ExecuteProcess(cmd=cmd, cwd=HOME, output='screen', name=name.replace('.py', ''),
                          condition=IfCondition(C('extras')), emulate_tty=True)


def generate_launch_description():
    robot_launch=Path(get_package_share_directory('turtlebot3_manipulation_bringup'))/'launch/robot.launch.py'
    offsets,digest=checked_setup(Path(HOME)/'arm_poses.json',robot_launch)
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('turtlebot3_manipulation_bringup'), 'launch', 'robot.launch.py')),
        launch_arguments={'mode': 'hardware', 'opencr_port': C('opencr_port'), 'lidar_port': C('lidar_port'),
                          'project3_cameras': 'true', 'rsp_joint_states_topic':'/joint_states_urdf','capture_frame_profile':PROFILE,
                          **{f'arm_offset_j{i+1}':str(value) for i,value in enumerate(offsets)}}.items())
    nodes = [
        script('joint_frames_relay.py', 'profile_sha256:="'+digest+'"'),
        script('pi_exec_cont.py', 'lin_speed:=0.08', 'ang_speed:=0.20'),
        script('pi_arm_exec.py', 'auto_home:=false', ['motion_enabled:=', C('arm_motion_enabled')], ['calibration_confirmed:=', C('calibration_confirmed')], ['orbit_profile_file:="',C('orbit_profile_file'),'"'], ['orbit_profile_sha256:="',C('orbit_profile_sha256'),'"']),
        script('pi_cam_relay.py', ['width:=', C('cam_width')]),
        script('pi_pick_ik.py', ['record:=', C('record')], 'ang_speed:=0.20', 'search_wz:=0.20', 'servo_speed:=0.08'),
    ]
    return LaunchDescription([
        DeclareLaunchArgument('opencr_port', default_value='/dev/opencr'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/lidar'),
        DeclareLaunchArgument('orbit_profile_file',default_value=''),
        DeclareLaunchArgument('orbit_profile_sha256',default_value=''),
        DeclareLaunchArgument('arm_motion_enabled', default_value='false', description='실물 교정/경로 검토 후에만 true'),
        DeclareLaunchArgument('calibration_confirmed', default_value='false', description='실물 R6 교정 승인 전 false 유지'),
        DeclareLaunchArgument('record', default_value='false', description='시연 기록(pi_pick_ik record)'),
        DeclareLaunchArgument('cam_width', default_value='320', description='PC로 보낼 영상 가로 픽셀'),
        DeclareLaunchArgument('extras', default_value='true', description='false면 bringup만'),
        DeclareLaunchArgument('delay', default_value='12.0', description='bringup 후 노드 시작까지 초'),
        bringup,
        TimerAction(period=C('delay'), actions=[LogInfo(msg='== 바퀴·팔·집기·카메라 중계 노드 시작 ==')] + nodes),
    ])
