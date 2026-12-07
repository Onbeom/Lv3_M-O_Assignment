"""NEW TEST Pi launch replacing the status producer ONLY in a separate launch.
Never runs beside original capture launch. Existing files untouched; no automatic unfold/home/pick.
Requires a separately reviewed start in capture-compatible pose, existing v2t and exact files.
"""
import hashlib,os,sys
from pathlib import Path
from launch import LaunchDescription
from launch.actions import ExecuteProcess,IncludeLaunchDescription,TimerAction,OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory,get_package_prefix
HERE=Path(__file__).resolve().parent
EXPECTED={'pi_arm_exec.py':'6b3809ac94a543734e2685c9176bb194f61ad2b9590a36678760a72e2c16af5d',
 'pi_exec_cont.py':'df5e4ec782aaa7b8a51bab4568076682f4644cbb24328d087f2889f2fdb7fc85',
 'capture_profile.json':'c7586c8fd0a3d176315638193fe6b45bc759f6d35deb3d41acbaf18a4c9539f2'}

def setup(c):
    runtime=Path.home()/'p3_capture_runtime_v13l';overlay=Path.home()/'p3_capture_overlay_v2t'
    if os.environ.get('ROS_DOMAIN_ID')!='23':raise RuntimeError('explicit actual domain23 required')
    for name,digest in EXPECTED.items():
        if hashlib.sha256((runtime/name).read_bytes()).hexdigest()!=digest:raise RuntimeError('original runtime changed:'+name)
    for package in ('p3_capture_hardware','p3_capture_bringup'):
        if Path(get_package_prefix(package)).resolve()!=(overlay/'install'/package).resolve():raise RuntimeError('exact existing v2t overlay required')
    sys.path.insert(0,str(runtime))
    from r6_pose_operator import idle_robot
    idle_robot()  # refuse any existing original controller/executor, never kills it
    from r6_launch_guard import checked_setup
    from arm_frames import PROFILE
    v3=Path(get_package_share_directory('turtlebot3_manipulation_bringup'))/'launch/robot.launch.py'
    offsets,digest=checked_setup(Path.home()/'arm_poses.json',v3)
    bringup=IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(get_package_share_directory('p3_capture_bringup'))/'launch/capture_robot.launch.py')),
        launch_arguments={'mode':'hardware','opencr_port':'/dev/opencr','lidar_port':'/dev/lidar',
            'rsp_joint_states_topic':'/joint_states_urdf','capture_frame_profile':PROFILE,'enforce_command_limits':'true',
            **{'arm_offset_j'+str(i+1):str(v) for i,v in enumerate(offsets)}}.items())
    def script(name,*params):
        return ExecuteProcess(cmd=['python3','-B',str(runtime/name),'--ros-args']+[x for p in params for x in ('-p',p)],cwd=str(Path.home()),output='screen',emulate_tty=True)
    wrapper=ExecuteProcess(cmd=['python3','-B',str(HERE/'pi_arm_status_producer_test.py'),'--ros-args',
          '-p','auto_home:=false','-p','motion_enabled:=true','-p','calibration_confirmed:=true',
          '-p','orbit_profile_file:="'+str(runtime/'capture_profile.json')+'"','-p','orbit_profile_sha256:="'+EXPECTED['capture_profile.json']+'"'],
          additional_env={'DEMO_ORIGINAL_RUNTIME':str(runtime),'DEMO_ORIGINAL_ARM_SHA':EXPECTED['pi_arm_exec.py'],'PYTHONDONTWRITEBYTECODE':'1'},
          cwd=str(Path.home()),output='screen',emulate_tty=True)
    return [bringup,TimerAction(period=12.,actions=[script('joint_frames_relay.py','profile_sha256:="'+digest+'"'),
           script('pi_exec_cont.py','lin_speed:=0.08','ang_speed:=0.20'),wrapper,script('pi_cam_relay.py','width:=320')])]

def generate_launch_description():return LaunchDescription([OpaqueFunction(function=setup)])
