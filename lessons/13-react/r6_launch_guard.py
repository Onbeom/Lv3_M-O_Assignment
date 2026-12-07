"""Pre-bringup validation without importing ROS or constructing launch actions."""
import ast
from pathlib import Path
from joint_frames_relay import read_profile
from arm_frames import raw_limits

REQUIRED={'project3_cameras','rsp_joint_states_topic','capture_frame_profile',*[f'arm_offset_j{i}' for i in range(1,5)]}
def checked_setup(poses_file,robot_launch):
    offsets,digest=read_profile(poses_file)
    if any(lo>=hi for lo,hi in raw_limits(offsets)):raise ValueError('empty calibrated command intersection')
    tree=ast.parse(Path(robot_launch).read_text())
    declared={n.args[0].value for n in ast.walk(tree) if isinstance(n,ast.Call) and isinstance(n.func,ast.Name) and n.func.id=='DeclareLaunchArgument' and n.args and isinstance(n.args[0],ast.Constant)}
    if not REQUIRED.issubset(declared):raise ValueError('installed R6 frame support missing; do not start old bringup')
    return offsets,digest
