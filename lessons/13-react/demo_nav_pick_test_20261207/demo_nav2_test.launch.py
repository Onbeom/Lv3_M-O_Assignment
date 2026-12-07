"""TEST planning/localisation launch, only empty domain77/78 and loopback.

Existing nav2_lab.launch.py is included unchanged with bridge=false. Actual robot motion needs a separately
reviewed test bridge, complete arm envelope and command owner/readiness contract; none is installed here.
The same physical layout is used by p3_A/B/C; currently three white bins are live scan obstacles.
"""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription,OpaqueFunction,SetEnvironmentVariable,UnsetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import sys

HERE=Path(__file__).resolve().parent
LESSON=HERE.parent
ROOT=LESSON.parents[1]
sys.path.insert(0,str(HERE))
from preview_isolation import empty_preview_graph


def isolated_preview(context):
    safe=empty_preview_graph(dict(context.environment))
    print('TEST_PREVIEW_EMPTY_DOMAIN_OK',flush=True)
    remove=[UnsetEnvironmentVariable(k) for k in context.environment if k not in safe]
    settings=[SetEnvironmentVariable(k,v) for k,v in safe.items() if context.environment.get(k)!=v]
    return remove+settings+[
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(LESSON/'nav2_lab.launch.py')),
            launch_arguments={'map':LaunchConfiguration('map'),'loc':LaunchConfiguration('loc'),
                              'state':LaunchConfiguration('state'),'bridge':'false'}.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map',default_value=str(ROOT/'artifacts/p3_maps_v1/p3_C.yaml')),
        DeclareLaunchArgument('loc',default_value='amcl'),
        DeclareLaunchArgument('state',default_value=str(Path.home()/'p3_C.pbstream')),
        OpaqueFunction(function=isolated_preview)])
