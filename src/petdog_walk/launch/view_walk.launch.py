"""Watch a gait on the 3D robot model in RViz. NO hardware is touched.

    ros2 launch petdog_walk view_walk.launch.py
    ros2 launch petdog_walk view_walk.launch.py gait:=four_leg_trot

Starts
  - robot_state_publisher with the CHAMP URDF (champ_description),
  - the gait script, publishing on /joint_states (no remap),
  - rviz2 with the CHAMP viewer config, fixed frame base_link.

The servo driver is NOT started. Even if one is running somewhere, it only
listens on /petdog/servo_cmd, so nothing here can move a servo.
The robot stays in place in RViz (legs move, body does not travel).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CANDIDATE_DIRS = ['~/petdog_hw', '~/Downloads']


def _default_scripts_dir():
    for d in CANDIDATE_DIRS:
        path = os.path.expanduser(d)
        if os.path.isfile(os.path.join(path, 'four_leg_walk.py')):
            return path
    return os.path.expanduser(CANDIDATE_DIRS[0])


def _setup(context):
    scripts_dir = os.path.expanduser(LaunchConfiguration('scripts_dir').perform(context))
    gait = LaunchConfiguration('gait').perform(context)
    if not gait.endswith('.py'):
        gait += '.py'
    gait_path = os.path.join(scripts_dir, gait)
    if not os.path.isfile(gait_path):
        raise RuntimeError(f"petdog_walk: {gait_path} not found (set scripts_dir:=<folder>)")

    descr_share = get_package_share_directory('champ_description')
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(descr_share, 'rviz', 'urdf_viewer.rviz'),
                   '-f', 'base_link'],
        output='screen',
    )
    return [
        LogInfo(msg=f"petdog_walk: viewing {gait_path} in RViz (no hardware)"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(descr_share, 'launch', 'description.launch.py'))),
        ExecuteProcess(
            name='gait',
            cmd=[LaunchConfiguration('python').perform(context), gait_path],
            cwd=scripts_dir,
            output='screen',
            emulate_tty=True,
        ),
        rviz,
        # Closing the RViz window ends everything.
        RegisterEventHandler(OnProcessExit(
            target_action=rviz,
            on_exit=[EmitEvent(event=Shutdown(reason='rviz closed'))],
        )),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'gait', default_value='four_leg_walk.py',
            description='Gait script in scripts_dir (publishes on /joint_states)'),
        DeclareLaunchArgument(
            'scripts_dir', default_value=_default_scripts_dir(),
            description='Folder holding the gait scripts'),
        DeclareLaunchArgument(
            'python', default_value='python3', description='Python interpreter'),
        OpaqueFunction(function=_setup),
    ])
