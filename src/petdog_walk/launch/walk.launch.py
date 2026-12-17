"""Launch the PET_DOG servo driver together with a gait script.

    ros2 launch petdog_walk walk.launch.py robot_on_stand:=true

What it starts
  1. all_legs_servo_driver.py (owns the PCA9685) with robot_on_stand:=<value>.
     It ramps the legs: 90 deg reference -> CHAMP neutral at <= 5 deg/s
     (about 15 s), then accepts commands on /petdog/servo_cmd.
  2. The gait script (default four_leg_walk.py), started gait_delay seconds
     later, with /joint_states remapped to /petdog/servo_cmd: the driver
     refuses to drive hardware from /joint_states.
     Commands sent before the driver is RUNNING are ignored by the driver.

The scripts are run from scripts_dir, so the existing files and
petdog_servo_config.json stay the only copies.

Stopping
  Normal stop (legs ramp back to 90 deg, then PWM off), in another terminal:
      ros2 topic pub --once /petdog/shutdown std_msgs/msg/Bool "{data: true}"
  The launch then exits on its own when the driver exits.
  Ctrl+C (or /petdog/estop) = emergency stop: PWM off at once, legs go limp.
"""
import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            LogInfo, OpaqueFunction, RegisterEventHandler,
                            TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration

DRIVER = 'all_legs_servo_driver.py'
COMMAND_TOPIC = '/petdog/servo_cmd'
CANDIDATE_DIRS = ['~/petdog_hw', '~/Downloads']


def _default_scripts_dir():
    for d in CANDIDATE_DIRS:
        path = os.path.expanduser(d)
        if os.path.isfile(os.path.join(path, DRIVER)):
            return path
    return os.path.expanduser(CANDIDATE_DIRS[0])


def _setup(context):
    scripts_dir = os.path.expanduser(LaunchConfiguration('scripts_dir').perform(context))
    gait = LaunchConfiguration('gait').perform(context)
    if not gait.endswith('.py'):
        gait += '.py'
    on_stand = LaunchConfiguration('robot_on_stand').perform(context).lower()
    delay = float(LaunchConfiguration('gait_delay').perform(context))
    python = LaunchConfiguration('python').perform(context)

    driver_path = os.path.join(scripts_dir, DRIVER)
    gait_path = os.path.join(scripts_dir, gait)
    for path in (driver_path, gait_path):
        if not os.path.isfile(path):
            raise RuntimeError(f"petdog_walk: {path} not found (set scripts_dir:=<folder>)")
    if on_stand != 'true':
        raise RuntimeError("petdog_walk: robot_on_stand:=true is required; the servo driver "
                           "refuses to start otherwise (no brakes, no position feedback)")

    driver = ExecuteProcess(
        name='servo_driver',
        cmd=[python, driver_path, '--ros-args', '-p', 'robot_on_stand:=true',
             '-p', f'command_topic:={COMMAND_TOPIC}'],
        cwd=scripts_dir,
        output='screen',
        emulate_tty=True,
        sigterm_timeout='15',    # give the driver's OFF pass time to finish
    )
    gait_proc = ExecuteProcess(
        name='gait',
        cmd=[python, gait_path, '--ros-args', '-r', f'/joint_states:={COMMAND_TOPIC}'],
        cwd=scripts_dir,
        output='screen',
        emulate_tty=True,
    )
    return [
        LogInfo(msg=f"petdog_walk: driver={driver_path}"),
        LogInfo(msg=f"petdog_walk: gait={gait_path} -> {COMMAND_TOPIC} (in {delay:.1f} s)"),
        driver,
        TimerAction(period=delay, actions=[gait_proc]),
        # When the driver ends (normal shutdown, e-stop or refused start),
        # stop the whole launch so the gait does not keep publishing.
        RegisterEventHandler(OnProcessExit(
            target_action=driver,
            on_exit=[LogInfo(msg="petdog_walk: servo driver exited, stopping launch"),
                     EmitEvent(event=Shutdown(reason='servo driver exited'))],
        )),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_on_stand',
            description='Must be set to true explicitly: robot supported, feet clear'),
        DeclareLaunchArgument(
            'gait', default_value='four_leg_walk.py',
            description='Gait script in scripts_dir (publishes all 12 joints on /joint_states)'),
        DeclareLaunchArgument(
            'scripts_dir', default_value=_default_scripts_dir(),
            description='Folder holding all_legs_servo_driver.py, the gait and the servo config'),
        DeclareLaunchArgument(
            'gait_delay', default_value='2.0',
            description='Seconds after the driver starts before the gait starts'),
        DeclareLaunchArgument(
            'python', default_value='python3',
            description='Python interpreter (e.g. a venv with adafruit-circuitpython-pca9685)'),
        OpaqueFunction(function=_setup),
    ])
