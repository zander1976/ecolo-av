"""
The command mux: every /drivers/<driver>/cmd_vel in, one /control/cmd_vel out (to ego).

  ros2 launch aav_command_mux mux.launch.py geofence_lock:=true|false programs_lock:=true|false
      [use_sim_time:=true] [sensor_lock:=true] [estop_state_file:=]

See config/twist_mux.yaml for the inputs and their priorities.

Beside twist_mux runs command_mux_state (aav_mux_state): it reads the same files and
publishes who twist_mux passes on, on /control/command_mux/state (the debug screen).

sensor_lock:=true (the default) keeps the sensors lock fail-safe: Nav2 and the AI slot are
held unless aav_safety's sensor_watchdog says "false" at least once a second. Start the
watchdog wherever this runs with it (sim, bench and car launch files do). sensor_lock:=false
is for profiles that run no watchdog (the turtle): config/no_sensor_lock.yaml sets the
lock's timeout to 0, so a lock that nobody publishes stays open, as before.

geofence_lock (no default: say it) does the same for aav_safety's geofence. true: every
program is held unless the geofence says "false" at least once a second; start it wherever
this runs with it (car, bench, sim). false (config/no_geofence_lock.yaml, loaded after
twist_mux.yaml and no_sensor_lock.yaml) is for profiles that run no geofence (the turtle).
No default, so a new user of this file can't silently get a lock that never opens.

programs_lock (no default either) does the same for the guard (navigation.launch.py's
program_stop_zone and program_stop_hold): true wherever they run; false
(config/no_programs_lock.yaml) where they don't. The guard stops a program only through
this lock, so its silence must hold them (27 Dec).

Beside twist_mux also runs estop_keeper (aav_safety, 23 Dec audit 1.3): the one owner of
the e-stop. A press on /safety/estop latches it; only a person's clear lets go (pixi run
clear estop, /safety/estop/clear); it says /safety/estop/state ten times a second, and
twist_mux's estop_state lock (255, 0.5 s) locks on its silence too. estop_state_file
(default '': none) keeps a press across a restart; the real car sets one.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def config(name):
    return PathJoinSubstitution([FindPackageShare('aav_command_mux'), 'config', name])


def flag(context, name):
    value = LaunchConfiguration(name).perform(context).lower()
    if value not in ('true', 'false'):
        raise ValueError(f'{name}:={value}: use true or false')
    return value == 'true'


def mux(context):
    # A second file after the first, both under twist_mux:, so it wins. A dict wouldn't:
    # see the file (and docs/conventions.md, "A launch override that silently loses").
    files = ([config('twist_mux.yaml')]
             + ([] if flag(context, 'sensor_lock') else [config('no_sensor_lock.yaml')])
             + ([] if flag(context, 'geofence_lock') else [config('no_geofence_lock.yaml')])
             + ([] if flag(context, 'programs_lock') else [config('no_programs_lock.yaml')]))
    sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    return [
        Node(
            package='twist_mux',
            executable='twist_mux',
            name='twist_mux',
            parameters=[*files, sim_time],
            remappings=[('cmd_vel_out', '/control/cmd_vel')],
        ),
        # The e-stop's one owner: pressed by anyone, cleared only by a person.
        Node(
            package='aav_safety',
            executable='estop_keeper',
            name='estop_keeper',
            namespace='/',
            parameters=[{'state_file': LaunchConfiguration('estop_state_file').perform(context),
                         **sim_time}],
        ),
        # Who is driving (TODO 247): the same files, in the same order, so it follows the
        # same inputs, locks and overrides; it publishes /control/command_mux/state.
        Node(
            package='aav_mux_state',
            executable='command_mux_state',
            name='command_mux_state',
            # One dict, one source: no YAML entry to win over it (rclrs; docs/languages.md).
            parameters=[{'config_files': [f.perform(context) for f in files], **sim_time}],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('sensor_lock', default_value='true',
                              description="true: Nav2 and the AI slot need sensor_watchdog's "
                                          'heartbeat; false: no watchdog runs (the turtle)'),
        DeclareLaunchArgument('estop_state_file', default_value='',
                              description='a file that keeps a pressed e-stop across a '
                                          "restart ('': none; the real car sets one)"),
        DeclareLaunchArgument('geofence_lock',
                              description="true: every program needs the geofence's "
                                          'heartbeat; false: no geofence runs (the turtle). '
                                          'No default'),
        DeclareLaunchArgument('programs_lock',
                              description="true: every program needs the guard's heartbeat "
                                          '(program_stop_hold); false: no guard runs. '
                                          'No default'),
        OpaqueFunction(function=mux),
    ])
