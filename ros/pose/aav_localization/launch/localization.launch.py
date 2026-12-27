"""
Localization: two EKFs, each fed by the raw sensors; GPS comes in through navsat_transform.

Neither EKF reads the other's topic. They meet only in TF: ekf_global publishes
map -> odom, worked out on top of ekf_local's odom -> base_link.
ekf_global is in part_localization.launch.py, which this file includes: the localization
slot's part (the digital twin, step 2), so it can also start alone.

  ros2 launch aav_localization localization.launch.py [gps:=true] [gps_heading:=true]
      [health:=true] [localization_health_impl:=rust] [gps_heading_impl:=rust]
      [ndt_ekf:=false]
      [pose_source:=gps] [pose_trust_score:=] [gps_cov_scale:=3.0]
      [lane_pose:=false] [lane_map:=] [lanemap:=] [lane_pose_impl:=rust]
      [start_x:=0.0] [start_y:=0.0]
      [start_yaw:=0.0] [use_sim_time:=false]

  /vehicle/odom, /sensors/imu/data ──> ekf_local ──> /localization/odom/local, TF odom -> base_link
  /vehicle/odom, /sensors/imu/data, /localization/gps/odom_ekf, /localization/gps/heading
      ──> ekf_global ──> /localization/odom/global, TF map -> odom
  /sensors/gps/fix, /localization/odom/global ──> navsat_transform ──> gps_guard (aav_gps_guard)
      ──> /localization/gps/odom_ekf (ekf_global), /localization/gps/odom (the checks),
          /localization/gps/fix
  /sensors/gps/fix_velocity, /vehicle/odom ──> gps_heading (aav_gps_heading)
      ──> /localization/gps/heading: the heading from the receiver's velocity, while the
      car moves (TODO 13). gps_heading:=false leaves it out

Both EKFs also read /control/cmd_vel (twist_mux's command): robot_localization's control
term predicts the speed from it (vehicle.ekf_control_params), so with the wheels silent a
car told to stop is predicted to stop (TODO 207; before, ekf_local kept its last speed and
ran on 15 m while the car stood). The wheels, when they speak, still decide.

global_ekf:=false (a test, sim only: sim.launch.py truth_pose:=true): no ekf_global;
aav_sim_models's truth_localizer publishes /localization/odom/global and map -> odom from the
simulator's truth instead.

ndt_ekf:=true (a trial, docs/trials.md): ekf_global also takes NDT's pose,
/localization/ndt/pose (x, y, yaw), with config/ekf_global_ndt.yaml on top of
ekf_global.yaml. NDT itself is aav_ndt's: sim.launch.py ndt_ekf:=true starts both.

pose_source:=ndt (a challenger, TODO 210; gps, the default, is today's): NDT leads,
the GPS checks. pose_check (aav_pose_check) passes NDT's fits to ekf_global while NDT is
trusted, the GPS's only while it isn't and the GPS is, and HOLDs (an ERROR status the
sensor watchdog stops on) when neither is; ekf_global reads both through it
(config/ekf_global_ndt.yaml, then config/ekf_global_ndt_leads.yaml on top). NDT itself,
the watchdog's inputs and the geofence's fix are the caller's: sim.launch.py
pose_source:=ndt sets them. pose_trust_score: NDT's score per point that wins a
disagreement (empty: pose_check.yaml's, the lot's).

  /localization/ndt/pose, /localization/ndt/status, /localization/gps/odom,
  /sensors/gps/fix, /localization/amcl/pose ──> pose_check
      ──> /localization/pose_check/ndt_pose, /localization/pose_check/gps_odom (ekf_global),
          /localization/pose_check/fix (the geofence), /localization/pose_check/status,
          /localization/ndt/initial_pose (a seed for a lost NDT)

lane_pose:=true (TODO 155): lane_pose (aav_lane_pose) turns the lane finder's
lines and lane_map:= (a lanes.yaml; or lanemap:=, a tiles folder's lane layer) into the
car's place across its lane, and ekf_global takes its x and y
(config/ekf_global_lane.yaml on top; pose1 after NDT's with ndt_ekf).
The lane finder itself is the caller's: sim.launch.py lane_pose:=true starts it.

  /perception/lane/geometry, TF map -> base_link ──> lane_pose ──> /localization/lane/pose

start_x, start_y, start_yaw: where the car is when this starts, in the map frame
(metres east and north of the datum, yaw in radians counter-clockwise from east).
Park on the marked start spot and these are its numbers.

Without GPS (gps:=false: the bench, indoors, phase 0-1) only ekf_local runs and a
static map -> odom identity stands in, so map-frame tools still work.

  everything above, TF ──> localization_health (aav_localization_health)
      ──> /localization/health, /diagnostics: warn-only checks (gyro bias, IMU mounting,
      GPS quality, stamps, frames, TF, front wheels, runaway EKFs). Drives nothing and
      changes nothing above. health:=false leaves it out.
      localization_health_impl: rust (aav_localization_health), the only one since
      the Python went on 20 Nov
"""

import os

from aav_description import vehicle
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

POSE_SOURCES = ('gps', 'ndt')


def health_node(context):
    """Start localization_health (localization_health_impl:=), or none."""
    if LaunchConfiguration('health').perform(context).lower() != 'true':
        return []
    impl = vehicle.check_localization_health_impl(
        LaunchConfiguration('localization_health_impl').perform(context))
    return [Node(
        package=vehicle.LOCALIZATION_HEALTH_IMPLS[impl],
        executable='localization_health',
        name='localization_health', namespace='/',
        parameters=[os.path.join(FindPackageShare('aav_localization_health').perform(context),
                                 'config', 'localization_health.yaml'),
                    {'use_sim_time': LaunchConfiguration('use_sim_time')}])]


def gps_heading_node(context):
    """Start gps_heading in Rust or Python (gps_heading_impl:=), with gps and gps_heading."""
    on = all(LaunchConfiguration(n).perform(context).lower() == 'true'
             for n in ('gps', 'gps_heading'))
    if not on:
        return []
    impl = vehicle.check_gps_heading_impl(
        LaunchConfiguration('gps_heading_impl').perform(context))
    return [Node(package=vehicle.GPS_HEADING_IMPLS[impl], executable='gps_heading',
                 name='gps_heading',
                 parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}])]


def pose_source(context):
    """Return pose_source:= checked: gps (today's) or ndt (NDT leads, TODO 210)."""
    source = LaunchConfiguration('pose_source').perform(context).strip().lower()
    if source not in POSE_SOURCES:
        raise ValueError(f'pose_source:={source}: use {" or ".join(POSE_SOURCES)}')
    return source


def pose_check_node(context):
    """
    Start pose_check (aav_pose_check) where NDT feeds ekf_global, else nothing.

    pose_source:=ndt: NDT leads through it. Else, NDT beside the GPS (ndt_ekf): it only
    watches the two, and the sensor watchdog stops the car while they disagree (26 Dec).
    """
    def on(name):
        return LaunchConfiguration(name).perform(context).lower() == 'true'

    leads = pose_source(context) == 'ndt'
    if not leads and not vehicle.ndt_watched(on('ndt_ekf'), on('gps')):
        return []
    params = [os.path.join(FindPackageShare('aav_pose_check').perform(context), 'config',
                           'pose_check.yaml'),
              {'use_sim_time': LaunchConfiguration('use_sim_time'), 'leads': leads}]
    trust = LaunchConfiguration('pose_trust_score').perform(context).strip()
    if trust:
        params.append({'trust_score': float(trust)})
    return [Node(package='aav_pose_check', executable='pose_check', name='pose_check',
                 namespace='/', parameters=params)]


def ekf_services(node_name):
    # Both EKFs create set_pose, enable, reset and toggle with relative names; give each
    # its own so they don't collide on /set_pose.
    return [(s, f'{node_name}/{s}') for s in ('set_pose', 'enable', 'reset', 'toggle')]


def local_ekf(context):
    config = PathJoinSubstitution([FindPackageShare('aav_localization'), 'config'])
    files = [PathJoinSubstitution([config, 'ekf_local.yaml'])]
    return [Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_local',
        parameters=files + [vehicle.ekf_control_params(vehicle.load()),
                            {'use_sim_time': LaunchConfiguration('use_sim_time')}],
        remappings=([('odometry/filtered', '/localization/odom/local'),
                     ('cmd_vel', vehicle.EKF_CONTROL_TOPIC)]
                    + ekf_services('ekf_local')),
    )]


def lane_pose_node(context):
    """Start lane_pose in Rust or Python (lane_pose_impl:=), with lane_pose, or none."""
    if LaunchConfiguration('lane_pose').perform(context).lower() != 'true':
        return []
    lane_map = LaunchConfiguration('lane_map').perform(context)
    # lanemap:= (a tiles folder): its lane layer instead (the lane layer plan, step 6).
    lanemap = LaunchConfiguration('lanemap').perform(context).strip()
    if not (lane_map or lanemap):
        raise ValueError('lane_pose:=true needs lane_map:= (a lanes.yaml) or lanemap:= '
                         '(a tiles folder)')
    impl = vehicle.check_lane_pose_impl(LaunchConfiguration('lane_pose_impl').perform(context))
    params = {'lane_map': lane_map, 'use_sim_time': LaunchConfiguration('use_sim_time')}
    if lanemap:
        if impl != 'rust':
            raise ValueError('lanemap:= needs lane_pose_impl:=rust: the Python reads '
                             'lanes.yaml only')
        params['lanemap'] = lanemap
    return [Node(package=vehicle.LANE_POSE_IMPLS[impl], executable='lane_pose',
                 name='lane_pose', parameters=[params])]


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('aav_localization'), 'config'])
    use_sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    return LaunchDescription([
        DeclareLaunchArgument('gps', default_value='true'),
        DeclareLaunchArgument('gps_heading', default_value='true'),
        DeclareLaunchArgument('gps_heading_impl', default_value=vehicle.DEFAULT_GPS_HEADING_IMPL,
                              description='rust (aav_gps_heading): which gps_heading runs '
                                          '(the Python removed 20 Nov)'),
        DeclareLaunchArgument('health', default_value='true'),
        DeclareLaunchArgument('localization_health_impl',
                              default_value=vehicle.DEFAULT_LOCALIZATION_HEALTH_IMPL,
                              description='rust (aav_localization_health): which '
                                          'localization_health runs (the Python removed 20 Nov)'),
        DeclareLaunchArgument('ndt_ekf', default_value='false',
                              description="ekf_global also takes NDT's pose (a trial)"),
        DeclareLaunchArgument('pose_source', default_value='gps',
                              description="gps (today's) or ndt: NDT leads ekf_global's "
                                          'pose, the GPS checks it (pose_check, a '
                                          'challenger, TODO 210)'),
        DeclareLaunchArgument('ndt_gate', default_value='narrow',
                              description="narrow (today's: ekf_global refuses NDT past 5 "
                                          'sigma) or wide (20 sigma, a challenger)'),
        DeclareLaunchArgument('pose_trust_score', default_value='',
                              description="pose_source:=ndt: NDT's score per point that "
                                          "wins a disagreement (empty: pose_check.yaml's)"),
        DeclareLaunchArgument('lane_pose', default_value='false',
                              description='ekf_global also takes the lane pose: the lane '
                                          "finder's offset against lane_map (a trial)"),
        DeclareLaunchArgument('lane_map', default_value='',
                              description='the lanes.yaml lane_pose reads (lane_pose:=true)'),
        DeclareLaunchArgument('lanemap', default_value='',
                              description='a tiles folder whose lane layer lane_pose reads '
                                          'instead (the lane layer plan)'),
        DeclareLaunchArgument('lane_pose_impl', default_value=vehicle.DEFAULT_LANE_POSE_IMPL,
                              description='lane_pose in rust (aav_lane_pose; the Python went '
                                          '15 Dec)'),
        DeclareLaunchArgument('global_ekf', default_value='true',
                              description='false: no ekf_global; something else gives '
                                          'map -> odom (the sim, truth_pose:=true)'),
        DeclareLaunchArgument('start_x', default_value='0.0'),
        DeclareLaunchArgument('start_y', default_value='0.0'),
        DeclareLaunchArgument('start_yaw', default_value='0.0'),
        DeclareLaunchArgument('start_yaw_sigma', default_value='',
                              description="the start heading's doubt, rad: empty, "
                                          "ekf_global.yaml's"),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('gps_cov_scale', default_value='3.0',
                              description="gps_guard's cov_scale: each GPS pose's sigma "
                                          'times this for ekf_global, not for the checks '
                                          '(1: as navsat says; at least 1; 3 since 26 Dec)'),

        OpaqueFunction(function=local_ekf),
        # ekf_global is the localization slot's part (the digital twin, step 2): its own
        # launch file, which the parts keeper (step 3) can start alone.
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare('aav_localization'), 'launch',
                                  'part_localization.launch.py']),
            launch_arguments={name: LaunchConfiguration(name) for name in (
                'gps', 'global_ekf', 'ndt_ekf', 'pose_source', 'ndt_gate', 'lane_pose',
                'start_x', 'start_y', 'start_yaw', 'start_yaw_sigma',
                'use_sim_time')}.items()),
        OpaqueFunction(function=lane_pose_node),
        OpaqueFunction(function=pose_check_node),
        Node(
            package='robot_localization',
            executable='navsat_transform_node',
            name='navsat_transform',
            parameters=[PathJoinSubstitution([config, 'navsat.yaml']), use_sim_time],
            remappings=[('imu', '/sensors/imu/data'),
                        ('gps/fix', '/sensors/gps/fix'),
                        ('gps/filtered', '/localization/gps/fix'),
                        ('odometry/gps', '/localization/navsat/odom'),
                        ('odometry/filtered', '/localization/odom/global')],
            condition=IfCondition(LaunchConfiguration('gps')),
        ),
        # navsat's positions on to the EKF, but for the map's origin it puts out when it
        # can't find the car in TF yet (aav_gps_guard, 4 Dec).
        Node(
            package='aav_gps_guard',
            executable='gps_guard',
            name='gps_guard', namespace='/',
            parameters=[use_sim_time, {'cov_scale': ParameterValue(
                LaunchConfiguration('gps_cov_scale'), value_type=float)}],
            condition=IfCondition(LaunchConfiguration('gps')),
        ),
        OpaqueFunction(function=gps_heading_node),
        OpaqueFunction(function=health_node),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='map_to_odom_no_gps',
            arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
            parameters=[use_sim_time],
            condition=UnlessCondition(LaunchConfiguration('gps')),
        ),
    ])
