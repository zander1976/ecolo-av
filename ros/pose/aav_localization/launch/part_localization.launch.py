"""
A car's localization part alone: ekf_global, the localization slot of a car file.

  ros2 launch aav_localization part_localization.launch.py [ndt_ekf:=false]
      [pose_source:=gps] [ndt_gate:=narrow] [lane_pose:=false] [gps:=true]
      [global_ekf:=true]
      [start_x:=0.0] [start_y:=0.0] [start_yaw:=0.0] [start_yaw_sigma:=] [use_sim_time:=false]

The digital twin, step 2 (docs/designs/2026-12-03_digital-twin.md, section 4): the node
the localization slot's part changes (auto: NDT's pose into it where a map exists;
gps_ekf: the GPS alone). localization.launch.py includes this file with its own
arguments, so ekf_global starts exactly as before; the parts keeper (step 3) can start it
alone. Its configuration files and their order are localization.launch.py's description.

  /vehicle/odom, /sensors/imu/data, /localization/gps/odom_ekf, /localization/gps/heading
  (/localization/ndt/pose with ndt_ekf; /localization/pose_check/* with pose_source:=ndt;
  /localization/lane/pose with lane_pose), /control/cmd_vel
      ──> ekf_global ──> /localization/odom/global, TF map -> odom

Only with gps:=true and global_ekf:=true; ndt_ekf here is true or false (the launches
decide auto). ndt_gate:=wide (a challenger, 6 Dec): NDT's fits refused only past 20 sigma,
not 5 (config/ekf_global_ndt_wide.yaml on top; only where NDT feeds the filter).
"""

import os

from aav_description import vehicle
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import yaml

POSE_SOURCES = ('gps', 'ndt')
NDT_GATES = ('narrow', 'wide')
EKF_CONTROL_SERVICES = ('set_pose', 'enable', 'reset', 'toggle')


def pose_source(context):
    """Return pose_source:= checked: gps (today's) or ndt (NDT leads, TODO 210)."""
    source = LaunchConfiguration('pose_source').perform(context).strip().lower()
    if source not in POSE_SOURCES:
        raise ValueError(f'pose_source:={source}: use {" or ".join(POSE_SOURCES)}')
    return source


def ndt_gate(context):
    """Return ndt_gate:= checked: narrow (today's 5 sigma) or wide (20, a challenger)."""
    gate = LaunchConfiguration('ndt_gate').perform(context).strip().lower() or 'narrow'
    if gate not in NDT_GATES:
        raise ValueError(f'ndt_gate:={gate}: use {" or ".join(NDT_GATES)}')
    return gate


def lane_pose_params(path, index):
    """Return ekf_global_lane.yaml's parameters, its pose0 renamed pose<index>."""
    with open(path) as f:
        params = yaml.safe_load(f)['ekf_global']['ros__parameters']
    return {(f'pose{index}' + k[len('pose0'):] if k.startswith('pose0') else k): v
            for k, v in params.items()}


def start_covariance(covariance, yaw_sigma):
    """Return ekf_global.yaml's start covariance with the yaw's set to yaw_sigma (rad)."""
    out = [float(v) for v in covariance]
    out[5] = float(yaw_sigma) ** 2
    return out


def start_doubt(context):
    """Return the start covariance for start_yaw_sigma:= (rad), or nothing: the file's."""
    sigma = LaunchConfiguration('start_yaw_sigma').perform(context).strip()
    if not sigma:
        return {}
    if not 0.0 < float(sigma) <= 3.2:
        raise ValueError(f'start_yaw_sigma:={sigma}: a heading doubt in rad, above 0')
    path = os.path.join(FindPackageShare('aav_localization').perform(context), 'config',
                        'ekf_global.yaml')
    with open(path) as f:
        params = yaml.safe_load(f)['ekf_global']['ros__parameters']
    return {'initial_estimate_covariance': start_covariance(
        params['initial_estimate_covariance'], sigma)}


def global_ekf(context):
    x, y, yaw = (float(LaunchConfiguration(n).perform(context))
                 for n in ('start_x', 'start_y', 'start_yaw'))
    config = PathJoinSubstitution([FindPackageShare('aav_localization'), 'config'])
    initial_state = [x, y, 0.0, 0.0, 0.0, yaw] + [0.0] * 9
    start = start_doubt(context)
    files = [PathJoinSubstitution([config, 'ekf_global.yaml'])]
    leads = pose_source(context) == 'ndt'
    ndt = LaunchConfiguration('ndt_ekf').perform(context).lower() == 'true' or leads
    if ndt:
        files.append(PathJoinSubstitution([config, 'ekf_global_ndt.yaml']))
    if leads:
        # NDT's pose and the GPS's, both through pose_check (TODO 210).
        files.append(PathJoinSubstitution([config, 'ekf_global_ndt_leads.yaml']))
    if ndt_gate(context) == 'wide' and ndt:
        # NDT's gate at 20 sigma, not 5: back at once after the GPS drifted (6 Dec).
        files.append(PathJoinSubstitution([config, 'ekf_global_ndt_wide.yaml']))
    if LaunchConfiguration('lane_pose').perform(context).lower() == 'true':
        # robot_localization reads pose0, pose1... in order: after NDT's, the lane's is pose1.
        files.append(lane_pose_params(
            os.path.join(FindPackageShare('aav_localization').perform(context), 'config',
                         'ekf_global_lane.yaml'), 1 if ndt else 0))
    return [Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_global',
        parameters=files + [vehicle.ekf_control_params(vehicle.load()),
                            {'initial_state': initial_state, **start,
                             'use_sim_time': LaunchConfiguration('use_sim_time')}],
        # Its services under its own name, so they don't collide with ekf_local's.
        remappings=([('odometry/filtered', '/localization/odom/global'),
                     ('cmd_vel', vehicle.EKF_CONTROL_TOPIC)]
                    + [(s, f'ekf_global/{s}') for s in EKF_CONTROL_SERVICES]),
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('gps'), "' == 'true' and '",
            LaunchConfiguration('global_ekf'), "' == 'true'"])),
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gps', default_value='true'),
        DeclareLaunchArgument('global_ekf', default_value='true'),
        DeclareLaunchArgument('ndt_ekf', default_value='false',
                              description="ekf_global also takes NDT's pose"),
        DeclareLaunchArgument('pose_source', default_value='gps',
                              description="gps (today's) or ndt: NDT leads, the GPS checks"),
        DeclareLaunchArgument('ndt_gate', default_value='narrow',
                              description="narrow (today's: NDT refused past 5 sigma) or "
                                          'wide (20 sigma, a challenger)'),
        DeclareLaunchArgument('lane_pose', default_value='false',
                              description='ekf_global also takes the lane pose'),
        DeclareLaunchArgument('start_x', default_value='0.0'),
        DeclareLaunchArgument('start_y', default_value='0.0'),
        DeclareLaunchArgument('start_yaw', default_value='0.0'),
        DeclareLaunchArgument('start_yaw_sigma', default_value='',
                              description="the start heading's doubt, rad (1 sigma): "
                                          "empty, the file's 0.32; 0.05 for a start known "
                                          'to 3 degrees'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=global_ekf),
    ])
