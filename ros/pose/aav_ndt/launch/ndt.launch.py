"""
NDT on a saved lidar map (aav_ndt, Rust): the node ndt, a trial. Never TF.

  ros2 launch aav_ndt ndt.launch.py [ndt_map:=maps/ndt/test_lot.pcd] [ndt_x:=0.0]
      [ndt_y:=0.0] [ndt_yaw:=0.0] [ndt_from_global:=false] [ndt_chunks:=]
      [ndt_cubes:=pcd] [use_sim_time:=false]

The arguments start with ndt_: included launch files share their arguments, and sim's
own map and start_y mean other things (aav_bringup README).

ndt_map     the PCD file (pixi run ndt-map drive makes the test lot's); a relative path is
            from the folder the launch starts in (pixi starts it in the repo). Refused if
            it isn't there
ndt_x, ndt_y, ndt_yaw  where it starts, map frame (m, rad); sim.launch.py ndt:=true
            passes the car's start, as AMCL's
ndt_from_global  take ekf_global's pose instead (the car)
ndt_chunks  a folder of the map in 64 m chunks (ndt-chunks writes it; chunks.yaml beside
            it): only the 3 x 3 round the car is held, rebuilt as it drives (TODO 175).
            Empty (the default): the whole ndt_map, built once. The link
            maps/campus/chunks is resolved here, once (the map joiner): the node keeps
            the real folder, and a folder that is not approved is refused. With
            ndt_chunks, ndt_map may be empty
ndt_site    sim (the default: ndt.yaml as it is) or car (car.launch.py): the ground found
            square by square, a fit never called better than 7 cm
ndt_cubes   where the cubes come from: pcd (the default: the chunks' points) or voxels (a
            challenger, 15 Dec: the one voxel map's voxels/ layer beside the chunks, its
            levels 3-5, made by voxel-bake; docs/trials.md). voxels needs ndt_chunks

The lidar's mount (lidar_link) and the car's box (vehicle.self_box) come from aav_description's
vehicle.yaml; the rest from config/ndt.yaml. Topics: docs/interfaces.yaml
(/localization/ndt/*).
"""

import os

from aav_description import tiles_link, vehicle
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import yaml

MAP = os.path.join('maps', 'ndt', 'test_lot.pcd')


def car_parameters(v):
    """
    Return the node's parameters that come from vehicle.yaml: the mount and the car's box.

    The box is vehicle.self_box: the body and every sensor on it, 15 cm wider all round, so
    the lidar's noise can't put the car's own roof or cameras into the scan (30 Oct).
    """
    lidar = v['sensors']['lidar_link']
    box = vehicle.self_box(v)
    return {
        'lidar_xyz': [float(x) for x in lidar['xyz']],
        'lidar_rpy': [float(x) for x in lidar['rpy']],
        'body_min': [float(x) for x in box['min']],
        'body_max': [float(x) for x in box['max']],
    }


def map_path(given, chunks=''):
    """Return the map file's absolute path; refuse one that isn't there ('' with chunks)."""
    if chunks and not given.strip():
        return ''
    path = os.path.abspath(os.path.expanduser(given))
    if not os.path.isfile(path):
        raise ValueError(f"ndt_map:={given}: no such file. Make the test lot's with "
                         '`pixi run ndt-map drive` (docs/designs/2026-10-29_ndt.md)')
    return path


def chunks_path(given):
    """Return the chunk folder's absolute path ('' for none); refuse one without its grid."""
    if not given:
        return ''
    path = os.path.abspath(os.path.expanduser(given))
    if not os.path.isfile(os.path.join(os.path.dirname(path), 'chunks.yaml')):
        raise ValueError(f'ndt_chunks:={given}: no chunks.yaml beside it. Make the chunks '
                         'with pixi run campus')
    # The link resolved once (the map joiner): refused if it names an unapproved folder.
    return str(tiles_link.resolve_tiles_path(path))


NDT_CUBES = ('pcd', 'voxels')

# What the real car needs in place of ndt.yaml's numbers, which were fitted in simulators
# (the audit's A19): the ground found square by square, and no fit called better than 7 cm
# (1 sigma) until that is fitted on real bags. The poor-fit floor (min_score_per_point)
# stays the simulator's until the lot is measured: pose_check's comparison with the GPS
# is what catches a wrong fit meanwhile.
SITES = {'sim': {}, 'car': {'ground': 'lowest', 'variance_floor_xy': 0.005}}


def cubes_from(given, chunks):
    """Return ndt_cubes:= checked: pcd, or voxels with the voxels/ layer beside the chunks."""
    text = given.strip().lower() or 'pcd'
    if text not in NDT_CUBES:
        raise ValueError(f"ndt_cubes:={given}: pcd (the chunks' points) or voxels")
    if text == 'voxels':
        layer = os.path.join(os.path.dirname(chunks), 'voxels') if chunks else ''
        if not layer or not os.path.isdir(layer):
            raise ValueError('ndt_cubes:=voxels needs ndt_chunks with a voxels/ folder beside '
                             'it: cargo run --release -p voxel-place --bin voxel-bake -- '
                             'maps/campus/chunks 3 (in ros/perception/aav_voxel_map)')
    return text


def nodes(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    share = FindPackageShare('aav_ndt').perform(context)
    start = {'start_x': float(arg('ndt_x')), 'start_y': float(arg('ndt_y')),
             'start_yaw': float(arg('ndt_yaw')),
             'start_from_global': arg('ndt_from_global').lower() == 'true'}
    settings = os.path.join(share, 'config', 'ndt.yaml')
    if arg('ndt_site') not in SITES:
        raise ValueError(f"ndt_site:={arg('ndt_site')}: use {' or '.join(SITES)}")
    site = SITES[arg('ndt_site')]
    if arg('ndt_min_score') or arg('ndt_min_height') or site:
        # Not by adding it to the list below: rclrs lets the file's `ndt:` section beat a
        # later dictionary's wildcard, so NDT would quietly keep the file's number (5 Nov).
        with open(settings) as file:
            settings = {**yaml.safe_load(file)['ndt']['ros__parameters'], **site}
        if arg('ndt_min_score'):
            settings['min_score_per_point'] = float(arg('ndt_min_score'))
        if arg('ndt_min_height'):
            settings['min_height'] = float(arg('ndt_min_height'))
    return [Node(package='aav_ndt', executable='ndt', name='ndt', namespace='/', output='screen',
                 parameters=[settings,
                             car_parameters(vehicle.load()), start,
                             {'map': map_path(arg('ndt_map'), arg('ndt_chunks')),
                              'map_chunks': chunks_path(arg('ndt_chunks')),
                              'cubes_from': cubes_from(arg('ndt_cubes'),
                                                       chunks_path(arg('ndt_chunks'))),
                              'use_sim_time': arg('use_sim_time').lower() == 'true'}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('ndt_map', default_value=MAP,
                              description='the PCD map (pixi run ndt-map drive)'),
        DeclareLaunchArgument('ndt_x', default_value='0.0', description='m, map frame'),
        DeclareLaunchArgument('ndt_y', default_value='0.0', description='m, map frame'),
        DeclareLaunchArgument('ndt_yaw', default_value='0.0', description='rad, map frame'),
        DeclareLaunchArgument('ndt_from_global', default_value='false',
                              description="start from ekf_global's pose (the car)"),
        DeclareLaunchArgument('ndt_min_score', default_value='',
                              description="below this a fit is poor (empty: ndt.yaml's). It "
                                          'depends on the place: measure it there'),
        DeclareLaunchArgument('ndt_min_height', default_value='',
                              description='m above the ground: what NDT ignores below (empty: '
                                          "ndt.yaml's)"),
        DeclareLaunchArgument('ndt_site', default_value='sim',
                              description="car: the real car's ground and spread (SITES)"),
        DeclareLaunchArgument('ndt_chunks', default_value='',
                              description='a folder of the map in chunks (empty: the whole '
                                          'ndt_map)'),
        DeclareLaunchArgument('ndt_cubes', default_value='pcd',
                              description="pcd: the cubes from the chunks' points; voxels: "
                                          'from the voxels/ layer beside them (a challenger)'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=nodes),
    ])
