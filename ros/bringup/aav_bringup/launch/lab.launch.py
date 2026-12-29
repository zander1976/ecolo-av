"""
The Lab on one computer (a Mac): the car's real lidar and a camera, the Lab page, no car.

  ros2 launch aav_bringup lab.launch.py [lidar_ip:=192.168.1.201] [lidar_port:=2368]
      [camera:=none] [camera_fov:=1.2] [lab:=maps/scenes/lab] [port:=8780]
      [model:=]
  pixi run lab-mac                       (the same, on this computer only: the lidar alone)
  pixi run lab-mac camera:=1             (and the USB camera: on a MacBook, 0 is its own)

For the bench before the Orin runs our stack (Ben, 15 Dec): the Velodyne on this
computer's Ethernet, a USB camera on its USB, the car standing still. docs/lab-on-the-mac.md.

What it starts:

  description     robot_state_publisher: the car's frames (vehicle.yaml)
  fixed pose      static map -> odom -> base_link, all zero, and /localization/odom/local
                  at rest (10 Hz): the car stands still, nothing moves it
  lidar           the stock velodyne driver (aav_sensors sensors.launch.py lidar:=true):
                  UDP from lidar_ip on lidar_port -> /sensors/lidar/points
  lidar group     aav_lidar_group with voxels and things: the cubes
                  (/perception/voxels/cubes) and the things (/world/things), the baked
                  room (lab's scene.yaml) dropped; with a camera, names on (things_names)
  voxel map       aav_voxel_map (where it is built): the Monitor's SHOW VOXEL MAP, the
                  baked room's voxels (lab's voxels/, from a bake before this start) as
                  its background
  camera          image_publisher (stock), only with camera:=. A camera's number (a
                  MacBook's own camera is 0, a USB one 1 or more; macOS asks once for
                  the Terminal's camera permission), or a picture or video file ->
                  /sensors/camera/front_left/image_raw and camera_info (a pinhole lens
                  of camera_fov rad across: a guess, not a calibration), frame
                  camera_left_link. none (the default): no camera opens, no detector
  detector        RF-DETR (aav_detector, Rust, Core ML on a Mac) on that picture ->
                  /perception/detections
  web             aav_web with --lab: the Places tab's Lab (record, bake, Monitor) and the
                  Tests tab's Bench, on http://localhost:<port>

No actuators, no ESP32, no spine, no twist_mux: nothing here can move a car. The Lab's
pedal and steering cards stay off (no --stands, no --esp32).

Discovery: run it through tools/ros.sh --local (pixi run lab-mac). The lidar's UDP is not
ROS, so it still arrives from the Ethernet.
"""

import atexit
import json
import os
import tempfile

from aav_description import vehicle
from aav_lidar.scan import body_box
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
import yaml

# The camera's place on the car and its topic: the front left camera's (camera_stream's
# FRAMES), so the things node's names put the box where the camera is.
CAMERA = 'front_left'
CAMERA_FRAME = 'camera_left_link'
NO_CAMERA = ('', 'none', 'off', 'false')
# The car at rest, for the Lab's Monitor and anything that asks how fast it goes.
AT_REST = ('{header: {frame_id: odom}, child_frame_id: base_link, '
           'pose: {pose: {orientation: {w: 1.0}}}}')


def share(package):
    return FindPackageShare(package).find(package)


def include(package, launch_file, **args):
    return IncludeLaunchDescription(
        os.path.join(share(package), 'launch', launch_file),
        launch_arguments={k: str(v) for k, v in args.items()}.items())


def installed(package):
    """Return whether a package is here (aav_hud and image_publisher are not on the car)."""
    try:
        get_package_share_directory(package)
    except PackageNotFoundError:
        return False
    return True


def camera_on(camera):
    """Return whether the camera argument names a camera (a number or a file)."""
    return camera.strip().lower() not in NO_CAMERA


def lab_dir(lab):
    """Return the Lab's scene folder, absolute (relative to where the launch started)."""
    return os.path.abspath(os.path.expanduser(lab.strip() or 'maps/scenes/lab'))


def camera_parameters(camera, fov):
    """Return image_publisher's parameters for a camera's number or a file."""
    # A string always: '0' would be read as a number, which the node refuses.
    return {'filename': ParameterValue(camera, value_type=str), 'frame_id': CAMERA_FRAME,
            'publish_rate': 10.0, 'field_of_view': float(fov)}


def group_blocks(cfg, scene, names, baked=False):
    """
    Return the lidar group's parameter file's blocks: voxels and things, as navigation has them.

    cfg: vehicle.load(); scene: the baked scene file; names: the camera names the things;
    baked: the voxel map has the room's baked voxels as background, so things takes only
    the cubes not on them (/perception/voxel_map/new: the one voxel map's design).
    """
    low, high = vehicle.obstacle_heights(cfg['vehicle'])
    lidar = cfg['sensors']['lidar_link']
    with open(os.path.join(share('aav_things'), 'config', 'things.yaml')) as f:
        things = dict((yaml.safe_load(f).get('things') or {}).get('ros__parameters') or {})
    things.update({'radar': False, 'background': False, 'names': names,
                   'background_scene': scene, 'use_sim_time': False,
                   'cubes_from': 'voxel_map' if baked else 'voxels'})
    voxels = {'size': 0.25, 'min_height': float(low), 'max_height': float(high),
              'range_max': 30.0, 'use_sim_time': False,
              'lidar_xyz': [float(x) for x in lidar['xyz']],
              'lidar_rpy': [float(x) for x in lidar['rpy']],
              'body': [float(x) for x in body_box(vehicle.footprint_points(cfg['vehicle']))]}
    # Through JSON: no shared lists, so no YAML aliases (rcl's parser refuses them).
    return json.loads(json.dumps({'/voxels': {'ros__parameters': voxels},
                                  '/things': {'ros__parameters': things}}))


def group_file(blocks):
    """Write the lidar group's parameter file; return its path (removed when launch ends)."""
    out = tempfile.NamedTemporaryFile('w', prefix='lab_group_', suffix='.yaml', delete=False)
    with out:
        yaml.safe_dump(blocks, out)
    atexit.register(os.remove, out.name)
    return out.name


def parts(context):
    arg = context.launch_configurations.get
    camera = arg('camera', 'none').strip()
    with_camera = camera_on(camera)
    lab = lab_dir(arg('lab', ''))
    os.makedirs(lab, exist_ok=True)
    scene = os.path.join(lab, 'scene.yaml')
    actions = [
        include('aav_description', 'description.launch.py'),
        Node(package='tf2_ros', executable='static_transform_publisher', name='lab_map_odom',
             arguments=['--frame-id', 'map', '--child-frame-id', 'odom']),
        Node(package='tf2_ros', executable='static_transform_publisher', name='lab_odom_car',
             arguments=['--frame-id', 'odom', '--child-frame-id', 'base_link']),
        ExecuteProcess(cmd=['ros2', 'topic', 'pub', '-r', '10', '/localization/odom/local',
                            'nav_msgs/msg/Odometry', AT_REST], name='lab_at_rest',
                       output='log'),
        include('aav_sensors', 'sensors.launch.py', imu='false', gps='false', lidar='true',
                lidar_ip=arg('lidar_ip', ''), lidar_port=arg('lidar_port', '')),
    ]
    if with_camera and not installed('image_publisher'):
        actions.append(LogInfo(msg='camera: image_publisher is not installed here: no camera'))
        with_camera = False
    if with_camera:
        image = f'/sensors/camera/{CAMERA}/image_raw'
        actions += [
            Node(package='image_publisher', executable='image_publisher_node',
                 name=f'camera_{CAMERA}', output='screen',
                 parameters=[camera_parameters(camera, arg('camera_fov', '1.2'))],
                 remappings=[('image_raw', image),
                             ('camera_info', f'/sensors/camera/{CAMERA}/camera_info')]),
            include('aav_detector', 'detector.launch.py', image=image,
                    model=arg('model', ''),
                    labels='', confidence='0.5', publish_image='false'),
        ]
    baked = False
    if installed('aav_voxel_map'):
        # The one voxel map, for the Monitor's SHOW VOXEL MAP (/perception/voxel_map/lod).
        # With a room baked before this start, what is not on its voxels also goes to
        # /perception/voxel_map/new (the node reads them once: start again after a bake).
        voxels = os.path.join(lab, 'voxels')
        baked = os.path.isdir(voxels)
        actions.append(include('aav_voxel_map', 'voxel_map.launch.py',
                               background=voxels if os.path.isdir(voxels) else '',
                               background_frame='base_link'))
    out = group_file(group_blocks(vehicle.load(), scene, with_camera, baked))
    actions.append(Node(package='aav_lidar_group', executable='lidar_group', namespace='/',
                        output='screen', parameters=[out],
                        arguments=['--nodes', 'voxels,things']))
    if not installed('aav_hud'):
        return actions + [LogInfo(msg='web: aav_hud is not built here: no web page')]
    actions.append(include('aav_hud', 'web.launch.py', bind='127.0.0.1',
                           port=arg('port', '8780'), profile='car', esp32='', lab=lab,
                           stands='false', use_sim_time='false'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('lidar_ip', default_value='192.168.1.201',
                              description="the Velodyne's address: only its packets count "
                                          '(127.0.0.1 for tools/fake_vlp16.py)'),
        DeclareLaunchArgument('lidar_port', default_value='2368',
                              description='the UDP port it sends to (fake_vlp16.py: 2369)'),
        DeclareLaunchArgument('camera', default_value='none',
                              description="none (no camera), a camera's number (on a "
                                          'MacBook 0 is its own camera; a USB one is 1 or '
                                          'more), or a picture or video file'),
        DeclareLaunchArgument('camera_fov', default_value='1.2',
                              description="the camera's view across, rad (a guess: 1.2 rad "
                                          'is 69 degrees, a common webcam)'),
        DeclareLaunchArgument('lab', default_value='maps/scenes/lab',
                              description="the Lab's scene folder: scene.yaml, session.log"),
        DeclareLaunchArgument('port', default_value='8780',
                              description="the web page's port, on 127.0.0.1"),
        DeclareLaunchArgument('model', default_value='',
                              description='the detector model; empty: '
                                          'models/rf-detr-nano.onnx (the Rust one)'),
        OpaqueFunction(function=parts),
    ])
