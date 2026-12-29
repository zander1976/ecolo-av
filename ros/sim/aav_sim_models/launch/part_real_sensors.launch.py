"""
Real sensors on a virtual car: a real lidar and a real camera on this computer, no real car.

  ros2 launch aav_bringup sim.launch.py lidar:=real cameras:=real     (includes this file)
      [real_lidar_ip:=192.168.1.201] [real_lidar_port:=2368] [real_lidar_height:=1.0]
      [real_from:=0.8] [real_to:=6.0] [real_width:=3.0]
      [real_camera:=0] [real_camera_view:=1.2]

Stand in front of the lidar, and you stand in front of the virtual car (Ben, 28 Dec). The
virtual world stays round it: Ravensim's own lidar and picture go through these two nodes.

  lidar   the stock velodyne driver (aav_sensors) -> /vehicle/sim/real/lidar/points
          real_lidar (aav_sim_nodes): Ravensim's scan, with what is in a box in front of the
          real lidar added, and what that hides taken out -> /sensors/lidar/points
  camera  image_publisher (stock): a camera's number (a MacBook's own is 0, a USB one 1 or
          more), or a picture or video file -> /vehicle/sim/real/camera/front_left/image_raw
          real_camera (aav_sim_nodes): that picture through the virtual camera's lens
          -> /sensors/camera/front_left/image_raw

The box (m ahead of the lidar, and across) keeps the room's walls out: they would shut the
car in. The real sensors stay where they are while the virtual car drives, so what stands in
front of them moves along with it: good for "does it stop for me", not for steering round.

Everything here ends at a simulator: the output mux's target is sim, so nothing can reach a
real car. The lidar's packets are UDP, not ROS: they arrive with ROS on this computer only.
"""

from aav_description import vehicle
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

REAL_LIDAR = '/vehicle/sim/real/lidar/points'
REAL_CAMERA = '/vehicle/sim/real/camera/front_left'


def number(context, name):
    """Return the argument as a number; ValueError names it."""
    text = context.launch_configurations[name]
    try:
        return float(text)
    except ValueError:
        raise ValueError(f'{name}:={text}: a number') from None


def lidar(context):
    """Return the real lidar's driver, and the node that puts its points on the car."""
    mount = vehicle.load()['sensors']['lidar_link']
    arg = context.launch_configurations
    return [
        # In a group of its own: gps:=false and the rest must not reach the car's own launch.
        GroupAction([IncludeLaunchDescription(
            f"{get_package_share_directory('aav_sensors')}/launch/sensors.launch.py",
            launch_arguments={'imu': 'false', 'gps': 'false', 'radar': 'false',
                              'battery': 'false', 'rtk': 'false', 'lidar': 'true',
                              'lidar_ip': arg['real_lidar_ip'],
                              'lidar_port': arg['real_lidar_port'],
                              'lidar_points': REAL_LIDAR,
                              'use_sim_time': 'false'}.items())]),
        Node(package='aav_sim_nodes', executable='real_lidar', name='real_lidar',
             namespace='/', output='screen',
             parameters=[{'lidar_xyz': [float(v) for v in mount['xyz']],
                          'lidar_rpy': [float(v) for v in mount['rpy']],
                          'height': number(context, 'real_lidar_height'),
                          'from': number(context, 'real_from'),
                          'to': number(context, 'real_to'),
                          'width': number(context, 'real_width'),
                          'use_sim_time': True}]),
    ]


def camera(context):
    """Return the real camera's driver, and the node that puts its picture on the car."""
    try:
        get_package_share_directory('image_publisher')
    except PackageNotFoundError:
        raise ValueError('cameras:=real: image_publisher is not installed here '
                         '(ros-jazzy-image-publisher)') from None
    view = number(context, 'real_camera_view')
    return [
        Node(package='image_publisher', executable='image_publisher_node',
             name='real_camera_driver', output='screen',
             # A string always: '0' would be read as a number, which the node refuses.
             parameters=[{'filename': ParameterValue(
                              context.launch_configurations['real_camera'], value_type=str),
                          'frame_id': 'camera_left_link', 'publish_rate': 10.0,
                          'field_of_view': view, 'use_sim_time': False}],
             remappings=[('image_raw', f'{REAL_CAMERA}/image_raw'),
                         ('camera_info', f'{REAL_CAMERA}/camera_info')]),
        Node(package='aav_sim_nodes', executable='real_camera', name='real_camera',
             namespace='/', output='screen',
             parameters=[{'view': view, 'use_sim_time': True}]),
    ]


def parts(context):
    on = {name: context.launch_configurations[name].strip().lower() == 'true'
          for name in ('real_lidar_on', 'real_camera_on')}
    return ((lidar(context) if on['real_lidar_on'] else [])
            + (camera(context) if on['real_camera_on'] else []))


# Declared by sim.launch.py too, which passes them on.
ARGUMENTS = {
    'real_lidar_ip': ('192.168.1.201', "with lidar:=real, the Velodyne's address (127.0.0.1 "
                                       'for tools/fake_vlp16.py)'),
    'real_lidar_port': ('2368', 'the UDP port it sends to (fake_vlp16.py: 2369)'),
    'real_lidar_height': ('1.0', 'm: the real lidar above the floor. Measure it'),
    'real_from': ('0.8', 'm ahead of the real lidar: nearer does not count'),
    'real_to': ('6.0', 'm ahead of the real lidar: farther (the wall) does not count'),
    'real_width': ('3.0', 'm across, half each side: wider does not count'),
    'real_camera': ('0', "with cameras:=real, a camera's number (a MacBook's own is 0), or a "
                         'picture or video file'),
    'real_camera_view': ('1.2', "the real camera's view across, rad (a guess: a common "
                                'webcam)'),
}


def declare():
    """Return the real sensors' arguments, declared with their defaults."""
    return [DeclareLaunchArgument(name, default_value=default, description=text)
            for name, (default, text) in ARGUMENTS.items()]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('real_lidar_on', default_value='false',
                              description='start the real lidar'),
        DeclareLaunchArgument('real_camera_on', default_value='false',
                              description='start the real camera'),
        *declare(),
        OpaqueFunction(function=parts),
    ])
