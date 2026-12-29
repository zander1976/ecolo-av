"""
Share a real camera or lidar plugged into this computer, for virtual cars anywhere.

  ros2 launch aav_sim_models share_sensor.launch.py computer:=lab_mac sensor:=camera
      [camera:=0] [lidar_ip:=192.168.1.201] [lidar_port:=2368]

The Garage starts it, on the world domain (101), when a person shares the sensor there; it is
never part of a car. A virtual car takes it with cameras:=from/lab_mac (sim.launch.py).

  camera  image_publisher (stock): a camera's number, or a picture or video file
          -> /world/sensors/<computer>/camera/image_raw, and .../compressed, its JPEGs:
          the only one that crosses the network
  lidar   the stock velodyne driver -> /world/sensors/<computer>/lidar/points

**A shared camera is seen by whoever is on that network and asks**: nothing is locked. So it
is off until a person picks it, and first on this computer only.
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def camera(there, arg):
    """Return the stock camera driver, its topics under `there`."""
    return [Node(package='image_publisher', executable='image_publisher_node',
                 name='camera_driver', namespace=there, output='screen',
                 # A string always: '0' would be read as a number, which the node refuses.
                 parameters=[{'filename': ParameterValue(arg['camera'], value_type=str),
                              'frame_id': 'camera_left_link', 'publish_rate': 10.0,
                              'use_sim_time': False}],
                 remappings=[('image_raw', 'camera/image_raw'),
                             ('camera_info', 'camera/camera_info')])]


def lidar(there, arg):
    """Return the stock lidar driver's two nodes, set as the car's (sensors.launch.py)."""
    calibration = (f"{get_package_share_directory('velodyne_pointcloud')}/params/VLP16db.yaml")
    packets = ('velodyne_packets', 'lidar/packets')
    return [
        Node(package='velodyne_driver', executable='velodyne_driver_node', name='lidar_driver',
             namespace=there, output='screen',
             parameters=[{'device_ip': arg['lidar_ip'], 'port': int(arg['lidar_port']),
                          'model': 'VLP16', 'rpm': 600.0, 'frame_id': 'lidar_link',
                          'gps_time': False}],
             remappings=[packets]),
        Node(package='velodyne_pointcloud', executable='velodyne_transform_node',
             name='lidar_cloud', namespace=there, output='screen',
             parameters=[{'calibration': calibration, 'model': 'VLP16', 'min_range': 0.9,
                          'max_range': 100.0, 'organize_cloud': False,
                          'fixed_frame': '', 'target_frame': ''}],
             remappings=[packets, ('velodyne_points', 'lidar/points')]),
    ]


SENSORS = {'camera': camera, 'lidar': lidar}


def setup(context):
    arg = context.launch_configurations
    if arg['sensor'] not in SENSORS:
        raise ValueError(f"sensor:={arg['sensor']}: camera or lidar")
    return SENSORS[arg['sensor']](f"/world/sensors/{arg['computer']}", arg)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('computer', description="this computer's name: letters, digits, _"),
        DeclareLaunchArgument('sensor', description='camera or lidar'),
        DeclareLaunchArgument('camera', default_value='0',
                              description="a camera's number, or a picture or video file"),
        DeclareLaunchArgument('lidar_ip', default_value='192.168.1.201',
                              description="the Velodyne's address"),
        DeclareLaunchArgument('lidar_port', default_value='2368',
                              description='the UDP port it sends to'),
        OpaqueFunction(function=setup),
    ])
