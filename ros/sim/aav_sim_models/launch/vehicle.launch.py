"""
One virtual vehicle that is not our car, from its vehicle file (RavenBody, level B).

    ros2 launch aav_sim_models vehicle.launch.py car_file:=<file> [world:=road]
        [start_x:=0 start_y:=0 start_yaw:=0] [real_time_factor:=1.0]
        [mission:='takeoff 3; hold 2; goto 10 5; land'] [world_peer:=false] [name:=]
        [eyes:=false] [people:=false] [land:=false near_x:= near_y:=]
        [wind:=0,0,0 gusts:=0]

The vehicle file (`aav_description` `car_file.py`) names the body and its physics:
`body: {urdf: rover.urdf}` with `physics: diff_drive` (step 7; `pixi run robot`), or
`body: {urdf: quad.urdf}` with `physics: drone` (step 8; `pixi run drone`). Ravensim then
runs that body in the world: its outline and sensors from the URDF, and it takes a
TwistStamped on `/control/sim/cmd_vel` (`docs/join-the-world.md`, level B), stopping 0.2 s
after the last one (a drone hovers). A drone flies its `mission` first, if given. Our own
car (`physics: car_model`) is `sim.launch.py`'s, with the whole stack; this file refuses it.

The vehicle runs in its own namespace, its name's (`rover-1` -> `/rover_1`, `bodies.namespace`;
`name:=` another): Ravensim's streams as `/rover_1/vehicle/sim/truth`, `odom`, `imu`... A
robot (`diff_drive`) also gets the car's sensor nodes and its TF tree (0.8, PQ6's first
part): its lidar on `/rover_1/sensors/lidar/points` (`lidar_link`), its IMU through
`sim_imu` on `/rover_1/sensors/imu/data_raw` (`imu_link`), and on `/rover_1/tf` and
`/rover_1/tf_static` (remapped from `/tf`, so each vehicle has a tree of its own) odom ->
its URDF's root (Ravensim, from the wheels' odometry) and every link below it
(`robot_state_publisher`, its wheels by `/rover_1/joint_states`). The command stays
`/control/sim/cmd_vel` (level B) and the clock `/clock`.

With `world_peer:=true` the vehicle joins the peer-to-peer world (domain 101, this computer
only): `aav_peer` `world_link` with `car_kind` drone or robot shares its body, height too,
so the world sim (`pixi run world`) and every virtual car see it.

A drone with a `cameras.yaml` beside its vehicle file has eyes (29 Dec): `eyes:=true` draws
its downward camera (`/drone_1/sensors/camera/down/...`) and starts `drone_eyes`, which says
where the landing marker is (`/drone_1/perception/marker`) and, with `people:=true` (the
car's own detector on that camera), where people are (`/drone_1/world/people`). `land:=true`
starts the eyes and `drone_land`: it flies the drone onto the marker, looking for it round
`near_x`, `near_y` (empty: where it stands). It has the commands, so no `mission` with it.

Starts      in the vehicle's namespace: aav_simulator simulator (physics, urdf, mission,
            world, start; publish_tf for a robot); a robot's robot_state_publisher (its
            URDF) and aav_sim_nodes sim_imu (if its URDF has an IMU);
            aav_peer world_link (world_peer:=true);
            a drone's aav_sim_cameras, aav_drone drone_eyes (eyes:=true), aav_detector
            detector (people:=true), aav_drone drone_land (land:=true)
Run it only through `tools/ros.sh --local`: it publishes /clock.
"""

import os
import platform
import socket
import xml.etree.ElementTree as ET

from aav_description import car_file, world_map
from aav_sim_models import bodies, worlds
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROVER = os.path.join('robots', 'rover', 'rover.yaml')
# The world link's kind for each physics.
PEER_KIND = {'diff_drive': 'robot', 'drone': 'drone'}


def peer_nodes(context, car, urdf, physics, world, space):
    """
    Return aav_peer's world_link: this vehicle's body on the world domain, this computer only.

    With hints:=true its world_hints too: a drone tells the cars of the people it sees.
    """
    with open(urdf) as f:
        shape = bodies.outline(f.read())
    navsat = os.path.join(get_package_share_directory('aav_localization'), 'config',
                          'navsat.yaml')
    place = os.path.join(os.path.dirname(world), 'place.yaml')
    lat, lon = world_map.datum(navsat, place)
    name = LaunchConfiguration('name').perform(context) or car['name']
    computer = socket.gethostname().split('.')[0] or 'computer'
    world_name = os.path.splitext(os.path.basename(world))[0]
    truth = f'/{space}/vehicle/sim/truth'
    who = {'peer': f'{computer}/{name}', 'car_kind': PEER_KIND[physics], 'sim_time': True,
           'map_id': world_map.map_id(world_name, world_file=world),
           'datum_lat': lat, 'datum_lon': lon, 'world_range': 'LOCALHOST',
           'length': shape['length'], 'rear_overhang': shape['rear_overhang']}
    peers = [Node(package='aav_peer', executable='world_link', name='world_link',
                  output='screen',
                  parameters=[{**who, **shape, 'pose_topic': truth, 'whole_map': True,
                               'colour': car.get('colour', '#911eb4')}])]
    if LaunchConfiguration('hints').perform(context).lower() == 'true':
        if physics != 'drone':
            raise ValueError(f'{physics}: hints:=true is for a drone: a robot lists nothing')
        # Its list (drone_eyes) is on the map already: its own place isn't read.
        peers.append(Node(package='aav_peer', executable='world_hints', name='world_hints',
                          output='screen',
                          parameters=[{**who, 'things_topic': f'/{space}/world/people',
                                       'global_topic': ''}]))
    return peers


def drone_parts(context, path, world, models, space):
    """Return a drone's eyes and the program that lands it, those asked for."""
    def now(name):
        return LaunchConfiguration(name).perform(context)

    def on(name):
        return now(name).lower() == 'true'

    if not any(on(name) for name in ('eyes', 'people', 'land')):
        return []
    rig = os.path.join(os.path.dirname(os.path.realpath(path)), 'cameras.yaml')
    if not os.path.isfile(rig):
        raise ValueError(f'{path}: no cameras.yaml beside it, so it has no eyes')
    if on('land') and now('mission'):
        raise ValueError('land:=true flies the drone: no mission:= with it')
    parts = [ExecuteProcess(
        cmd=worlds.rig_cameras_command(worlds.repo_root(__file__), world, models, rig, space),
        name='sim_cameras', output='screen',
        additional_env=worlds.sim_cameras_env(os.environ, platform.system()) or None),
        # The detector always publishes the car's own name: this is another vehicle's domain.
        Node(package='aav_drone', executable='drone_eyes', name='drone_eyes', namespace=space,
             output='screen', parameters=[{'use_sim_time': True}],
             remappings=[('perception/detections', '/perception/detections')])]
    if on('people'):
        detector = os.path.join(get_package_share_directory('aav_detector'), 'launch',
                                'detector.launch.py')
        parts.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(detector),
            launch_arguments={'image': f'/{space}/sensors/camera/down/image_raw',
                              'publish_image': 'false', 'use_sim_time': 'true'}.items()))
    if on('land'):
        near = {name: float(now(name)) for name in ('near_x', 'near_y') if now(name)}
        parts.append(Node(package='aav_drone', executable='drone_land', name='drone_land',
                          namespace=space, output='screen',
                          parameters=[{'use_sim_time': True, **near}]))
    return parts


def nodes(context):
    share = get_package_share_directory('aav_sim_models')
    path = LaunchConfiguration('car_file').perform(context) or os.path.join(share, ROVER)
    car = car_file.load(path)
    physics = car.get('physics', 'car_model')
    if physics == 'car_model':
        raise ValueError(f'{path}: physics car_model is our car: start it with sim.launch.py')
    urdf = car_file.body_path(car, path)
    if urdf is None:
        raise ValueError(f'{path}: physics {physics} needs body: {{urdf: <file>}}')
    mission = LaunchConfiguration('mission').perform(context)
    if mission and physics != 'drone':
        raise ValueError(f'mission:={mission!r}: only a drone flies a mission')
    world = worlds.world_file(share, LaunchConfiguration('world').perform(context))
    models = [os.path.join(share, 'models')] + [
        p for p in os.environ.get('GZ_SIM_RESOURCE_PATH', '').split(os.pathsep) if p]
    number = {k: float(LaunchConfiguration(k).perform(context))
              for k in ('start_x', 'start_y', 'start_yaw', 'real_time_factor')}
    if physics == 'drone':
        air = [float(v) for v in LaunchConfiguration('wind').perform(context).split(',')]
        if len(air) != 3:
            raise ValueError('wind:= three numbers, m/s: x,y,up')
        number.update(wind=air, gusts=float(LaunchConfiguration('gusts').perform(context)))
    space = bodies.namespace(LaunchConfiguration('name').perform(context) or car['name'])
    robot = physics == 'diff_drive'
    started = [Node(package='aav_simulator', executable='simulator', name='simulator',
                    namespace=space, output='screen',
                    parameters=[{'world': world, 'models': ':'.join(models),
                                 'physics': physics, 'urdf': urdf, 'mission': mission,
                                 'publish_tf': robot, **number}])]
    if robot:
        started += robot_parts(urdf, space)
    if physics == 'drone':
        started += drone_parts(context, path, world, models, space)
    if LaunchConfiguration('world_peer').perform(context).lower() == 'true':
        started.extend(peer_nodes(context, car, urdf, physics, world, space))
    return started


def robot_parts(urdf, space):
    """
    Return a robot's sensor nodes and TF tree, in its namespace, as our car's (0.8).

    robot_state_publisher draws its URDF's links on its own tf (the wheels from Ravensim's
    joint_states); sim_imu turns Ravensim's IMU into the car's `sensors/imu/data_raw`. Its
    lidar needs no node: Ravensim publishes `sensors/lidar/points` itself, as for the car.
    """
    with open(urdf) as f:
        description = f.read()
    own_tree = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    parts = [Node(package='robot_state_publisher', executable='robot_state_publisher',
                  name='robot_state_publisher', namespace=space, output='screen',
                  remappings=own_tree,
                  parameters=[{'robot_description': description, 'use_sim_time': True}])]
    if any(sensor.get('type') == 'imu' for sensor in ET.fromstring(description).iter('sensor')):
        parts.append(Node(package='aav_sim_nodes', executable='sim_imu', name='sim_imu',
                          namespace=space, output='screen',
                          parameters=[{'use_sim_time': True}]))
    return parts


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('car_file', default_value='',
                              description="a vehicle file (default: the sample rover's)"),
        DeclareLaunchArgument('world', default_value='road'),
        DeclareLaunchArgument('start_x', default_value='0.0'),
        DeclareLaunchArgument('start_y', default_value='0.0'),
        DeclareLaunchArgument('start_yaw', default_value='0.0'),
        DeclareLaunchArgument('real_time_factor', default_value='1.0'),
        DeclareLaunchArgument('mission', default_value='',
                              description="a drone's: 'takeoff 3; hold 2; goto 10 5; land'"),
        DeclareLaunchArgument('wind', default_value='0.0,0.0,0.0',
                              description="a drone's air: x,y,up in m/s (map)"),
        DeclareLaunchArgument('gusts', default_value='0.0',
                              description="a drone's: gusts round the wind, m/s"),
        DeclareLaunchArgument('eyes', default_value='false',
                              description="a drone's downward camera, and what it sees"),
        DeclareLaunchArgument('people', default_value='false',
                              description="the car's detector on that camera"),
        DeclareLaunchArgument('land', default_value='false',
                              description='land the drone on the marker it sees'),
        DeclareLaunchArgument('near_x', default_value='',
                              description='m, map: where the marker is, roughly'),
        DeclareLaunchArgument('near_y', default_value=''),
        DeclareLaunchArgument('hints', default_value='false',
                              description='with world_peer: a drone tells the others what '
                                          'its eyes see (people:=true)'),
        DeclareLaunchArgument('world_peer', default_value='false',
                              description='share its body on the world domain (101, '
                              'this computer only)'),
        DeclareLaunchArgument('name', default_value='',
                              description="the peer's name (default: the vehicle file's)"),
        OpaqueFunction(function=nodes),
    ])
