"""
The car's door to the peer-to-peer world (docs/designs/2026-12-14_p2p-world.md).

  ros2 launch aav_peer world_peer.launch.py car_kind:=virtual|real [car_name:=]
      [colour:=] [world:=<world file>] [world_peers:=a,b] [accept:=c/d]
      [world_range:=SUBNET] [world_domain:=101] [sim_bodies:=true]

With sim_bodies, world_link passes on every body, near or far (whole_map): this Ravensim
is the whole map. Otherwise only those within 150 m of the car.

sim.launch.py and car.launch.py include this with world_peer:=true (off by default).

  world_link   the car's own body -> /world/bodies (domain 101); others' -> /world/virtual/bodies
  world_hints  what this car sees -> /world/hints (domain 101); what the others see and it
               doesn't -> /world/warnings, for the screens only (hints:=true)
  pad_link     the picked controller, /world/controllers/<computer>/joy -> /drivers/joy/joy
               (pads:=true, a virtual car only)
  sim_bodies   /world/virtual/bodies -> this car's Ravensim (a virtual car only)
  virtual_things  /world/virtual/bodies -> /safety/virtual/scan, /world/virtual/things,
               /world/virtual/markers, /system/virtual_things (virtual_things:=true)

The peer's name is '<computer>/<car_name>'. The body's size is vehicle.yaml's. The map's
datum is maps/campus/place.yaml's where it exists, else navsat.yaml's; its id is the world
file's name @ its hash (aav_description world_map.py).
"""

import os
import socket

from aav_description import vehicle, world_map
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGS = {
    'car_kind': ('virtual', 'virtual (pose from /vehicle/sim/truth, sim time) or real '
                 '(/localization/odom/global, wall time)'),
    'car_name': ('sim', "the car's name: the second half of the peer's name"),
    'colour': ('#3cb44b', 'the body colour on the screens'),
    'world': ('', 'the world file: its name and hash are the map id'),
    'world_peers': ('', "static peers for the world domain, comma-separated (the car file's "
                    'world.peers)'),
    'accept': ('', "who may add virtual things (the real car's world.accept)"),
    'world_range': ('SUBNET', "the world domain's discovery: SUBNET, or LOCALHOST for a test"),
    'world_domain': ('101', 'the world domain (a test may move it)'),
    'sim_bodies': ('true', 'place the others in this Ravensim (a virtual car only)'),
    'virtual_things': ('false', 'the others as virtual things into the stack (they only add '
                       'caution): virtual_things, the scan, the list, the markers'),
    'hints': ('false', 'tell the others what this car sees, and show what they see '
              '(world_hints): shown only, it never moves or stops the car'),
    'pads': ('false', 'a controller on any computer may drive this virtual car, once '
             'picked: pad_link, into /drivers/joy/joy'),
    'use_sim_time': ('true', 'sim_bodies on the simulated clock'),
}


def computer():
    """Return this computer's short name."""
    return socket.gethostname().split('.')[0] or 'computer'


def datum_of(world):
    """Return (lat, lon) of the map's (0, 0): the campus place, else navsat.yaml's."""
    navsat = os.path.join(get_package_share_directory('aav_localization'), 'config',
                          'navsat.yaml')
    place = os.path.join(os.path.dirname(world), 'place.yaml') if world else None
    return world_map.datum(navsat, place)


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    kind = arg('car_kind')
    if kind not in ('virtual', 'real'):
        raise ValueError(f'car_kind:={kind}: virtual or real')
    real = kind == 'real'
    world = arg('world')
    name = os.path.splitext(os.path.basename(world))[0] if world else 'world'
    lat, lon = datum_of(world)
    cfg = vehicle.load()
    body = cfg['vehicle']['body']
    # The car's softer brake: a new virtual body must be beyond its stopping distance.
    braking = float(cfg['actuators']['max_brake'])
    shape = {k: float(body[k]) for k in ('length', 'width', 'height', 'rear_overhang')}
    lidar = cfg['sensors']['lidar_link']
    places = not real and arg('sim_bodies').lower() == 'true'
    nodes = [Node(
        package='aav_peer', executable='world_link', name='world_link', output='screen',
        parameters=[{
            'peer': f"{computer()}/{arg('car_name')}",
            'car_kind': kind,
            'pose_topic': '/localization/odom/global' if real else '/vehicle/sim/truth',
            'sim_time': not real,
            'colour': arg('colour'),
            'map_id': world_map.map_id(name, world_file=world or None),
            'datum_lat': lat,
            'datum_lon': lon,
            'world_domain': int(arg('world_domain')),
            'world_range': arg('world_range'),
            'world_peers': arg('world_peers'),
            'accept': arg('accept') if real else '',
            'whole_map': places,
            **shape,
        }])]
    if places:
        nodes.append(Node(package='aav_peer', executable='sim_bodies', name='sim_bodies',
                          output='screen',
                          parameters=[{**shape,
                                       'use_sim_time': arg('use_sim_time') == 'true'}]))
    if arg('hints').lower() == 'true':
        nodes.append(Node(
            package='aav_peer', executable='world_hints', name='world_hints', output='screen',
            parameters=[{
                'peer': f"{computer()}/{arg('car_name')}",
                'car_kind': kind,
                'sim_time': not real,
                'map_id': world_map.map_id(name, world_file=world or None),
                'datum_lat': lat,
                'datum_lon': lon,
                'world_domain': int(arg('world_domain')),
                'world_range': arg('world_range'),
                'world_peers': arg('world_peers'),
                'accept': arg('accept') if real else '',
                'length': shape['length'],
                'rear_overhang': shape['rear_overhang'],
                # A warning fades where the car's own lidar sees past its place.
                'lidar_topic': '/sensors/lidar/points',
                'lidar_xyz': [float(v) for v in lidar['xyz']],
                'lidar_rpy': [float(v) for v in lidar['rpy']],
            }]))
    if arg('virtual_things').lower() == 'true':
        nodes.append(Node(package='aav_peer', executable='virtual_things',
                          name='virtual_things', output='screen',
                          parameters=[{**shape, 'braking': braking, 'start_on': True,
                                       'use_sim_time': not real
                                       and arg('use_sim_time') == 'true'}]))
    if arg('pads').lower() == 'true':
        if real:
            raise ValueError('pads:=true: no controller from the network drives the real car')
        nodes.append(Node(package='aav_peer', executable='pad_link', name='pad_link',
                          output='screen',
                          parameters=[{'world_domain': int(arg('world_domain')),
                                       'world_range': arg('world_range'),
                                       'world_peers': arg('world_peers')}]))
    return nodes


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=h)
         for n, (d, h) in ARGS.items()]
        + [OpaqueFunction(function=setup)])
