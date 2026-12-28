"""
Navigation as one more driver: goals in, /drivers/nav/cmd_vel (TwistStamped) out to twist_mux.

  ros2 launch aav_navigation navigation.launch.py [map:=<path to map yaml>]
      [radar:=false] [lidar:=false] [stop_zone:=<radar or lidar>] [program_zone:=<stop_zone>]
      [camera_obstacles:=false] [ghost:=false] [voxels:=false]
      [voxels_impl:=rust] [voxel_map:=false] [nav_group:=false]
      [kerbs:=false] [lidar_impl:=rust] [things_impl:=rust] [stop_hold_impl:=rust]
      [lidar_group:=true] [radar_clusters:=false] [radar_eps:=0.8] [radar_minimum_points:=15]
      [reversing:=false] [max_speed:=] [planner:=own] [planner_search:=lattice]
      [plan_around:=true] [behaviour:=false] [behaviour_impl:=rust] [things:=false]
      [trajectory:=true] [reference:=trajectory]
      [replan_hz:=1.0] [replan_from:=path] [goal_snap:=off] [stop_box_check:=true]
      [tracker:=mpc]
      [map_correction:=slow] [speed_loop:=default]
      [amcl:=false] [amcl_impl:=rust] [amcl_x:=0.0] [amcl_y:=0.0] [amcl_yaw:=0.0]
      [amcl_map:=]
      [keeper_slots:=] [use_sim_time:=false] [autostart:=true]

Our own nodes only (Nav2 deleted, 17 Nov, TODO 184; its scores:
docs/history/league-results-2026-11-16.md and docs/history/nav2-as-it-was.md). None is a
lifecycle node: each respawns 1 s after it dies, and while one is down the car stops.

  map_server        the map, latched on /map (aav_costmap's, as Nav2's read it)
  costmap           our local and global costmaps (aav_costmap), Nav2's layers ported,
                    on /drivers/nav/costmap/*
  planner           our planner (aav_planner): the State Lattice, or Hybrid-A*
                    (planner_search:=hybrid), on the global costmap; /plan
  navigator         our navigator (aav_navigator): navigate_to_pose,
                    navigate_through_poses, follow_waypoints, follow_gps_waypoints
                    (Nav2's action names, so no goal sender changed)
  mpc               the follower (aav_mpc, the one MPC): follow_path ->
                    cmd_vel_nav. In part_follower.launch.py, which this file includes:
                    a car file's follower slot (the digital twin, step 2)
  velocity_smoother our smoother (aav_smoother's car_smoother, under that name):
                    cmd_vel_nav -> /control/cmd_vel_smoothed (or /drivers/nav/cmd_vel)
  stop_zone         the stop zone (aav_stop_zone, a safety lock): /control/cmd_vel_smoothed
                    -> /drivers/nav/cmd_vel, zero for points in the box ahead (behind,
                    reversing) or a silent sensor; its state on /safety/stop_zone/state
  car_command:=true (false; 1 Dec, the trajectories design's option C, a challenger):
                    the follower (mpc) also sends its steering angle
                    (/drivers/nav/follower/car_cmd) beside each twist with its stamp; the
                    smoother takes it in the twist's place and sends car_cmd_smoothed
                    (/control/car_cmd_smoothed); the stop zone passes it
                    on as /drivers/nav/car_cmd. ego (car_command:=true) steers by it while
                    twist_mux passes its twin: no atan, the wheels turn at a standstill
  trajectory:=false (true, the default since 3 Dec; the trajectories design's step 1):
                    with behaviour:=true, the behaviour planner also publishes
                    /world/trajectory with each road ahead: its line with a planned speed,
                    acceleration and time at each point. false: the fallback, none
  reference:=path   (trajectory, the default since 3 Dec; the trajectories design's step
                    3): the follower (mpc) takes its speed from
                    /world/trajectory's planned speed along its horizon, in the path's flat
                    speed's place; the line it follows stays the path's. Without
                    trajectory:=true and behaviour:=true, or with another tracker, it is
                    the path's flat speed (path, the fallback). A stale trajectory: the
                    path's speed until a fresh one comes. With car_command:=true, the car command
                    carries the trajectory's acceleration (ego ignores it until step 4)
  stop_hold         with the stop zone (aav_safety): holds its stops until the zone
                    stays clear for 1 s, through twist_mux's stop_zone lock
  program_stop_zone the guard (aav_stop_zone guard:=true; Ben, 24 Dec), with the stop zone
                    unless program_zone:=false (the car on stands): the same box and
                    sensors on /control/cmd_vel, what twist_mux passes, so every program is
                    judged, not only navigation; its state on /safety/program_stop_zone/state
  program_stop_hold its stop hold (aav_safety's stop_hold): /safety/program_stop_hold/lock,
                    twist_mux's programs_zone lock (61: every program, never a person)
  lidar_scan        with lidar:=true (aav_lidar): the roof lidar's cloud ->
                    /sensors/lidar/scan, for the costmap and the stop zone (the
                    Python node, aav_lidar's, went on 22 Nov)
  lidar_group       with lidar_group:=true (the default; aav_lidar_group): lidar_scan,
                    voxels, things and radar_clusters, those that run, in one program:
                    the same nodes, parameters and topics, the cloud read once
                    (docs/designs/2026-12-13_lidar-merge.md). false: each its own
                    program. radar_clusters:=true starts the radar's clusters here (the
                    profiles pass it with the group; alone, its own launch file)

The settings are config/nav2.yaml's, in Nav2's layout: our ports read the blocks they were
tuned with (vehicle.nav2_tuned writes the car into a temporary copy; vehicle.rewrite the
values Nav2's RewrittenYaml once wrote).

Switches:
  planner_search:=hybrid  our planner runs Nav2's Hybrid-A* ported instead of the lattice,
                          on nav2.yaml's GridBased block (Reeds-Shepp with reversing:=true)
  lattice_headings:=32, plan_smoothing:=strong
                          the lattice's trial file and its smoother (docs/own-planner.md)
  tracker:=mpc            the one MPC (aav_mpc), the only follower since 15 Dec; it
                          reverses with reversing:=true (TODO 213)
  mpc_corridor:=true      mpc keeps between its lane's two lines (a challenger,
                              off by default): the room from the lane map (lane_route:=,
                              else lane_costs:=, else lane_map:=); the tube elsewhere
  map_correction:=slow    the follower's held map -> odom moves toward the newest slowly
                          (TODO 186)
  speed_loop:=firm        the spine's speed loop profile the follower and the behaviour
                          planner assume (TODO 163)
  costmap:=own, navigator:=own, smoother:=own
                          each the only option since Nav2 went; kept for a challenger
  amcl:=true              AMCL, scored only: on the map and /sensors/lidar/scan
                          (lidar:=true); amcl_map:= gives it its own map (amcl_map_server).
                          amcl_impl:=rust (aav_amcl: a plain node; stock nav2_amcl went
                          on 20 Nov, TODO 232); config/amcl.yaml
  voxels:=true            (with lidar:=true) aav_voxels's 0.25 m cubes instead of the scan,
                          for the costmap and the stop zone; voxels_impl:=rust for the
                          Rust node. screen_cubes:=true: the cubes for the screens only
  nav_group:=true         costmap, planner, navigator, velocity_smoother and the follower
                          in one program (aav_nav_group, TODO 23, a challenger): the same
                          node names, parameters, topics and actions
  voxel_map:=true         (with lidar:=true) the one voxel map (aav_voxel_map, TODO 22, a
                          challenger): the local costmap's cubes from the live map; the
                          stop zone keeps the scan or voxels' cubes
  level_body:=true        with voxel_map: its cloud levelled by the level body's frames
                          (base_link -> body -> body_lidar, aav_level_body, TODO 5c)
  deskew:=true            with voxel_map: each lidar point moved to the cloud's stamp by
                          its own time field and the odometry (none: no change)
  kerbs:=true             (with lidar:=true) the Rust voxels node's step finder: the local
                          costmap's kerb_layer and the stop zone's steps source (TODO 119)
  people:=false           with behaviour and things: no stop for people (a person's
                          reachable circle, 29 Nov); the 10 m moving hold for them instead
  behaviour:=true         the behaviour planner (aav_behaviour):
                          the states and a speed cap, in /world/road_ahead's limits; lane_map:=
                          a lanes.yaml for the road ahead's line; map_stops:= a lanes.yaml
                          whose stops (the map's stop lines) it stops at too
  lane_costs:=, lane_source:=, costmap_chunks:=, local_chunks:=true, lane_route:=,
  lane_pass:=, lane_corners:=, lane_pass_shape:=jerk,
  lane_graph:=, lanemap:=
                          our costmap's lanes and chunks, our planner's lane-centre route
                          (TODO 148, 175; docs/own-costmap.md, docs/own-planner.md)
  things:=true            (with lidar:=true) aav_things: the cubes as tracked things on
                          /world/things; things_background*, things_names: theirs
                          (the Python node went on 20 Nov)
  replan_hz:=0            the navigator plans a to-pose goal once (a test: TODO 149)
  replan_from:=car        the fallback: a replan for the same goal starts at the car
                          (Nav2's way). path, the default since 3 Dec (29 Nov): on the old
                          path 2 m ahead of the car, so the follower is pulled back to the
                          line; from the car when it is over 1.5 m off, the path is
                          blocked, or the start is refused
  goal_snap:=line         a challenger (29 Nov): our planner plans a goal less than one
                          cell beside the car's line to the point on that line, so the
                          lattice doesn't swerve near it (aav_planner's snap.rs). The
                          navigator still judges arrival against the asked goal
  stop_box_check:=false   our planner checks the car's outline only; true, the default
                          (21 Dec): also the stop zone's box ahead (behind, reversing)
                          on every pose, so it never plans what the stop zone stops

Obstacles, from where the sensors are:
  radar:=true             the local costmap's obstacle layer reads /sensors/radar/points
  lidar:=true             lidar_scan flattens /sensors/lidar/points; the local costmap's
                          lidar_layer reads it, and the stop zone too
  stop_zone               empty: wherever the radar, the lidar, the ghost or the camera guard
                          runs. A silent source stops the car too
  camera_obstacles:=true  the local costmap's camera layer reads aav_camera_obstacles'
                          camera_obstacles (off until Q22); camera_guard:=true, the stop zone
                          too (car.launch.py, with the rear camera)
  ghost:=true             a pretend person (aav_ghost, docs/ghost-obstacles.md): its own
                          costmap layer and stop zone source, so it only adds. No ghost until
                          someone places one: pixi run ghost ahead 10

Reversing: nothing but the lidar senses behind the car, so it is off unless asked for:
  reversing:=true         Reeds-Shepp paths, the follower backs up to -max_reverse_speed, the
                          navigator backs up when stuck far enough for the lidar to see
                          what held it (4.94 m on today's car, TODO 319), the stop zone's
                          box behind.
                          The simulator and the bench turn it on; car.launch.py with the lidar

The car's footprint, turning radius and reverse speed come from
aav_description/config/vehicle.yaml.
Send a goal: click the world view's map (pixi run ravensim; publishes /goal_pose), or
  ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose ...
    "{pose: {header: {frame_id: map}, pose: {position: {x: 20.0, y: 5.0}}}}"
"""

import atexit
import importlib.util
import json
import os
import tempfile

from aav_description import car_file, lane_map, tiles_link, vehicle, watching
from aav_lidar.scan import body_box
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetLaunchConfiguration)
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.descriptions import ParameterFile
from launch_ros.substitutions import FindPackageShare
import yaml


# The local costmap's parameters, as a whole path for vehicle.rewrite: a leaf key such as
# `enabled` would change every key of that name in nav2.yaml.
LOCAL = 'local_costmap.local_costmap.ros__parameters.'


def things_chunks(given):
    """
    Return things_background_chunks:= with the link resolved once ('' for none).

    maps/campus/chunks/ndt names the link (the map joiner): the node keeps the real folder,
    and a folder that is not approved is refused (tiles_link.LinkError).
    """
    given = (given or '').strip()
    return str(tiles_link.resolve_tiles_path(given)) if given else ''


def flag(context, name):
    return LaunchConfiguration(name).perform(context).lower() == 'true'


def check_lane_pass_shape(value):
    """Return lane_pass_shape:= checked: 'cosine' (empty too) or 'jerk' (TODO 214)."""
    value = value.strip().lower() or 'cosine'
    if value not in ('cosine', 'jerk'):
        raise ValueError(f'lane_pass_shape:={value}: cosine or jerk')
    return value


def check_lane_corners(value):
    """Return lane_corners:= checked: 'arc' (empty too) or 'clothoid'."""
    value = value.strip().lower() or 'arc'
    if value not in ('clothoid', 'arc'):
        raise ValueError(f'lane_corners:={value}: clothoid or arc')
    return value


def voxels_car(cfg):
    """
    Return the Rust voxels node's car parameters, from vehicle.yaml (cfg: vehicle.load()).

    The Python node reads them itself: where the lidar sits (lidar_link), and the car's own
    outline, whose points never count (aav_lidar scan.body_box: x from, x to, half width).
    """
    lidar = cfg['sensors']['lidar_link']
    return {'lidar_xyz': [float(x) for x in lidar['xyz']],
            'lidar_rpy': [float(x) for x in lidar['rpy']],
            'body': [float(x) for x in body_box(vehicle.footprint_points(cfg['vehicle']))]}


def tuned_copy(source, v, reversing, max_speed, radar, lidar, ghost=False,
               plan_around=True, camera=False,
               planner='hybrid', lattice_file=None, voxels=False, lidar_memory=0.0,
               global_window=0.0, plan_smoothing='nav2', kerbs=False, virtual_things=False,
               voxel_map=False):
    """Return a temporary copy of nav2.yaml, tuned by vehicle.nav2_tuned (no ROS there)."""
    with open(source) as f:
        cfg = vehicle.nav2_tuned(yaml.safe_load(f), v, reversing, max_speed, radar, lidar,
                                 ghost, plan_around, camera, planner,
                                 lattice_file, voxels, kerbs=kerbs,
                                 virtual_things=virtual_things, voxel_map=voxel_map)
    vehicle.with_lidar_memory(cfg, lidar_memory)
    vehicle.with_global_window(cfg, global_window)
    vehicle.with_plan_smoothing(cfg, plan_smoothing)
    out = tempfile.NamedTemporaryFile('w', prefix='nav2_', suffix='.yaml', delete=False)
    with out:
        yaml.safe_dump(cfg, out)
    # The nodes read it as they start; gone when the launch ends (1000 were left, 22 Oct).
    atexit.register(os.remove, out.name)
    return out.name


def rewritten_copy(source, rewrites):
    """Return a temporary copy of a tuned file with vehicle.rewrite's values written in."""
    with open(source) as f:
        cfg = vehicle.rewrite(yaml.safe_load(f), rewrites)
    out = tempfile.NamedTemporaryFile('w', prefix='nav2_rewritten_', suffix='.yaml',
                                      delete=False)
    with out:
        yaml.safe_dump(cfg, out)
    atexit.register(os.remove, out.name)
    return out.name


def lattice_for(share, v, map_yaml, headings=vehicle.LATTICE_HEADINGS[0]):
    """
    Return the lattice primitives' path, checked against the car and the map.

    SmacPlannerLattice measures its moves in the file's cells: on a map with other cells,
    or for a car that now turns wider, it would plan moves the car can't make. Refuse
    rather than start it so (pixi run python3 tools/lattice_primitives.py makes a new file).
    """
    path = f'{share}/config/{vehicle.lattice_file_name(headings)}'
    with open(path) as f:
        meta = json.load(f)['lattice_metadata']
    with open(map_yaml) as f:
        resolution = yaml.safe_load(f)['resolution']
    wrong = vehicle.lattice_problems(meta, v, resolution)
    if meta.get('num_of_headings') != int(headings):
        wrong.append(f"{meta.get('num_of_headings')} headings, not {headings}")
    if wrong:
        raise ValueError(f'the lattice: {path}: ' + '; '.join(wrong) +
                         '. Run pixi run python3 tools/lattice_primitives.py, '
                         'or pick another planner')
    return path


def perception_actions(perception, group, nav2_file, params, context):
    """
    Return the actions that start the lidar's and the radar's nodes.

    perception: (node name, package, parameter files, own values) for each node to run.
    group (lidar_group:=true): the ones aav_lidar_group holds (the Rust lidar_scan,
    voxels, things, radar_clusters) run in its one program, lidar_group
    (docs/designs/2026-12-13_lidar-merge.md); the rest each in its own, as with false. The
    group gets one file, a block per node name, each the node's files and then its own
    values, as it would get them alone: a plain dict would reach all four nodes.
    radar_clusters alone, or without the group, runs from its own launch file as before.
    """
    joined = [p for p in perception if group and vehicle.LIDAR_GROUP.get(p[0]) == p[1]]
    if not any(name != 'radar_clusters' for name, *_ in joined):
        joined = []
    actions = []
    for name, package, files, values in perception:
        if any(name == j[0] for j in joined):
            continue
        if name == 'radar_clusters':
            share = FindPackageShare('aav_radar_clusters').perform(context)
            actions.append(IncludeLaunchDescription(
                f'{share}/launch/radar_clusters.launch.py',
                launch_arguments={'eps': str(values['eps']),
                                  'minimum_points': str(values['minimum_points'])}.items()))
            continue
        # The voxel map dead, the costmap keeps its last cubes and the car drives on (the
        # stop zone reads the raw scan): it must come back by itself (27 Dec).
        again = ({'respawn': True, 'respawn_delay': RESPAWN_DELAY} if name == 'voxel_map'
                 else {})
        actions.append(Node(package=package, executable=name, name=name, namespace='/',
                            output='screen', **again,
                            parameters=[params if f == nav2_file else f for f in files]
                            + [values]))
    if joined:
        blocks = {}
        for name, _, files, values in joined:
            merged = {}
            for path in files:
                with open(path) as f:
                    loaded = yaml.safe_load(f) or {}
                for key in (name, '/' + name):
                    merged.update((loaded.get(key) or {}).get('ros__parameters') or {})
            merged.update(values)
            blocks['/' + name] = {'ros__parameters': merged}
        out = tempfile.NamedTemporaryFile('w', prefix='lidar_group_', suffix='.yaml',
                                          delete=False)
        with out:
            # Through JSON: no shared lists, so no YAML aliases (rcl's parser refuses them).
            yaml.safe_dump(json.loads(json.dumps(blocks)), out)
        atexit.register(os.remove, out.name)
        # No name=: it would rename all four nodes. Their names are their own.
        actions.append(Node(package='aav_lidar_group', executable='lidar_group',
                            namespace='/', output='screen', parameters=[out.name],
                            arguments=['--nodes', ','.join(n for n, *_ in joined)]))
    return actions


# s before one of our own nodes (not lifecycle: no bond) starts again after it dies, as
# Nav2's servers did with use_respawn. While it is down the car stops: the costmap's and
# odometry's age checks, twist_mux's timeout on /drivers/nav/cmd_vel.
RESPAWN_DELAY = 1.0
# What part_follower.launch.py reads: passed on as this file has them.
FOLLOWER_ARGUMENTS = ('tracker', 'reversing', 'max_speed', 'speed_loop', 'map_correction',
                      'mpc_corridor', 'car_command', 'reference', 'trajectory',
                      'behaviour', 'lane_map', 'lane_route', 'lane_costs', 'lanemap',
                      'lane_graph', 'ghost',
                      'virtual_things', 'use_sim_time')


# The navigation group (aav_nav_group nav_group, TODO 23): the parts it can hold.
NAV_GROUP_PARTS = ('costmap', 'planner', 'navigator', 'velocity_smoother', 'mpc')


def nav_part(specs, name, package, executable, parameters, remappings=()):
    """
    Return the actions that start one navigation node, or none if the group holds it.

    specs: None (nav_group:=false: each node its own program, as before), or the list the
    group's parts are kept in, (name, parameters, remappings) each.
    """
    if specs is None:
        return [Node(package=package, executable=executable, name=name, namespace='/',
                     output='screen', respawn=True, respawn_delay=RESPAWN_DELAY,
                     parameters=parameters, remappings=list(remappings))]
    specs.append((name, parameters, list(remappings)))
    return []


def nav_group_action(specs, nav2_file, params):
    """
    Return the action that starts the navigation group: one program, every part in specs.

    Each part gets the parameters it would get alone, in a block under its node name in
    one file (a plain dict would reach every part); its remappings by its node name.
    """
    blocks = {}
    remaps = []
    for name, parameters, remappings in specs:
        merged = {}
        for item in parameters:
            if isinstance(item, dict):
                merged.update(item)
                continue
            path = nav2_file if item is params else item
            with open(path) as f:
                loaded = yaml.safe_load(f) or {}
            for key in (name, '/' + name):
                merged.update((loaded.get(key) or {}).get('ros__parameters') or {})
        blocks['/' + name] = {'ros__parameters': merged}
        for source, target in remappings:
            remaps += ['-r', f'{name}:{source}:={target}']
    out = tempfile.NamedTemporaryFile('w', prefix='nav_group_', suffix='.yaml', delete=False)
    with out:
        # Through JSON: no shared lists, so no YAML aliases (rcl's parser refuses them).
        yaml.safe_dump(json.loads(json.dumps(blocks)), out)
    atexit.register(os.remove, out.name)
    # No name=: it would rename every part. Their names are their own.
    return Node(package='aav_nav_group', executable='nav_group', namespace='/',
                output='screen', respawn=True, respawn_delay=RESPAWN_DELAY,
                parameters=[out.name], ros_arguments=remaps,
                arguments=['--nodes', ','.join(name for name, *_ in specs)])


def nodes(context):
    share = FindPackageShare('aav_navigation').perform(context)
    use_sim_time = flag(context, 'use_sim_time')
    radar = flag(context, 'radar')
    lidar = flag(context, 'lidar')
    ghost = flag(context, 'ghost')
    # The peer-to-peer world's virtual things (aav_peer virtual_things, started beside the
    # world link): their own stop zone source and costmap layer, a second tracker in the
    # behaviour, more circles for the MPC. Off: everything exactly as before.
    virtual_things = flag(context, 'virtual_things')
    # Empty: wherever a sensor (or the ghost) can feed it.
    zone = LaunchConfiguration('stop_zone').perform(context).strip().lower()
    camera = flag(context, 'camera_obstacles')
    # Only where a detector feeds them: a silent source stops the car.
    guard = camera and flag(context, 'camera_guard')
    stop_zone = ((radar or lidar or ghost or guard or virtual_things) if zone == ''
                 else zone == 'true')
    # The guard (Ben, 24 Dec): every program judged by the same box, wherever the stop zone
    # runs; program_zone:=false where the wheels are off the ground (stands).
    programs = LaunchConfiguration('program_zone').perform(context).strip().lower()
    program_zone = stop_zone if programs == '' else (programs == 'true' and stop_zone)
    reversing = flag(context, 'reversing')
    tracker = vehicle.check_tracker(LaunchConfiguration('tracker').perform(context), reversing)
    # The spine's speed loop profile the car runs: every model of the car here assumes it.
    speed_loop = vehicle.check_speed_loop(LaunchConfiguration('speed_loop').perform(context),
                                          tracker)
    amcl = flag(context, 'amcl')
    amcl_impl = vehicle.check_amcl_impl(LaunchConfiguration('amcl_impl').perform(context))
    voxels = flag(context, 'voxels')
    screen_cubes = flag(context, 'screen_cubes')
    voxels_impl = vehicle.check_voxels_impl(LaunchConfiguration('voxels_impl').perform(context))
    things = flag(context, 'things')
    voxel_map = flag(context, 'voxel_map')
    lidar_impl = vehicle.check_lidar_impl(LaunchConfiguration('lidar_impl').perform(context))
    things_impl = vehicle.check_things_impl(LaunchConfiguration('things_impl').perform(context))
    # The kerbs need the lidar; a world without one just runs without them.
    kerbs = flag(context, 'kerbs') and lidar
    if (voxels or screen_cubes or things or voxel_map) and not lidar:
        raise ValueError('voxels:=true (and things:=true, voxel_map:=true) needs lidar:=true: '
                         'the cubes come from the lidar')
    if amcl and not lidar:
        raise ValueError('amcl:=true needs lidar:=true: AMCL reads /sensors/lidar/scan')

    planner = vehicle.check_planner(LaunchConfiguration('planner').perform(context))
    search = vehicle.check_planner_search(
        LaunchConfiguration('planner_search').perform(context), 'own')
    # The switches whose Nav2 options went on 17 Nov: each has ours only now.
    vehicle.check_costmap(LaunchConfiguration('costmap').perform(context))
    vehicle.check_navigator(LaunchConfiguration('navigator').perform(context))
    vehicle.check_smoother(LaunchConfiguration('smoother').perform(context))

    cfg = vehicle.load()
    v = cfg['vehicle']
    map_yaml = LaunchConfiguration('map').perform(context)
    headings = (LaunchConfiguration('lattice_headings').perform(context).strip() or
                vehicle.LATTICE_HEADINGS[0])
    lattice_file = lattice_for(share, v, map_yaml, headings)
    rewrites = vehicle.nav2_rewrites(v, reversing, planner)
    cube_floor = LaunchConfiguration('cube_floor').perform(context).strip()
    if cube_floor:
        rewrites['voxels.ros__parameters.min_height'] = cube_floor
    rewrites.update({
        LOCAL + 'obstacle_layer.enabled': str(radar).lower(),
        LOCAL + 'camera_layer.enabled': str(camera).lower(),
    })
    # A copy of nav2.yaml tuned for the car (vehicle.nav2_tuned: the sensors, the planner's
    # block, the speeds) and max_speed:= (sim.launch.py sim_speed:=). The file keeps Nav2's
    # layout: our ports read the blocks they were tuned with. Our nodes take their JSON
    # from it; the nodes that read a parameter file by their names (lidar_scan, voxels, the
    # smoother) take its rewritten twin (vehicle.rewrite: the car's footprint, heights...).
    speed = LaunchConfiguration('max_speed').perform(context).strip()
    source = tuned_copy(f'{share}/config/nav2.yaml', v, reversing,
                        float(speed) if speed else None, radar, lidar, ghost,
                        flag(context, 'plan_around'), guard, planner, lattice_file, voxels,
                        float(LaunchConfiguration('lidar_memory').perform(context)),
                        float(LaunchConfiguration('global_window').perform(context)),
                        LaunchConfiguration('plan_smoothing').perform(context), kerbs=kerbs,
                        virtual_things=virtual_things, voxel_map=voxel_map)
    nav2_file = rewritten_copy(source, rewrites)
    params = ParameterFile(nav2_file, allow_substs=True)
    with open(source) as f:
        tuned = yaml.safe_load(f)
    with open(f'{share}/config/nav2.yaml') as f:
        nav2 = yaml.safe_load(f)
    ego_file = FindPackageShare('aav_ego').perform(context) + '/config/ego.yaml'
    with open(ego_file) as f:
        ego = yaml.safe_load(f)['ego']['ros__parameters']
    max_speed = float(speed) if speed else None

    nav_out = '/drivers/nav/cmd_vel'
    smoothed = '/control/cmd_vel_smoothed' if stop_zone else nav_out
    # car_command:=true (1 Dec; the trajectories design, option C): the follower's steering
    # angle travels beside each twist, the same stamp, to ego through twist_mux's pick.
    car_command = vehicle.check_car_command(
        LaunchConfiguration('car_command').perform(context), tracker)
    smoothed_car = '/control/car_cmd_smoothed' if stop_zone else '/drivers/nav/car_cmd'
    car_topic = {'car_topic': '/drivers/nav/follower/car_cmd' if car_command else ''}
    # lane_costs:=<lanes.yaml>: the lanes layer in our global costmap (TODO 148).
    lane_costs = LaunchConfiguration('lane_costs').perform(context).strip()
    # lane_source:=camera|both: its lanes from the lane finder's lines too (TODO 264).
    lane_source = lane_map.check_lane_source(
        LaunchConfiguration('lane_source').perform(context))
    # costmap_chunks:=<folder>: our global costmap from the map's chunks (TODO 175).
    costmap_chunks = LaunchConfiguration('costmap_chunks').perform(context).strip()
    # lane_route:=<lanes.yaml>: the lane-centre planner, inside ours (TODO 148, path:=lane).
    lane_route = LaunchConfiguration('lane_route').perform(context).strip()
    behaviour = flag(context, 'behaviour')
    # lanemap:= or lane_graph:=lanemap (the default since 22 Dec): every lane part reads the
    # lane layer (the lane layer plan, steps 3-9); '' for lanes.yaml. A folder typed by hand
    # without one is refused; the tiles beside the lane map without one: lanes.yaml, said.
    lane_graph, lanemap, no_layer_why = lane_map.lane_layer(
        LaunchConfiguration('lanemap').perform(context),
        LaunchConfiguration('lane_graph').perform(context),
        lane_route or lane_costs or LaunchConfiguration('lane_map').perform(context).strip())
    if no_layer_why:
        print(f'[navigation.launch.py] no lane layer: {no_layer_why}', flush=True)

    # watch:=true, trace:=true (aav_watch): every watched Rust node here; from sim.launch.py
    # or car.launch.py theirs already reach these nodes, and this adds nothing new.
    actions = [SetParameter(name=name, value=True)
               for name in watching.from_configurations(context.launch_configurations)]
    # The map, latched on /map (aav_costmap's map_server, in Nav2's map_server's place).
    actions.append(Node(package='aav_costmap', executable='map_server', name='map_server',
                        output='screen', respawn=True, respawn_delay=RESPAWN_DELAY,
                        parameters=[{'yaml_filename': map_yaml, 'topic_name': '/map',
                                     'frame_id': 'map', 'use_sim_time': use_sim_time}]))
    if behaviour:
        # Not a lifecycle node; respawns, so a dead one comes back in DRIVE (sending 0.0).
        # behaviour_impl:=rust: the Rust port, the same name, topics and parameters; it
        # finds vehicle.yaml on AMENT_PREFIX_PATH itself (vehicle_yaml '').
        impl = vehicle.check_behaviour_impl(
            LaunchConfiguration('behaviour_impl').perform(context))
        actions.append(Node(
            package=vehicle.BEHAVIOUR_IMPLS[impl], executable='behaviour', name='behaviour',
            namespace='/',
            output='screen', respawn=True, respawn_delay=1.0,
            parameters=[vehicle.behaviour_params(nav2, cfg, ego, max_speed, speed_loop=speed_loop),
                        {'obstacles': lidar and not voxels, 'use_sim_time': use_sim_time,
                         'lane_map': LaunchConfiguration('lane_map').perform(context),
                         # The map's stop lines (lanes.yaml's stops): stand 2 s at each.
                         'map_stops': LaunchConfiguration('map_stops').perform(context),
                         # The lane layer (lanemap:=): the lane line, its edges and the
                         # map's stop lines from it instead of the two above.
                         'lanemap': lanemap,
                         # The things: wait only for what moves, a parked thing is the
                         # planner's to go round (behaviour.py moving_ahead).
                         'things': things,
                         # With things, the stop for people (29 Nov): a person who could
                         # reach the car's path before it stops (Mobileye RSS's set).
                         'people': flag(context, 'people'),
                         # go_round:=false (the real car): wait behind what stands in a
                         # lane, never pass into the other lane (Ben, 23 Dec).
                         'go_round': flag(context, 'go_round'),
                         # The kerbs (TODO 219): one on the road ahead slows the car as
                         # an obstacle does, before the stop zone acts.
                         'kerbs': kerbs,
                         # The trajectory (1 Dec, a challenger): /world/trajectory too.
                         'trajectory': flag(context, 'trajectory'),
                         # The virtual things (the peer-to-peer world): a second tracker,
                         # only its stops and holds joined; silence holds the car.
                         'virtual_things': virtual_things,
                         # Every navigator action: a goal running on any of them.
                         'goal_status_topics': [
                             vehicle.navigator_action(a) + '/_action/status'
                             for a in vehicle.NAVIGATOR_ACTIONS]}]))
    if stop_zone:
        # The stop zone (aav_stop_zone, Rust; collision_monitor ported, TODO 182): between
        # the smoother and twist_mux, it zeroes the command for points in the box ahead
        # (behind, reversing) or a silent sensor. Its settings and sensors from the tuned
        # file's collision_monitor block. Not a lifecycle node; respawns: while it is down
        # nothing reaches /drivers/nav/cmd_vel, and twist_mux's slot times out.
        actions.append(Node(
            package='aav_stop_zone', executable='stop_zone', name='stop_zone',
            output='screen', respawn=True, respawn_delay=RESPAWN_DELAY,
            parameters=[{'settings': json.dumps(vehicle.stop_zone_params(tuned, cfg)),
                         'cmd_in': '/control/cmd_vel_smoothed',
                         'cmd_out': nav_out,
                         'state': '/safety/stop_zone/state',
                         'status': '/safety/stop_zone/status',
                         'box': '/safety/stop_zone/box',
                         'car_in': '/control/car_cmd_smoothed' if car_command else '',
                         'car_out': '/drivers/nav/car_cmd' if car_command else '',
                         'use_sim_time': use_sim_time}]))
        # Holds the stop zone's stops (aav_safety stop_hold, twist_mux's stop_zone lock):
        # a zone flickers between stop and go at its edge. It locks nothing until the zone
        # first says STOP.
        config = FindPackageShare('aav_safety').perform(context) + '/config/stop_hold.yaml'
        # stop_hold_impl: rust (aav_safety; the Python went on 20 Nov).
        hold = vehicle.check_stop_hold_impl(
            LaunchConfiguration('stop_hold_impl').perform(context))
        actions.append(Node(package=vehicle.STOP_HOLD_IMPLS[hold], executable='stop_hold',
                            name='stop_hold', namespace='/', output='screen',
                            parameters=[config, {'use_sim_time': use_sim_time}]))
    if program_zone:
        # The guard: the same zone on what twist_mux passes, for a lock, and zeros on
        # twist_mux's guard slot while it stops: the lock alone is silence, which ego waits
        # out for 0.3 s, 0.3 m at 1 m/s (a script hit a box in Ravensim, 27 Dec).
        # Its stop silences twist_mux, so it judges the last moving command
        # again until the box stays clear (aav_stop_zone's guard module).
        actions.append(Node(
            package='aav_stop_zone', executable='stop_zone', name='program_stop_zone',
            output='screen', respawn=True, respawn_delay=RESPAWN_DELAY,
            parameters=[{'settings': json.dumps(vehicle.stop_zone_params(tuned, cfg)),
                         'cmd_in': '/control/cmd_vel',
                         'cmd_out': '/drivers/guard/cmd_vel',
                         'guard': True,
                         'state': '/safety/program_stop_zone/state',
                         'status': '/safety/program_stop_zone/status',
                         'box': '/safety/program_stop_zone/box',
                         'use_sim_time': use_sim_time}]))
        actions.append(Node(package=vehicle.STOP_HOLD_IMPLS[hold], executable='stop_hold',
                            name='program_stop_hold', namespace='/', output='screen',
                            remappings=[('/safety/stop_zone/state',
                                         '/safety/program_stop_zone/state'),
                                        ('/safety/stop_hold/lock',
                                         '/safety/program_stop_hold/lock')],
                            parameters=[config, {'use_sim_time': use_sim_time}]))
    # The lidar's and the radar's nodes: lidar_scan, voxels, things, radar_clusters. Each
    # is (its name, its package, its parameter files, its own values): the lidar group
    # (aav_lidar_group, lidar_group:=true, the default) runs those it can in one program,
    # the rest (all of them with lidar_group:=false) run as their own programs, as before.
    perception = []
    if lidar and (amcl or not voxels):
        # Not a lifecycle node: it runs from the start. With voxels:=true only AMCL still
        # reads its scan.
        # The Rust node (the only one since 22 Nov) reads no vehicle.yaml, so the
        # lidar's mount and the car's outline come with it.
        car = voxels_car(cfg)
        perception.append(('lidar_scan', vehicle.LIDAR_IMPLS[lidar_impl], [nav2_file],
                           {'use_sim_time': use_sim_time, **car}))
    if voxels or screen_cubes or things or kerbs:
        # The cubes, for the costmap and the stop zone (voxels:=true), or only for the
        # developer window (screen_cubes:=true) or the things (things:=true): the costmap
        # then stays on the flat scan.
        # voxels_impl:=rust: the Rust port, the same name and topics; it reads no
        # vehicle.yaml, so the car's numbers come with it.
        # kerbs:=true: only the Rust node finds steps, so it runs whatever voxels_impl says.
        impl = 'rust' if kerbs else voxels_impl
        car = voxels_car(cfg) if impl == 'rust' else {}
        if kerbs:
            car['steps'] = True
        perception.append(('voxels', vehicle.VOXELS_IMPLS[impl], [nav2_file],
                           {'use_sim_time': use_sim_time, **car}))
    if voxel_map:
        # The one voxel map (aav_voxel_map, TODO 22, a challenger): its own program, the
        # costmap's cubes from the live map; the costmap's band, as lidar_scan's block has
        # it (not voxels': on the campus its floor is lowered for the screens, to 0.12 m,
        # under the grass's 0.3 m kerb).
        with open(nav2_file) as f:
            band = (yaml.safe_load(f).get('lidar_scan') or {}).get('ros__parameters') or {}
        # The planner's coarse far cubes (fine near, coarse far: vehicle.VOXEL_FAR_*), where
        # the planner sees the sensors (plan_around).
        far = ({'far_from': vehicle.VOXEL_FAR_FROM, 'far_to': vehicle.VOXEL_FAR_TO}
               if flag(context, 'plan_around') else {})
        perception.append(('voxel_map', 'aav_voxel_map', [], {
            'use_sim_time': use_sim_time, **voxels_car(cfg), **far,
            # The level body's frames and the deskew (TODO 5c), both off by default.
            'level_body': flag(context, 'level_body'), 'deskew': flag(context, 'deskew'),
            **{k: float(band[k]) for k in ('min_height', 'max_height', 'range_max')
               if k in band}}))
    if things:
        # The cubes as things, on /world/things (aav_things).
        config = FindPackageShare('aav_things').perform(context) + '/config/things.yaml'
        perception.append(('things', vehicle.THINGS_IMPLS[things_impl], [config],
                           {'radar': radar,
                            'background': flag(context, 'things_background'),
                            'background_chunks': things_chunks(LaunchConfiguration(
                                'things_background_chunks').perform(context)),
                            'background_below': float(
                                LaunchConfiguration('things_background_below'
                                                    ).perform(context) or 0.0),
                            'names': flag(context, 'things_names'),
                            # A baked room (the web page's Lab): its cubes are not things.
                            'background_scene': LaunchConfiguration(
                                'things_scene').perform(context),
                            'use_sim_time': use_sim_time}))
    if flag(context, 'radar_clusters'):
        # The radar's clusters (aav_radar_clusters), where the profile passes them here
        # (lidar_group:=true): in the group beside the things, which take them in memory.
        perception.append(('radar_clusters', 'aav_radar_clusters', [], {
            'eps': float(LaunchConfiguration('radar_eps').perform(context)),
            'minimum_points': int(LaunchConfiguration('radar_minimum_points'
                                                      ).perform(context))}))
    actions += perception_actions(perception, flag(context, 'lidar_group'), nav2_file,
                                  params, context)
    if ghost:
        # Its own file, then use_sim_time: the file doesn't set it, so the dict adds it.
        # namespace='/': rclrs then takes the dict over the file (docs/languages.md).
        config = FindPackageShare('aav_ghost').perform(context) + '/config/ghost_obstacle.yaml'
        actions.append(Node(package='aav_ghost', executable='ghost_obstacle',
                            name='ghost_obstacle', namespace='/', output='screen',
                            parameters=[config, {'use_sim_time': use_sim_time}]))
    # aav_costmap (Rust): our local and global costmaps, Nav2's layers ported, from the
    # tuned file's blocks (the same layers and sources). Not a lifecycle node.
    if not costmap_chunks:
        # The whole map, not its chunks: nav2.yaml's 4 Hz only pays for itself on the chunks
        # round the car (1280 x 1280 cells). The campus whole is 6400 x 6400, 41 MB a message,
        # so it publishes at 1 Hz, as until 17 Dec (vehicle.WHOLE_MAP_HZ); the planner's
        # costmap timeout follows (both read `tuned`).
        vehicle.with_global_rate(tuned, vehicle.WHOLE_MAP_HZ)
    blocks = vehicle.costmap_params(tuned, v, radar, camera,
                                    cfg['sensors']['lidar_link']['xyz'])
    if lane_costs or lane_source != 'map':
        blocks['global']['lanes'] = lane_map.lanes_block(
            lane_map.load(lane_costs) if lane_costs and not lanemap else None, lane_source,
            lanemap=lanemap if lane_costs else '')
    if costmap_chunks:
        blocks['global']['chunks'] = vehicle.costmap_chunks_block(costmap_chunks)
        if LaunchConfiguration('local_chunks').perform(context).strip().lower() == 'true':
            # The local costmap's static layer: the 3 x 3 chunks round the car only.
            blocks['local']['chunks'] = vehicle.costmap_chunks_block(costmap_chunks, 0.0, 0)
    # nav_group:=true (TODO 23, a challenger): costmap, planner, navigator, smoother and
    # the follower in one program (aav_nav_group), the same names and parameters.
    nav_specs = [] if flag(context, 'nav_group') else None
    actions += nav_part(nav_specs, 'costmap', 'aav_costmap', 'costmap',
                        [{'local': json.dumps(blocks['local']),
                          'global': json.dumps(blocks['global']),
                          'use_sim_time': use_sim_time}])
    # aav_planner (Rust): Nav2's lattice ported, from the same tuned Lattice block (or
    # Hybrid-A*, planner_search:=hybrid, from nav2.yaml's own Hybrid-A* block), the car's
    # outline and the global costmap's inflation. Not a lifecycle node.
    settings = vehicle.planner_params(
        tuned, v, 'own', search, nav2,
        goal_snap=vehicle.check_goal_snap(LaunchConfiguration('goal_snap').perform(context)),
        stop_box=LaunchConfiguration('stop_box_check').perform(
            context).strip().lower() != 'false')
    if lane_route:
        settings['lanes'] = lane_map.planner_block(lane_route, lane_graph, lanemap)
        settings['lanes']['pass'] = LaunchConfiguration('lane_pass').perform(
            context).strip().lower() != 'false'
        settings['lanes']['corners'] = check_lane_corners(
            LaunchConfiguration('lane_corners').perform(context))
        # TODO 214: the pass a jerk-limited QP at the car's top speed (a challenger).
        if check_lane_pass_shape(LaunchConfiguration('lane_pass_shape').perform(
                context)) == 'jerk':
            settings['lanes']['pass_shape'] = 'jerk'
            settings['lanes']['pass_speed'] = max_speed or 1.0
        # The smooth join (Ben, 1 Dec; the only one since 3 Dec): the car eased onto the
        # lane over about 3 s at the top speed.
        settings['lanes']['join_speed'] = max_speed or 1.0
    topic, updates, latched = vehicle.GLOBAL_COSTMAP_TOPICS['own']
    actions += nav_part(nav_specs, 'planner', 'aav_planner', 'planner',
                        [{'settings': json.dumps(settings), 'costmap_topic': topic,
                          'costmap_updates_topic': updates,
                          'costmap_latched': str(latched).lower(),
                          # IsPathValid, as planner_server served it.
                          'is_path_valid_service': '/is_path_valid',
                          'use_sim_time': use_sim_time}])
    # aav_navigator (Rust): the behaviour trees' logic and waypoint_follower's, under their
    # action names, calling our planner, follower and costmaps.
    navsat = (FindPackageShare('aav_localization').perform(context) +
              '/config/navsat.yaml')
    replan_hz = float(LaunchConfiguration('replan_hz').perform(context) or vehicle.REPLAN_HZ)
    replan_from = vehicle.check_replan_from(LaunchConfiguration('replan_from').perform(context))
    actions += nav_part(nav_specs, 'navigator', 'aav_navigator', 'navigator', [{
            'settings': json.dumps(vehicle.navigator_params(
                v, reversing, replan_hz=replan_hz, replan_from=replan_from,
                lidar_xyz=cfg['sensors']['lidar_link']['xyz'],
                stops_short=vehicle.follower_stops_short(tuned))),
            'planner_action': vehicle.OWN_PLANNER_ACTION,
            'planner_through_action': vehicle.OWN_PLANNER_THROUGH_ACTION,
            'follow_action': '/follow_path',
            'clear_local': '/drivers/nav/costmap/clear_entirely_local',
            'clear_global': '/drivers/nav/costmap/clear_entirely_global',
            'backup_action': '',
            'navsat_file': navsat,
            'use_sim_time': use_sim_time}])
    # aav_smoother (Rust): Nav2's velocity_smoother's block from the same tuned file (its
    # node name), the car from vehicle.yaml through the car model, ego's steering ramp.
    actions += nav_part(
        nav_specs, 'velocity_smoother', 'aav_smoother', 'car_smoother',
        [params, vehicle.smoother_params(cfg, ego, vehicle.config_path()),
         {'use_sim_time': use_sim_time, 'car_command': car_command}],
        [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', smoothed)]
        + ([('cmd_car', car_topic['car_topic']), ('car_cmd_smoothed', smoothed_car)]
           if car_command else []))
    # The follower serves follow_path: the follower slot's part (the digital twin, step 2),
    # its own launch file, which the parts keeper (step 3) can start alone. Given every
    # argument it reads, so it starts the same node with the same settings as before.
    # With keeper_slots naming follower (sim.launch.py keeper:=true), the parts keeper
    # starts it itself, with these same arguments (the digital twin, step 3).
    follower_arguments = {name: LaunchConfiguration(name).perform(context)
                          for name in FOLLOWER_ARGUMENTS}
    if car_file.left_to_keeper('follower', LaunchConfiguration(car_file.KEEPER_SWITCH)
                               .perform(context)):
        actions.append(SetLaunchConfiguration(car_file.keeper_key('follower'),
                                              car_file.keeper_text(follower_arguments)))
    elif nav_specs is not None:
        # In the group: the follower's own launch file says its name and parameters.
        spec = importlib.util.spec_from_file_location(
            'part_follower', f'{share}/launch/part_follower.launch.py')
        part_follower = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(part_follower)
        name, _, parameters = part_follower.follower_spec(context)
        nav_specs.append((name, parameters, []))
    else:
        actions.append(IncludeLaunchDescription(
            f'{share}/launch/part_follower.launch.py',
            launch_arguments=follower_arguments.items()))
    if nav_specs:
        actions.append(nav_group_action(nav_specs, nav2_file, params))
    if amcl:
        # AMCL, scored only (a pose trial; tf_broadcast false). Ours (aav_amcl):
        # stock's parameters, topics and frames, a plain node. Stock nav2_amcl, the last of
        # Nav2, went on 20 Nov (TODO 232, tag save/nav2-amcl).
        config = f'{share}/config/amcl.yaml'
        start = {'set_initial_pose': True, 'use_sim_time': use_sim_time}
        for axis in ('x', 'y', 'yaw'):
            start[f'initial_pose.{axis}'] = float(
                LaunchConfiguration(f'amcl_{axis}').perform(context))
        amcl_map = LaunchConfiguration('amcl_map').perform(context)
        if amcl_map:
            # AMCL's own map (maps/README.md: finer cells, obstacles as outlines), from a
            # map server of its own; the costmaps keep /map.
            start['map_topic'] = '/localization/amcl/map'
            actions.append(Node(
                package='aav_costmap', executable='map_server', name='amcl_map_server',
                output='screen', respawn=True, respawn_delay=RESPAWN_DELAY,
                parameters=[{'yaml_filename': amcl_map, 'topic_name': '/localization/amcl/map',
                             'frame_id': 'map', 'use_sim_time': use_sim_time}]))
        remaps = [('amcl_pose', '/localization/amcl/pose'),
                  ('particle_cloud', '/localization/amcl/particles'),
                  ('initialpose', '/localization/amcl/initial_pose')]
        # Not a lifecycle node: it respawns like our others. namespace='/': so the
        # start (a launch dict) beats amcl.yaml in rclrs too (docs/languages.md).
        actions.append(Node(
            package=vehicle.AMCL_IMPLS[amcl_impl], executable='amcl', name='amcl',
            namespace='/', output='screen', respawn=True, respawn_delay=RESPAWN_DELAY,
            parameters=[config, start], remappings=remaps))
    return actions


def generate_launch_description():
    empty_map = PathJoinSubstitution([FindPackageShare('aav_navigation'), 'maps', 'empty.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=empty_map,
                              description='Map YAML (see maps/README.md)'),
        DeclareLaunchArgument('radar', default_value='false',
                              description='true where a radar publishes '
                                          '/sensors/radar/points: the '
                                          "local costmap's obstacle layer reads it"),
        DeclareLaunchArgument('lidar', default_value='false',
                              description='true where a lidar publishes '
                                          '/sensors/lidar/points: lidar_scan, the '
                                          "local costmap's lidar_layer and the stop zone "
                                          'read it'),
        # Empty: radar, lidar, ghost or camera guard. The stop zone needs one of them, and
        # stops the car when one goes silent.
        DeclareLaunchArgument('stop_zone', default_value='',
                              description='Insert the stop zone (aav_stop_zone; needs the '
                                          'radar, the lidar, the ghost or the camera guard); '
                                          'empty: wherever one runs'),
        DeclareLaunchArgument('program_zone', default_value='',
                              description='The guard: the stop zone for every program, on '
                                          'what twist_mux passes; empty: with the stop zone; '
                                          'false: off (the car on stands)'),
        DeclareLaunchArgument('camera_obstacles', default_value='false',
                              description="true: the local costmap's camera layer reads "
                                          '/perception/camera_obstacles'),
        DeclareLaunchArgument('camera_guard', default_value='false',
                              description='true (with camera_obstacles): the stop zone '
                                          'stops for the camera obstacles too, and when '
                                          'they go silent'),
        DeclareLaunchArgument('virtual_things', default_value='false',
                              description="true: the peer-to-peer world's virtual things "
                                          '(aav_peer): their own stop zone source and costmap '
                                          'layer, a second tracker in the behaviour, more '
                                          'circles for the MPC. They only add caution'),
        DeclareLaunchArgument('ghost', default_value='false',
                              description='true: a pretend person (aav_ghost), its own '
                                          'costmap layer and stop zone source; '
                                          'placed with pixi run ghost'),
        DeclareLaunchArgument('lidar_memory', default_value='0.0',
                              description='s the local lidar layer keeps a mark after the '
                                          'lidar loses it (0: the newest scan only; TODO 188)'),
        DeclareLaunchArgument('global_window', default_value='0.0',
                              description='m: the global costmap a square rolling with the '
                                          'car (192: the 3 x 3 chunks; 0: the whole map)'),
        DeclareLaunchArgument('things_background', default_value='true',
                              description='with things:=true: low cubes on the saved map '
                                          'are not things (TODO 175 step 5; the default '
                                          'since 16 Nov); false: every cube'),
        DeclareLaunchArgument('things_background_chunks', default_value='',
                              description='with things_background: a folder of the NDT '
                                          "map's chunks (maps/campus/chunks/ndt) as the "
                                          'background instead of /map'),
        DeclareLaunchArgument('things_background_below', default_value='0.7',
                              description='with things_background: m, only cubes lower '
                                          'than this drop (kerbs, grass; not a body). '
                                          'Empty: any height'),
        DeclareLaunchArgument('things_scene', default_value='',
                              description='with things:=true: a baked scene file (the web '
                                          "page's Lab, maps/scenes/lab/scene.yaml): cubes on "
                                          'it are not things; read again after each bake. '
                                          'Empty: none'),
        DeclareLaunchArgument('things_names', default_value='false',
                              description='with things:=true: things take the camera '
                                          "detector's labels (TODO 192)"),
        DeclareLaunchArgument('cube_floor', default_value='',
                              description="m above the road: the cubes' floor (empty: the "
                                          "car's obstacle height)"),
        DeclareLaunchArgument('screen_cubes', default_value='false',
                              description='true (with lidar:=true): run aav_voxels for the '
                                          "developer window; the costmap doesn't read its cubes"),
        DeclareLaunchArgument('voxels', default_value='false',
                              description='true (with lidar:=true): the trial, aav_voxels: '
                                          "the costmap's lidar_layer and collision_monitor "
                                          'read 0.25 m cubes instead of the flat scan'),
        DeclareLaunchArgument('nav_group', default_value='false',
                              description='true: costmap, planner, navigator, '
                                          'velocity_smoother and the follower in one program '
                                          '(aav_nav_group, TODO 23, a challenger); false: '
                                          'each its own, as before'),
        DeclareLaunchArgument('voxel_map', default_value='false',
                              description='true (with lidar:=true): the one voxel map '
                                          '(aav_voxel_map, TODO 22, a challenger): the local '
                                          'costmap reads its cubes; the stop zone does not'),
        DeclareLaunchArgument('level_body', default_value='false',
                              description='true (with voxel_map): voxel_map levels the '
                                          "lidar's cloud by the level body's frames"),
        DeclareLaunchArgument('deskew', default_value='false',
                              description='true (with voxel_map): each lidar point moved to '
                                          "the cloud's stamp (a per-point time field)"),
        DeclareLaunchArgument('lidar_group', default_value='true',
                              description='true: lidar_scan, voxels, things and '
                                          'radar_clusters in one program (aav_lidar_group: '
                                          'the cloud read once, the cubes handed over in '
                                          'memory); false: each its own program'),
        DeclareLaunchArgument('radar_clusters', default_value='false',
                              description='true: radar_clusters (aav_radar_clusters) starts '
                                          'here, in the lidar group where one runs; the '
                                          'profiles pass it with lidar_group:=true'),
        DeclareLaunchArgument('radar_eps', default_value='0.8',
                              description='m, with radar_clusters: points this close are '
                                          'neighbours'),
        DeclareLaunchArgument('radar_minimum_points', default_value='15',
                              description='with radar_clusters: the neighbours a point needs '
                                          'to start or grow a cluster'),
        DeclareLaunchArgument('kerbs', default_value='false',
                              description='true (with lidar:=true): the Rust voxels node '
                                          'finds kerbs (steps in the ground) and the local '
                                          "costmap's kerb_layer marks them (TODO 119)"),
        DeclareLaunchArgument('behaviour_impl', default_value=vehicle.DEFAULT_BEHAVIOUR_IMPL,
                              description='rust (aav_behaviour; the Python removed 20 Nov): '
                                          'which behaviour node runs, with behaviour:=true'),
        DeclareLaunchArgument('voxels_impl', default_value=vehicle.DEFAULT_VOXELS_IMPL,
                              description='rust (aav_voxels; the Python went 15 Dec; the '
                                          'same node in Rust): which voxels node runs, with '
                                          'voxels:=true or screen_cubes:=true'),
        DeclareLaunchArgument('stop_hold_impl', default_value=vehicle.DEFAULT_STOP_HOLD_IMPL,
                              description='rust (aav_safety, the default) or python '
                                          '(aav_safety): which stop_hold runs'),
        DeclareLaunchArgument('lidar_impl', default_value=vehicle.DEFAULT_LIDAR_IMPL,
                              description='rust (aav_lidar; the Python removed 22 Nov): '
                                          'which lidar_scan runs, with lidar:=true'),
        DeclareLaunchArgument('things_impl', default_value=vehicle.DEFAULT_THINGS_IMPL,
                              description='rust (aav_things; the Python removed 20 Nov): '
                                          'which things node runs, with things:=true'),
        DeclareLaunchArgument('max_speed', default_value='',
                              description="m/s: Nav2's top speed, if not nav2.yaml's 1.0 "
                                          '(sim.launch.py sim_speed:=)'),
        DeclareLaunchArgument('reversing', default_value='false',
                              description='true: the car may drive backwards (blind: '
                                          'nothing senses behind the car but the lidar)'),
        DeclareLaunchArgument('planner', default_value=vehicle.DEFAULT_PLANNER,
                              description=', '.join(vehicle.PLANNERS) + ': own '
                                          '(aav_planner, the lattice or Hybrid-A* in Rust). '
                                          'docs/own-planner.md'),
        DeclareLaunchArgument('lattice_headings',
                              default_value=str(vehicle.LATTICE_HEADINGS[0]),
                              description='with planner:=own: 16 headings (the default '
                                          'file) or 32 (a trial: '
                                          'config/lattice_ackermann_32.json)'),
        DeclareLaunchArgument('mpc_corridor', default_value='false',
                              description='with tracker:=mpc: true, it keeps between '
                                          "its lane's two lines (the lane map's; a "
                                          'challenger, Ben 26 Nov); false: the tube only'),
        DeclareLaunchArgument('plan_smoothing', default_value='nav2',
                              description="the planner's smoother: nav2, Nav2's weights (the "
                                          'default); strong, a challenger: it also takes out '
                                          "the lattice's staircase on roads at an angle "
                                          '(vehicle.PLAN_SMOOTHINGS, TODO 168)'),
        DeclareLaunchArgument('planner_search', default_value=vehicle.PLANNER_SEARCHES[0],
                              description='with planner:=own: lattice (the default), the '
                                          "State Lattice; or hybrid, a challenger: Nav2's "
                                          "Hybrid-A* in Rust, on nav2.yaml's GridBased "
                                          'block (docs/own-planner.md)'),
        DeclareLaunchArgument('plan_around', default_value='true',
                              description='true: the planner sees the radar and lidar too, '
                                          'and plans round what they see; false: the map '
                                          'only, so the car stops for it (the stop tests)'),
        DeclareLaunchArgument('replan_hz', default_value=str(vehicle.REPLAN_HZ),
                              description=('how often the navigator plans a to-pose goal '
                                           "again (Hz; Nav2's trees' 1.0); 0: once a goal, a "
                                           'test (the wiggle, TODO 149)')),
        DeclareLaunchArgument('replan_from', default_value=vehicle.DEFAULT_REPLAN_FROM,
                              description=('where a replan for the same goal starts: path '
                                           '(the default since 3 Dec): on the old path 2 m '
                                           'ahead, so the follower is pulled back to the '
                                           "line; car (Nav2's trees), the fallback")),
        DeclareLaunchArgument('goal_snap', default_value=vehicle.DEFAULT_GOAL_SNAP,
                              description=('our planner: off, the asked goal (the default); '
                                           'line, a challenger: a goal less than one cell '
                                           "beside the car's line planned to the line (29 "
                                           'Nov)')),
        DeclareLaunchArgument('stop_box_check', default_value='true',
                              description=("our planner keeps the stop zone's box clear of "
                                           'obstacles on every pose it plans (21 Dec), so it '
                                           'never plans what the stop zone would stop; '
                                           "false: the car's outline only, to measure")),
        DeclareLaunchArgument('behaviour', default_value='false',
                              description='true: aav_behaviour, the behaviour states and a '
                                          'speed cap on Nav2 (a trial, docs/stopping.md)'),
        DeclareLaunchArgument('lane_map', default_value='',
                              description="with behaviour: a lanes.yaml, so the road ahead's "
                                          "line is the lane's centre; empty: /plan's line"),
        DeclareLaunchArgument('map_stops', default_value='',
                              description='with behaviour: a lanes.yaml whose stops (the '
                                          "map's stop lines) are stops too; empty: none"),
        DeclareLaunchArgument('lane_costs', default_value='',
                              description='with costmap:=own: a lanes.yaml, drawn into our '
                                          'global costmap as soft costs, lowest at the right '

                                          "lane's centre (TODO 148); empty: off"),
        DeclareLaunchArgument('lane_source', default_value=lane_map.DEFAULT_LANE_SOURCE,
                              description="the lanes layer's lanes: map (lane_costs:='s "
                                          "roads), camera (the lane finder's lines, on "
                                          '/perception/lane/geometry; needs it running) or '
                                          'both (the map wins where it has a road; TODO 264)'),
        DeclareLaunchArgument('costmap_chunks', default_value='',
                              description="with costmap:=own: a folder of the map's chunks "
                                          '(chunks.yaml, fine/); the global costmap holds '
                                          'only those round the car and along the route '
                                          '(TODO 175). Empty: the whole map (/map)'),
        DeclareLaunchArgument('lane_route', default_value='',
                              description='with planner:=own: a lanes.yaml; the path is the '
                                          "right lane's centre along it, the lattice joining "
                                          'the ends (TODO 148, path:=lane); empty: off'),
        DeclareLaunchArgument('lane_pass', default_value='true',
                              description='with lane_route: true, a parked obstacle on the '
                                          'lane is passed by moving only its stretch left; '
                                          "false: the whole path is the lattice's"),
        DeclareLaunchArgument('lane_pass_shape', default_value='',
                              description='with lane_route: a pass round a parked obstacle '
                                          'as a half cosine (empty, cosine: the default) or '
                                          'jerk, a QP holding the lateral jerk (TODO 214, a '
                                          'challenger)'),
        DeclareLaunchArgument('lane_corners', default_value='arc',
                              description="with lane_route: the lane line's corners, "
                                          'arc (circle arcs, the default) or clothoid '
                                          '(continuous curvature, TODO 211, a challenger)'),
        DeclareLaunchArgument('lane_graph', default_value=lane_map.DEFAULT_LANE_GRAPH,
                              description='with lane_route: lanemap (the lane layer in '
                                          'lanemap:=, the default since 22 Dec; none there: '
                                          'lanes.yaml, said) or lanes_yaml (its roads)'),
        DeclareLaunchArgument('lanemap', default_value='',
                              description='a tiles folder whose lane layer (lanemap/) every '
                                          'lane part reads (the planner, behaviour, the '
                                          "costmap's lanes): given (refused without a lane "
                                          'layer), or with lane_graph:=lanemap (the default) '
                                          'the tiles beside the lane map, <its folder>/chunks '
                                          '(none there: lanes.yaml, said)'),
        DeclareLaunchArgument('local_chunks', default_value='false',
                              description='with costmap_chunks: true, the local costmap'
                                          "'s static layer from the chunks round the car "
                                          'too, not /map (TODO 175)'),
        DeclareLaunchArgument('go_round', default_value='true',
                              description='with behaviour and things: go round what stands '
                                          'in a lane (the pass into the other lane); false: '
                                          'wait behind it, as on the real car (Ben, 23 Dec)'),
        DeclareLaunchArgument('people', default_value='true',
                              description='with behaviour and things: the stop for people, a '
                                          "person's reachable circle against the car's path "
                                          'before it can stop (docs/stopping.md); false: the '
                                          '10 m hold for them, as before 29 Nov'),
        DeclareLaunchArgument('things', default_value='false',
                              description='true (with lidar:=true): aav_things, the cubes as '
                                          'tracked things on /world/things (voxels runs too)'),
        DeclareLaunchArgument('costmap', default_value=vehicle.DEFAULT_COSTMAP,
                              description='own: aav_costmap, our costmaps, on '
                                          "/drivers/nav/costmap/* (Nav2's went, 17 Nov). "
                                          'docs/own-costmap.md'),
        DeclareLaunchArgument('navigator', default_value=vehicle.DEFAULT_NAVIGATOR,
                              description="own: aav_navigator, under Nav2's action "
                                          'names (bt_navigator went, 17 Nov). '
                                          'docs/own-navigator.md'),
        DeclareLaunchArgument('smoother', default_value=vehicle.DEFAULT_SMOOTHER,
                              description="own: aav_smoother's car_smoother, under "
                                          "velocity_smoother's name: the turn rate from where "
                                          "the wheels can be (Nav2's went, 17 Nov). "
                                          'docs/own-smoother.md'),
        DeclareLaunchArgument('speed_loop', default_value=vehicle.DEFAULT_SPEED_LOOP,
                              description="the spine's speed loop profile the car runs "
                                          '(default, smooth, lqi, firm): the follower and '
                                          "the behaviour planner's models assume it "
                                          '(mpc: not lqi)'),
        DeclareLaunchArgument('trajectory', default_value=vehicle.DEFAULT_TRAJECTORY,
                              description='true (the default since 3 Dec), with behaviour: '
                                          'the behaviour planner also publishes '
                                          '/world/trajectory (the road ahead with a planned '
                                          'speed, acceleration and time); false: none'),
        DeclareLaunchArgument('reference', default_value=vehicle.DEFAULT_REFERENCE,
                              description='where the follower takes its speed from: '
                                          'trajectory (the default since 3 Dec: '
                                          "/world/trajectory's planned speed, with "
                                          'trajectory:=true and behaviour:=true; '
                                          "else the path's) or path "
                                          "(the path's flat speed, the fallback)"),
        DeclareLaunchArgument(car_file.KEEPER_SWITCH, default_value='',
                              description='slots the parts keeper starts itself '
                                          '(follower): part_follower.launch.py left out '
                                          '(sim.launch.py keeper:=true)'),
        DeclareLaunchArgument('car_command', default_value='false',
                              description='true: the follower (mpc) '
                                          'sends its steering angle beside each twist, '
                                          'through the smoother and the stop zone to ego '
                                          '(/drivers/nav/car_cmd); ego.launch.py '
                                          'car_command:=true reads it. A challenger, 1 Dec'),
        DeclareLaunchArgument('tracker', default_value=vehicle.DEFAULT_TRACKER,
                              description='the path follower (mpc: aav_mpc, the one '
                                          'MPC with its barriers): ' +
                                          ', '.join(vehicle.TRACKERS) +
                                          '. docs/trials.md'),
        DeclareLaunchArgument('map_correction', default_value='slow',
                              description='with a tracker: slow (the default since 29 Nov, '
                                          'Ben: it cut the straight-line wander 3 to 4 '
                                          'times), the held map -> odom slewed toward the '
                                          'newest; newest, each new path by the newest'),
        DeclareLaunchArgument('amcl', default_value='false',
                              description='true (with lidar:=true): AMCL as a trial, '
                                          'scored only: /localization/amcl/pose'),
        DeclareLaunchArgument('amcl_impl', default_value=vehicle.DEFAULT_AMCL_IMPL,
                              description='rust: which AMCL (aav_amcl; stock nav2_amcl '
                                          'removed 20 Nov)'),
        DeclareLaunchArgument('amcl_x', default_value='0.0',
                              description="m, map frame: AMCL's start"),
        DeclareLaunchArgument('amcl_y', default_value='0.0',
                              description="m, map frame: AMCL's start"),
        DeclareLaunchArgument('amcl_yaw', default_value='0.0',
                              description="rad from east: AMCL's start heading"),
        DeclareLaunchArgument('amcl_map', default_value='',
                              description="empty: AMCL reads Nav2's /map; else a map YAML "
                                          'of its own, on /localization/amcl/map (the '
                                          "test lot's: maps/example_lot_amcl.yaml)"),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),
        # Watching ROS itself (aav_watch; docs/designs/2026-12-21_watching-ros.md).
        *[DeclareLaunchArgument(name, default_value=watching.DEFAULTS[name],
                                description=text)
          for name, text in watching.SWITCHES.items()],
        OpaqueFunction(function=nodes),
    ])
