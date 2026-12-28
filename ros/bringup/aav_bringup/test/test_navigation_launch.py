"""
aav_navigation's navigation.launch.py: our nodes (Nav2 deleted, 17 Nov), reversing, speed.

Each test runs the launch file's own setup with some arguments, then reads what each node
would get: the rewritten copy of nav2.yaml (the blocks our ports read, in Nav2's layout),
or a node's own parameters. Nothing starts: no ROS. The car is forward only; reversing:=true
(the simulator, the bench) lets it plan, follow and back up in reverse, at vehicle.yaml's
max_reverse_speed.
"""

import importlib.util
import json
import os

from aav_description import vehicle
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import IncludeLaunchDescription
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from launch_ros.utilities import evaluate_parameters
from launch_tree import expand
import pytest
import yaml


def load(package, name):
    path = os.path.join(get_package_share_directory(package), 'launch', name)
    spec = importlib.util.spec_from_file_location(name.replace('.', '_'), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


NAV = load('aav_navigation', 'navigation.launch.py')
# The installed empty map: the lattice (the default planner) reads its cells.
EMPTY_MAP = os.path.join(get_package_share_directory('aav_navigation'), 'maps', 'empty.yaml')
SIM = load('aav_bringup', 'sim.launch.py')
CAR = load('aav_bringup', 'car.launch.py')
BENCH = load('aav_bringup', 'bench.launch.py')
REVERSE = float(vehicle.load()['vehicle']['max_reverse_speed'])


def context_for(launch_file, **args):
    """Return a launch context with the file's defaults, and these arguments on top."""
    context = LaunchContext()
    for declared in launch_file.generate_launch_description().get_launch_arguments():
        context.launch_configurations[declared.name] = perform_substitutions(
            context, declared.default_value)
    context.launch_configurations.update(args)
    return context


def settings(**args):
    """Return {block: its ros__parameters}: the rewritten nav2.yaml the nodes read."""
    return {name: block['ros__parameters'] for name, block in whole_file(**args).items()
            if 'ros__parameters' in block}


def whole_file(**args):
    """Return the whole rewritten nav2.yaml, as the smoother (and lidar_scan) load it."""
    context = context_for(NAV, **{'map': EMPTY_MAP, **args})
    for a in NAV.nodes(context):
        if isinstance(a, Node) and a._Node__node_name == 'velocity_smoother':
            for p in a._Node__parameters:
                if isinstance(p, ParameterFile):
                    with open(p.evaluate(context)) as f:
                        return yaml.safe_load(f)
    raise AssertionError('no velocity_smoother')


def sent_to_navigation(launch_file, **args):
    """Return the arguments a bringup file gives navigation.launch.py."""
    for a in launch_file.launch_setup(context_for(launch_file, **args)):
        if isinstance(a, IncludeLaunchDescription):
            # Loading the file expands its path.
            a.launch_description_source.get_launch_description(LaunchContext())
            if os.path.basename(a.launch_description_source.location) == 'navigation.launch.py':
                return dict(a.launch_arguments)
    raise AssertionError('navigation.launch.py is not included')


def test_forward_only_by_default():
    s = settings()
    assert s['planner_server']['GridBased']['allow_reverse_expansion'] is False
    assert s['controller_server']['FollowPath']['allow_reversing'] is False
    assert s['velocity_smoother']['min_velocity'][0] == 0.0
    assert json.loads(given(nav_nodes()['navigator'])['settings'])['backup'] is None


def test_reversing_plans_follows_and_backs_up_at_the_cars_reverse_speed():
    s = settings(reversing='true')
    assert s['planner_server']['GridBased']['allow_reverse_expansion'] is True
    assert s['controller_server']['FollowPath']['allow_reversing'] is True
    assert s['velocity_smoother']['min_velocity'] == pytest.approx([-REVERSE, 0.0, -1.0])
    backup = json.loads(given(nav_nodes(reversing='true')['navigator'])['settings'])['backup']
    assert backup['speed'] == pytest.approx(REVERSE / 2)
    # TODO 319: far enough that the lidar sees what held the car, though the follower
    # stops up to its 1 m goal tolerance short (3.94 + 1.0 m on today's car).
    assert backup['distance'] == pytest.approx(4.94)
    # Never blind (A37): the strip the body sweeps, checked on the local costmap.
    assert backup['rear'] == pytest.approx(0.40)
    assert backup['half_width'] == pytest.approx(1.015 / 2 + 0.1)


def test_a_faster_follower_keeps_reversing_slow():
    s = settings(reversing='true', max_speed='3')
    assert s['controller_server']['FollowPath']['desired_linear_vel'] == 3.0
    assert s['velocity_smoother']['max_velocity'][0] == 3.0
    assert s['velocity_smoother']['min_velocity'][0] == pytest.approx(-REVERSE)


def test_who_may_reverse():
    # Gazebo and the bench: yes. The car too since 1 Nov (Ben: "reverse and uturn should be
    # in"), where the lidar sees behind (test_car_launch.py).
    assert sent_to_navigation(SIM)['reversing'] == 'true'
    assert sent_to_navigation(SIM, reversing='false')['reversing'] == 'false'
    assert sent_to_navigation(SIM, sim_speed='3')['max_speed'] == '3'
    assert sent_to_navigation(BENCH)['reversing'] == 'true'
    assert sent_to_navigation(CAR, machine='all')['reversing'] == 'true'
    assert sent_to_navigation(CAR, machine='all', reversing='false')['reversing'] == 'false'


def local_costmap(**args):
    return whole_file(**args)['local_costmap']['local_costmap']['ros__parameters']


def ghost_nodes(**args):
    """Return the ghost_obstacle nodes navigation.launch.py starts with these arguments."""
    context = context_for(NAV, map=EMPTY_MAP, **args)
    return [a for a in NAV.nodes(context)
            if isinstance(a, Node) and a._Node__node_name == 'ghost_obstacle']


def test_no_ghost_unless_asked_for():
    # The radar alone, so the stop zone runs: and reads no ghost.
    monitor = settings(radar='true')['collision_monitor']
    assert 'ghost' not in monitor['observation_sources']
    assert 'ghost_layer' not in local_costmap()['plugins']
    assert ghost_nodes() == []


def test_the_ghost_adds_its_own_layer_and_source_beside_the_real_sensors():
    s = settings(radar='true', lidar='true', ghost='true')
    assert s['collision_monitor']['observation_sources'] == ['radar', 'lidar', 'ghost']
    assert s['collision_monitor']['ghost']['topic'] == '/safety/ghost/scan'
    local = local_costmap(radar='true', lidar='true', ghost='true')
    assert local['plugins'].index('ghost_layer') < local['plugins'].index('inflation_layer')
    # Its own layer reads only the ghost: its clearing can't touch the radar's or lidar's.
    assert local['ghost_layer']['observation_sources'] == 'ghost'
    assert local['ghost_layer']['ghost']['topic'] == '/safety/ghost/scan'
    assert local['obstacle_layer']['observation_sources'] == 'radar'
    assert local['lidar_layer']['observation_sources'] == 'lidar'
    assert len(ghost_nodes(ghost='true')) == 1
    # Rust, the only one since 22 Dec (the Python one's tag: save/ghost-obstacle-py-2026-12-22).
    assert [n._Node__package for n in ghost_nodes(ghost='true')] == ['aav_ghost']


def test_the_ghost_alone_brings_the_stop_zone():
    context = context_for(NAV, map=EMPTY_MAP, ghost='true')
    names = [a._Node__node_name for a in NAV.nodes(context) if isinstance(a, Node)]
    assert 'stop_zone' in names and 'collision_monitor' not in names


def test_who_may_have_a_ghost():
    # Off everywhere unless asked for; the launch argument reaches Nav2.
    assert sent_to_navigation(SIM)['ghost'] == 'false'
    sim = sent_to_navigation(SIM, ghost='true')
    assert (sim['ghost'], sim['stop_zone']) == ('true', 'true')
    assert sent_to_navigation(CAR, machine='all')['ghost'] == 'false'
    car = sent_to_navigation(CAR, machine='all', ghost='true')
    assert (car['ghost'], car['stop_zone']) == ('true', 'true')
    # One ghost_obstacle (Rust): no switch to pass on.
    assert 'ghost_impl' not in sim and 'ghost_impl' not in car


def bench_lidar_parts(**args):
    """Return (the mock_lidar node's parameters, sensors.launch.py's arguments) from bench."""
    mock, sensors = None, None
    for a in BENCH.launch_setup(context_for(BENCH, **args)):
        if isinstance(a, Node) and a._Node__node_name == 'mock_lidar':
            # Normalised: each name and value is a tuple of substitutions.
            context = LaunchContext()
            mock = {perform_substitutions(context, k): v
                    for k, v in a._Node__parameters[-1].items()}
        elif isinstance(a, IncludeLaunchDescription):
            a.launch_description_source.get_launch_description(LaunchContext())
            if os.path.basename(a.launch_description_source.location) == 'sensors.launch.py':
                sensors = dict(a.launch_arguments)
    return mock, sensors


def test_the_bench_lidar_feeds_the_cars_own_driver_and_nav2():
    assert bench_lidar_parts() == (None, None)
    assert sent_to_navigation(BENCH)['lidar'] == 'false'
    mock, sensors = bench_lidar_parts(lidar='true')
    # mock_lidar sends where the stock driver listens: this computer, not the real 2368.
    assert sensors['lidar'] == 'true' and sensors['lidar_ip'] == '127.0.0.1'
    assert sensors['lidar_port'] == '2369' == str(mock['port'])
    assert sensors['imu'] == sensors['gps'] == 'false'      # the bench's mocks stand there
    assert sent_to_navigation(BENCH, lidar='true')['lidar'] == 'true'


def test_the_camera_guards_the_stop_zone_only_where_asked():
    # camera_obstacles alone: the costmap reads it, the stop zone doesn't (a bench or a
    # simulator with no people detector would never move: a silent source stops the car).
    costmap_only = whole_file(camera_obstacles='true', radar='true')
    sources = costmap_only['collision_monitor']['ros__parameters']['observation_sources']
    assert not {'camera', 'camera_rear'} & set(sources)
    guarded = whole_file(camera_obstacles='true', camera_guard='true', radar='true')
    zone = guarded['collision_monitor']['ros__parameters']
    assert {'camera', 'camera_rear'} <= set(zone['observation_sources'])
    # The rear camera's own: silent, it stops the car, whatever the front ones send.
    assert zone['camera_rear']['topic'] == '/perception/camera_obstacles/rear'


# --- the trials (docs/trials.md): tracker:= and amcl:= -----------------------------------

def nav_nodes(**args):
    """
    Return each node navigation.launch.py starts with these arguments, by name.

    The lidar's and radar's nodes each as its own program (lidar_group:=false) unless the
    test asks for the group: their own tests look at each one's Node.
    """
    context = context_for(NAV, **{'map': EMPTY_MAP, 'lidar_group': 'false', **args})
    # The follower is in part_follower.launch.py, which navigation includes: open it.
    return {a._Node__node_name: a for a in expand(NAV.nodes(context), context)
            if isinstance(a, Node)}


def remaps(node):
    context = LaunchContext()
    return [(perform_substitutions(context, a), perform_substitutions(context, b))
            for a, b in node._Node__remappings]


def given(node):
    """Return the node's parameters given as values (not files), as one dict."""
    found = {}
    for p in evaluate_parameters(LaunchContext(), node._Node__parameters):
        if isinstance(p, dict):
            found.update(p)
    return found


def test_the_mpc_follows():
    # The MPC is the default since 13 Dec, the only follower since 15 Dec.
    nodes = nav_nodes()
    assert 'mpc' in nodes and 'mppi' not in nodes and 'track' not in nodes
    for nav2 in ('controller_server', 'planner_server', 'bt_navigator', 'behavior_server',
                 'waypoint_follower', 'collision_monitor', 'lifecycle_manager_navigation'):
        assert nav2 not in nodes, nav2


def test_a_tracker_takes_follow_path_with_nav2s_own_checks():
    nodes = nav_nodes(tracker='mpc', max_speed='3')
    assert 'track' not in nodes
    p = given(nodes['mpc'])
    assert p['cruise_speed'] == 3.0
    assert p['xy_goal_tolerance'] == 1.0 and p['yaw_goal_tolerance'] == 0.75
    assert p['odom_topic'] == '/localization/odom/local'
    assert p['stamped'] is True


def test_bad_trackers_and_reversing_trackers_are_refused():
    with pytest.raises(ValueError, match='pick one of'):
        nav_nodes(tracker='none')                       # Nav2's controller_server went
    # Every tracker reverses now: mpc too since 20 Nov (TODO 213).
    rs = given(nav_nodes(tracker='mpc', reversing='true')['mpc'])
    assert rs['max_reverse_speed'] > 0
    assert given(nav_nodes(tracker='mpc')['mpc'])['max_reverse_speed'] == 0.0
    # The Python MPCs went on 3 Dec (the one MPC); the _lag names on 13 Dec; mppi 15 Dec.
    for gone in ('mpc_full', 'mpc_lag', 'mpc_lag_rs', 'mppi_lag', 'mppi'):
        with pytest.raises(ValueError, match='pick one of'):
            nav_nodes(tracker=gone)


def test_map_correction_newest_turns_the_followers_slew_off():
    # TODO 186: a switch of its own (a rate set here would lose to the node's own file).
    # slow is the default since 29 Nov (Ben: the straight-line wander cut 3 to 4 times).
    p = given(nav_nodes(tracker='mpc')['mpc'])
    assert p['map_correction'] is True
    p = given(nav_nodes(tracker='mpc', map_correction='newest')['mpc'])
    assert p['map_correction'] is False and 'map_correction_speed' not in p
    with pytest.raises(ValueError, match='slow or newest'):
        nav_nodes(tracker='mpc', map_correction='fast')
    # The sim's stack picks it (15 Nov, TODO 168): slow for both since 29 Nov; by hand wins.
    assert sent_to_navigation(SIM)['map_correction'] == 'slow'
    assert sent_to_navigation(SIM, stack='best')['map_correction'] == 'slow'
    assert sent_to_navigation(SIM, map_correction='newest')['map_correction'] == 'newest'
    assert sent_to_navigation(SIM, stack='best',
                              map_correction='slow')['map_correction'] == 'slow'


def test_every_model_of_the_car_gets_the_speed_loop_asked_for():
    # TODO 163: the follower and the behaviour planner predict the loop the car runs.
    assert given(nav_nodes(tracker='mpc')['mpc'])['mpc.speed_loop'] == 'default'
    firm = nav_nodes(tracker='mpc', speed_loop='firm', behaviour='true')
    assert given(firm['mpc'])['mpc.speed_loop'] == 'firm'
    assert given(firm['behaviour'])['speed_loop'] == 'firm'
    # The MPC can't run the LQI, so the launch says so.
    with pytest.raises(ValueError, match='PI'):
        nav_nodes(tracker='mpc', speed_loop='lqi')
    with pytest.raises(ValueError, match='speed_loop:=fast'):
        nav_nodes(tracker='mpc', speed_loop='fast')


def test_the_sim_and_the_bench_pass_their_speed_loop_on():
    assert sent_to_navigation(SIM)['speed_loop'] == 'default'
    assert sent_to_navigation(SIM, speed_loop='firm')['speed_loop'] == 'firm'
    assert sent_to_navigation(BENCH, nav='true', speed_loop='smooth')['speed_loop'] == 'smooth'
    with pytest.raises(ValueError, match='speed_loop:=fast'):
        sent_to_navigation(SIM, speed_loop='fast')
    # speed_loop_model:= (TODO 163): navigation's models take it, not the car's loop.
    assert sent_to_navigation(SIM, speed_loop='firm',
                              speed_loop_model='smooth')['speed_loop'] == 'smooth'
    assert sent_to_navigation(BENCH, nav='true', speed_loop='firm',
                              speed_loop_model='default')['speed_loop'] == 'default'


def test_the_mpcs_tube_and_barriers_are_its_own():
    # The tube (Ben, 21 Nov) and the barriers' gamma: the node's own yaml, no launch switch
    # (3 Dec, design F1).
    fenced = given(nav_nodes(tracker='mpc')['mpc'])
    for key in ('mpc.tube', 'barriers.gamma', 'barriers.topic'):
        assert key not in fenced, key
    # The ghost's circles only with the ghost (design F5): never subscribed on the car.
    ghosted = given(nav_nodes(tracker='mpc', ghost='true')['mpc'])
    assert ghosted['barriers.topic'] == '/safety/ghost/marker'
    # The corridor (Ben, 26 Nov; a challenger): off unless asked; then the lane map the
    # planner reads, and half the car's width from vehicle.yaml.
    assert 'corridor.lane_map' not in given(nav_nodes(tracker='mpc')['mpc'])
    lanes = os.path.join(get_package_share_directory('aav_sim_models'), 'worlds',
                         'road.lanes.yaml')
    walls = given(nav_nodes(tracker='mpc', mpc_corridor='true',
                            lane_route=lanes)['mpc'])
    assert walls['corridor.lane_map'] == lanes
    # Without the planner's, the behaviour planner's lane map.
    other = given(nav_nodes(tracker='mpc', mpc_corridor='true',
                            lane_map='/x/lanes.yaml')['mpc'])
    assert other['corridor.lane_map'] == '/x/lanes.yaml'
    width = vehicle.load()['vehicle']['body']['width']
    assert walls['corridor.half_width'] == width / 2.0


def test_the_corridor_reads_the_lane_layer_with_lanemap(tmp_path):
    # The lane layer plan, step 5: lanemap:= gives mpc's corridor the tiles' lane layer.
    tiles = tmp_path / 'chunks-1'
    tiles.mkdir()
    (tiles / 'chunks.yaml').write_text('origin: [0, 0]\nsize: 64\nlayers: {lanemap: 3}\n')
    mpc = given(nav_nodes(tracker='mpc', mpc_corridor='true', lane_map='/x/lanes.yaml',
                          lanemap=str(tiles))['mpc'])
    assert mpc['corridor.lanemap'] == str(tiles) and 'corridor.lane_map' not in mpc
    # Without mpc_corridor: no corridor, lane layer or not.
    off = given(nav_nodes(tracker='mpc', lanemap=str(tiles))['mpc'])
    assert 'corridor.lanemap' not in off


def test_the_one_mpc_is_calm_and_fenced_from_its_own_yaml():
    # 3 Dec: no launch switch picks a variant; the node's yaml holds every part, on.
    plain = given(nav_nodes(tracker='mpc')['mpc'])
    for key in ('mpc.reference', 'mpc.lateral_jerk', 'barriers.topic',
                'barriers.things_topic'):
        assert key not in plain, key
    path = os.path.join(get_package_share_directory('aav_mpc'), 'config',
                        'mpc.yaml')
    with open(path) as f:
        own = yaml.safe_load(f)['mpc']['ros__parameters']
    assert own['mpc']['reference'] == 'smooth'
    # The sideways jerk's weight, tuned 13 Dec (campus sway 0.106 to 0.093, its lane kept).
    assert own['mpc']['lateral_jerk'] == 0.1
    assert 'topic' not in own['barriers']      # the launch's, with ghost:=true only
    assert own['barriers']['things_topic'] == '/world/things'
    # The tube, tuned 21 Nov (University Drive's sway 0.251 to 0.160), and the barriers'
    # share of the room a tick: tuned here now, the launch switches gone (design F1).
    assert own['mpc']['tube'] == 0.3
    assert 0.0 < own['barriers']['gamma'] <= 1.0
    declared = [a.name for a in NAV.generate_launch_description().get_launch_arguments()]
    for gone in ('mpc_reference', 'mpc_lateral_jerk', 'mpc_barriers', 'live_swap',
                 'mpc_tube', 'mpc_barrier_gamma'):
        assert gone not in declared, gone
    # No lane map: the tube only.
    alone = given(nav_nodes(tracker='mpc', mpc_corridor='true')['mpc'])
    assert 'corridor.lane_map' not in alone
    with pytest.raises(ValueError, match='mpc_corridor'):
        nav_nodes(tracker='mpc', mpc_corridor='yes')


def test_the_strong_smoother_reaches_the_planner():
    # TODO 168: plan_smoothing:=strong gives our planner the smoother's weights.
    s = json.loads(given(nav_nodes(planner='own')['planner'])['settings'])
    assert 'smoother' not in s
    s = json.loads(given(nav_nodes(planner='own', plan_smoothing='strong')['planner'])[
        'settings'])
    assert s['smoother'] == vehicle.PLAN_SMOOTHINGS['strong']
    with pytest.raises(ValueError, match='plan_smoothing'):
        nav_nodes(planner='own', plan_smoothing='soft')


def test_goal_snap_reaches_our_planner_off_by_default():
    s = json.loads(given(nav_nodes(planner='own')['planner'])['settings'])
    assert s['goal_snap'] == 'off'
    s = json.loads(given(nav_nodes(planner='own', goal_snap='line')['planner'])['settings'])
    assert s['goal_snap'] == 'line'
    with pytest.raises(ValueError, match='goal_snap:='):
        nav_nodes(planner='own', goal_snap='lane')


def test_the_behaviour_planner_slows_for_the_kerbs_with_kerbs_on():
    # TODO 219: kerbs:=true (with the lidar) gives the behaviour planner the steps.
    assert given(nav_nodes(behaviour='true', lidar='true')['behaviour'])['kerbs'] is False
    on = given(nav_nodes(behaviour='true', lidar='true', kerbs='true')['behaviour'])
    assert on['kerbs'] is True
    # No lidar, no steps.
    assert given(nav_nodes(behaviour='true', kerbs='true')['behaviour'])['kerbs'] is False


def test_amcl_needs_the_lidar_and_never_publishes_map_to_odom():
    with pytest.raises(ValueError, match='lidar:=true'):
        nav_nodes(amcl='true')
    assert 'amcl' not in nav_nodes(lidar='true')
    nodes = nav_nodes(lidar='true', amcl='true', amcl_y='2.5', amcl_yaw='0.3')
    amcl = nodes['amcl']
    assert ('amcl_pose', '/localization/amcl/pose') in remaps(amcl)
    start = given(amcl)
    assert start['set_initial_pose'] is True
    assert (start['initial_pose.x'], start['initial_pose.y'], start['initial_pose.yaw']) == (
        0.0, 2.5, 0.3)
    config = os.path.join(get_package_share_directory('aav_navigation'), 'config', 'amcl.yaml')
    with open(config) as f:
        file = yaml.safe_load(f)['amcl']['ros__parameters']
    assert file['tf_broadcast'] is False
    assert file['scan_topic'] == '/sensors/lidar/scan' and file['base_frame_id'] == 'base_link'
    # Ours by default (TODO 231): a plain node, so no lifecycle manager at all.
    assert amcl._Node__package == 'aav_amcl'
    assert 'lifecycle_manager_localization' not in nodes
    assert 'lifecycle_manager_navigation' not in nodes
    assert 'amcl_map_server' not in nodes and 'map_topic' not in start   # our /map
    # What the launch file sets must not be in the file too: under sim.launch.py's global
    # use_sim_time (SetParameter) the file's value wins, and AMCL read Nav2's /map.
    own = given(nav_nodes(lidar='true', amcl='true', amcl_map='/maps/lot_amcl.yaml')['amcl'])
    assert not set(own) & set(file)


def test_amcl_may_have_a_map_of_its_own():
    nodes = nav_nodes(lidar='true', amcl='true', amcl_map='/maps/lot_amcl.yaml')
    served = given(nodes['amcl_map_server'])
    assert served['yaml_filename'] == '/maps/lot_amcl.yaml'
    assert served['topic_name'] == given(nodes['amcl'])['map_topic'] == '/localization/amcl/map'
    # Our map server keeps /map; AMCL's is ours too, not a lifecycle node.
    assert nodes['amcl_map_server']._Node__package == 'aav_costmap'


def test_amcl_impl_is_ours_only():
    # Stock nav2_amcl, the last of Nav2, went on 20 Nov (TODO 232, tag save/nav2-amcl).
    for impl in ('stock', 'python'):
        with pytest.raises(ValueError, match='amcl_impl'):
            nav_nodes(lidar='true', amcl='true', amcl_impl=impl)


def test_the_sim_passes_the_trials_on_and_checks_them():
    # Ours by default (stack:=ours): the MPC, the champion too (stack:=best), 13 Dec.
    assert sent_to_navigation(SIM)['tracker'] == 'mpc'
    assert sent_to_navigation(SIM, stack='best')['tracker'] == 'mpc'
    assert 'live_swap' not in sent_to_navigation(SIM)     # went with aav_track, 3 Dec
    # mpc reverses too since 20 Nov (TODO 213).
    assert sent_to_navigation(SIM, tracker='mpc')['tracker'] == 'mpc'
    with pytest.raises(ValueError, match='world:=test_lot'):
        sent_to_navigation(SIM, amcl='true')            # the empty world: no real map
    with pytest.raises(ValueError, match='world:=test_lot'):
        sent_to_navigation(SIM, world='test_lot', lidar='false', amcl='true')
    sent = sent_to_navigation(SIM, world='test_lot', amcl='true', start_y='4.0',
                              start_yaw='1.0')
    assert (sent['amcl'], sent['lidar']) == ('true', 'true')
    assert (sent['amcl_y'], sent['amcl_yaw']) == ('4.0', '1.0')
    assert sent['amcl_impl'] == 'rust'
    assert sent['amcl_map'].endswith('maps/example_lot_amcl.yaml')
    assert os.path.exists(sent['amcl_map'])
    assert sent_to_navigation(SIM, world='test_lot')['amcl_map'] == ''


# Our planner (aav_planner): Nav2's lattice ported. Lattice reads the map's file, so these
# tests give a real one.
def test_our_planner_plans_for_the_navigator_on_our_global_costmap():
    nodes = nav_nodes(reversing='true')
    assert given(nodes['navigator'])['planner_action'] == vehicle.OWN_PLANNER_ACTION
    p = given(nodes['planner'])
    s = json.loads(p['settings'])
    assert s['allow_reverse_expansion'] is True
    assert s['lattice_filepath'].endswith('lattice_ackermann.json')
    assert p['costmap_topic'] == '/drivers/nav/costmap/global_raw'
    assert p['costmap_updates_topic'] == ''
    assert p['is_path_valid_service'] == '/is_path_valid'


def test_our_planner_always_joins_the_lane_smoothly(tmp_path):
    # Ben, 2 Dec: "Smooth seems like the best choice. Lets remove the others": the smooth
    # join, over about 3 s at max_speed, is the only one since 3 Dec; no lane_join:=.
    lanes = tmp_path / 'lanes.yaml'
    lanes.write_text('roads:\n- name: road\n  width: 4.5\n  points: [[0, 0], [50, 0]]\n')

    def block(**args):
        return json.loads(given(nav_nodes(planner='own', lane_route=str(lanes), **args)[
            'planner'])['settings'])['lanes']
    assert 'join' not in block() and block()['join_speed'] == 1.0
    assert block(max_speed='2.5')['join_speed'] == 2.5
    assert 'lane_join' not in [
        a.name for a in NAV.generate_launch_description().get_launch_arguments()]


def test_lane_graph_lanemap_gives_our_planner_the_lane_layers_folder(tmp_path):
    # The lane layer plan, step 3: lane_graph:=lanemap (the default since step 9, 22 Dec):
    # the planner reads a tiles folder's lanemap/ (lanemap:=, else the tiles beside the lane
    # map). A folder typed by hand without a lane layer is refused at the start, as the
    # planner itself would; the tiles beside without one: lanes.yaml's roads, said.
    folder = tmp_path / 'campus'
    (folder / 'chunks').mkdir(parents=True)
    (folder / 'chunks-1').mkdir()
    lanes = folder / 'lanes.yaml'
    lanes.write_text('roads:\n- name: road\n  width: 4.5\n  points: [[0, 0], [50, 0]]\n')
    (folder / 'chunks' / 'chunks.yaml').write_text('origin: [0, 0]\nsize: 64\n')
    (folder / 'chunks-1' / 'chunks.yaml').write_text(
        'origin: [0, 0]\nsize: 64\nlayers: {lanemap: 3}\n')

    def block(**args):
        return json.loads(given(nav_nodes(planner='own', lane_route=str(lanes), **args)[
            'planner'])['settings'])['lanes']
    assert block(lane_graph='lanemap', lanemap=str(folder / 'chunks-1'))['lanemap'] == str(
        folder / 'chunks-1')
    with pytest.raises(ValueError, match='no lane layer there'):
        block(lane_graph='lanemap', lanemap=str(folder / 'chunks'))
    assert block(lane_graph='lanemap')['roads'][0]['name'] == 'road'
    assert block()['roads'][0]['name'] == 'road'
    (folder / 'chunks' / 'chunks.yaml').write_text(
        'origin: [0, 0]\nsize: 64\nlayers: {lanemap: 3}\n')
    assert block()['lanemap'] == str(folder / 'chunks')
    # Lanelet2's .osm at run time went on 18 Dec (the lane layer plan's step 10).
    with pytest.raises(ValueError, match='lane_graph:=lanelet2: one of lanes_yaml, lanemap'):
        block(lane_graph='lanelet2')
    assert 'lanes_from' not in [
        a.name for a in NAV.generate_launch_description().get_launch_arguments()]


def test_the_lane_layer_reaches_behaviour_and_the_costmap_with_the_planner(tmp_path):
    # The lane layer plan, step 4: with lanemap:= (or lane_graph:=lanemap) behaviour's road
    # ahead and stop lines and the costmap's lanes come from the same tiles folder.
    folder = tmp_path / 'campus'
    (folder / 'chunks-1').mkdir(parents=True)
    lanes = folder / 'lanes.yaml'
    lanes.write_text('roads:\n- name: road\n  width: 4.5\n  points: [[0, 0], [50, 0]]\n')
    (folder / 'chunks-1' / 'chunks.yaml').write_text(
        'origin: [0, 0]\nsize: 64\nlayers: {lanemap: 3}\n')
    tiles = str(folder / 'chunks-1')
    nodes = nav_nodes(planner='own', nav_group='false', behaviour='true', lane_route=str(lanes),
                      lane_costs=str(lanes), lane_graph='lanemap', lanemap=tiles)
    assert given(nodes['behaviour'])['lanemap'] == tiles
    assert json.loads(given(nodes['costmap'])['global'])['lanes'] == {
        'lanemap': tiles, 'source': 'map'}
    assert json.loads(given(nodes['planner'])['settings'])['lanes']['lanemap'] == tiles
    # Without it: lanes.yaml, as before.
    plain = nav_nodes(planner='own', nav_group='false', behaviour='true', lane_costs=str(lanes))
    assert given(plain['behaviour'])['lanemap'] == ''
    assert 'roads' in json.loads(given(plain['costmap'])['global'])['lanes']


def test_planner_search_hybrid_gives_our_planner_the_hybrid_a_star_block():
    # planner_search:=hybrid (TODO 178): ours runs Hybrid-A* on nav2.yaml's GridBased block.
    for reversing, model in (('false', 'DUBIN'), ('true', 'REEDS_SHEPP')):
        s = json.loads(given(nav_nodes(planner='own', planner_search='hybrid',
                                       reversing=reversing)['planner'])['settings'])
        assert s['search'] == 'hybrid'
        assert s['motion_model_for_search'] == model
        assert s['angle_quantization_bins'] == 72
        assert s['non_straight_penalty'] == 1.2 and s['change_penalty'] == 0.0
        assert 'lattice_filepath' not in s
    # The default stays the lattice; another planner can't take the switch.
    s = json.loads(given(nav_nodes(planner='own')['planner'])['settings'])
    assert 'search' not in s
    with pytest.raises(ValueError, match='pick one of'):
        nav_nodes(planner='lattice')                     # Nav2's lattice went
    with pytest.raises(ValueError, match='pick one of'):
        nav_nodes(planner='own', planner_search='rrt')


def test_our_navigator_serves_nav2s_action_names():
    nodes = nav_nodes()
    assert 'bt_navigator' not in nodes and 'waypoint_follower' not in nodes
    p = given(nodes['navigator'])
    assert p['planner_action'] == vehicle.OWN_PLANNER_ACTION
    assert p['planner_through_action'] == vehicle.OWN_PLANNER_THROUGH_ACTION
    assert p['follow_action'] == '/follow_path'
    assert p['clear_local'] == '/drivers/nav/costmap/clear_entirely_local'
    assert p['clear_global'] == '/drivers/nav/costmap/clear_entirely_global'
    assert p['backup_action'] == ''
    assert p['navsat_file'].endswith('aav_localization/config/navsat.yaml')
    s = json.loads(p['settings'])
    assert (s['backup'], s['retries'], s['waypoints']) == (None, 6, 'pass_through')
    assert s['replan_period'] == pytest.approx(1.0)
    once = json.loads(given(nav_nodes(replan_hz='0')['navigator'])['settings'])
    assert once['replan_period'] == pytest.approx(1.0 / vehicle.REPLAN_ONCE_HZ)
    assert s['replan_from'] == 'path'   # the default since 3 Dec (Ben, 2 Dec)
    car = json.loads(given(nav_nodes(replan_from='car')['navigator'])['settings'])
    assert car['replan_from'] == 'car'
    with pytest.raises(ValueError, match='replan_from:='):
        nav_nodes(replan_from='goal')
    with pytest.raises(ValueError, match='navigator:='):
        nav_nodes(navigator='nav2')
    # Nav2's names: no goal sender knows the navigator changed.
    assert vehicle.navigator_action('follow_gps_waypoints') == '/follow_gps_waypoints'
    assert vehicle.navigator_action('navigate_to_pose') == '/navigate_to_pose'


def test_the_map_is_ours_latched_from_the_map_file():
    node = nav_nodes()['map_server']
    assert (node._Node__package, node._Node__node_executable) == ('aav_costmap', 'map_server')
    p = given(node)
    assert (p['yaml_filename'], p['topic_name'], p['frame_id']) == (EMPTY_MAP, '/map', 'map')


def test_our_smoother_runs_under_velocity_smoothers_name():
    ours = nav_nodes()['velocity_smoother']
    assert ours._Node__package == 'aav_smoother'
    assert ours._Node__node_executable == 'car_smoother'
    assert remaps(ours) == [('cmd_vel', 'cmd_vel_nav'),
                            ('cmd_vel_smoothed', '/drivers/nav/cmd_vel')]
    p = given(ours)
    cfg = vehicle.load()
    assert p['vehicle_yaml'] == vehicle.config_path()
    assert p['steering_rate'] <= float(cfg['actuators']['steer_rate'])
    assert p['min_speed_for_steering'] > 0.0
    assert any(isinstance(x, ParameterFile) for x in ours._Node__parameters)
    with pytest.raises(ValueError, match='smoother:='):
        nav_nodes(smoother='nav2')
    assert sent_to_navigation(SIM)['smoother'] == 'own'
    assert sent_to_navigation(CAR, machine='all')['smoother'] == 'own'


def test_the_stop_zone_sits_between_the_smoother_and_twist_mux():
    nodes = nav_nodes(radar='true', lidar='true')
    zone = nodes['stop_zone']
    assert zone._Node__package == 'aav_stop_zone'
    p = given(zone)
    assert (p['cmd_in'], p['cmd_out']) == ('/control/cmd_vel_smoothed', '/drivers/nav/cmd_vel')
    assert (p['state'], p['status'], p['box']) == (
        '/safety/stop_zone/state', '/safety/stop_zone/status', '/safety/stop_zone/box')
    assert remaps(nodes['velocity_smoother'])[1] == (
        'cmd_vel_smoothed', '/control/cmd_vel_smoothed')
    s = json.loads(p['settings'])
    assert [x['name'] for x in s['sources']] == ['radar', 'lidar']
    assert s['min_points'] == 3
    # The stop hold keeps its stops (twist_mux's stop_zone lock).
    assert 'stop_hold' in nodes
    # No sensor, no zone: the smoother sends straight to twist_mux.
    assert 'stop_zone' not in nav_nodes()
    assert nav_nodes(stop_zone='false', radar='true').get('stop_zone') is None


def test_the_guard_judges_every_program_beside_the_stop_zone():
    # Ben, 24 Dec: the same zone on what twist_mux passes, for a lock over every program.
    nodes = nav_nodes(radar='true', lidar='true')
    guard = given(nodes['program_stop_zone'])
    assert (guard['cmd_in'], guard['cmd_out'], guard['guard']) == (
        '/control/cmd_vel', '/drivers/guard/cmd_vel', True)      # its zeros (27 Dec)
    assert guard['state'] == '/safety/program_stop_zone/state'
    assert guard['settings'] == given(nodes['stop_zone'])['settings'], 'the same box'
    assert dict(remaps(nodes['program_stop_hold'])) == {
        '/safety/stop_zone/state': '/safety/program_stop_zone/state',
        '/safety/stop_hold/lock': '/safety/program_stop_hold/lock'}
    assert 'program_stop_zone' not in nav_nodes(radar='true', program_zone='false')
    assert 'program_stop_zone' not in nav_nodes(), 'no zone, no guard'
    assert 'program_stop_zone' not in nav_nodes(stop_zone='false', program_zone='true')


def test_the_car_runs_ours():
    sent = sent_to_navigation(CAR, machine='all')
    assert (sent['navigator'], sent['costmap'], sent['smoother'], sent['planner']) == (
        'own', 'own', 'own', 'own')
    assert sent['stop_zone'] == 'true'
    # On the ground the guard runs; on stands the lidar sees the garage: off.
    assert sent['program_zone'] == 'true'
    assert sent_to_navigation(CAR, machine='all', stands='true')['program_zone'] == 'false'
    assert sent_to_navigation(CAR, machine='all', target='stands')['program_zone'] == 'false'
    assert sent_to_navigation(CAR, machine='all', reversing='false')['planner'] == 'own'


def test_bad_planners_are_refused():
    with pytest.raises(ValueError, match='pick one of'):
        nav_nodes(planner='rrt')


def test_the_sim_passes_its_planner_and_the_car_only_ours():
    assert sent_to_navigation(SIM)['planner'] == 'own'            # ours, the default
    for planner in vehicle.PLANNERS:
        assert sent_to_navigation(SIM, planner=planner)['planner'] == planner
    for planner in set(vehicle.PLANNERS) - set(vehicle.CAR_PLANNERS):
        with pytest.raises(ValueError, match='turning radius'):
            sent_to_navigation(CAR, machine='all', planner=planner)


def test_lattice_is_refused_on_a_map_with_other_cells(tmp_path):
    fine = tmp_path / 'fine.yaml'
    fine.write_text('image: fine.pgm\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\n')
    with pytest.raises(ValueError, match='python3 tools/lattice_primitives.py'):
        nav_nodes(map=str(fine))


def test_the_scan_unless_voxels_is_asked_for():
    nodes = nav_nodes(lidar='true')
    assert 'lidar_scan' in nodes and 'voxels' not in nodes
    assert local_costmap(lidar='true')['lidar_layer']['observation_sources'] == 'lidar'
    with pytest.raises(ValueError, match='lidar:=true'):
        nav_nodes(voxels='true')                        # no lidar: no cubes


def test_the_voxel_map_gives_the_planner_coarse_far_cubes():
    # Fine near, coarse far (TODO 22): the node's 0.5 m cubes from 12 to 30 m, for the
    # planner's costmap; none without plan_around (the planner sees no sensor then).
    s = given(nav_nodes(lidar='true', voxel_map='true')['voxel_map'])
    assert (s['far_from'], s['far_to']) == (12.0, 30.0)
    alone = nav_nodes(lidar='true', voxel_map='true', plan_around='false')['voxel_map']
    assert 'far_to' not in given(alone)


def test_voxels_swaps_the_scan_for_cubes_in_the_costmap_and_the_stop_zone():
    nodes = nav_nodes(lidar='true', voxels='true')
    assert 'voxels' in nodes and 'lidar_scan' not in nodes
    s = settings(radar='true', lidar='true', voxels='true')
    assert s['collision_monitor']['observation_sources'] == ['radar', 'voxels']
    source = s['collision_monitor']['voxels']
    assert (source['type'], source['topic']) == ('pointcloud', '/perception/voxels/cubes')
    low, high = vehicle.obstacle_heights(vehicle.load()['vehicle'])
    # Its stock defaults (0.05 to 0.5 m) would drop every cube over half a metre.
    assert source['min_height'] < 0.0 and source['max_height'] > high + 1.0
    assert (s['voxels']['min_height'], s['voxels']['max_height']) == (
        pytest.approx(low), pytest.approx(high))
    layer = local_costmap(lidar='true', voxels='true')['lidar_layer']
    assert layer['observation_sources'] == 'voxels voxels_ground'
    assert layer['voxels']['topic'] == '/perception/voxels/cubes'
    assert (layer['voxels']['marking'], layer['voxels']['clearing']) == (True, True)
    ground = layer['voxels_ground']
    assert ground['topic'] == '/perception/voxels/ground'
    assert (ground['marking'], ground['clearing']) == (False, True)
    # Every bound lets the cubes through: the layer's own, and each source's (Nav2's
    # per-source defaults, 0 to 0 m and 3 m of raytrace, would drop or cut them).
    for bounds in (layer, layer['voxels'], ground):
        assert bounds['min_obstacle_height'] <= -1.0 and bounds['max_obstacle_height'] >= 3.5
    assert ground['raytrace_max_range'] >= layer['voxels']['obstacle_max_range']


def test_amcl_keeps_its_scan_beside_the_cubes():
    nodes = nav_nodes(lidar='true', voxels='true', amcl='true')
    assert {'voxels', 'lidar_scan', 'amcl'} <= set(nodes)


def test_the_sim_and_the_car_pass_voxels_on():
    assert sent_to_navigation(SIM)['voxels'] == 'false'
    assert sent_to_navigation(SIM, world='road', voxels='true')['voxels'] == 'true'
    with pytest.raises(ValueError, match='needs the lidar'):
        sent_to_navigation(SIM, voxels='true')          # the empty world: no lidar
    with pytest.raises(ValueError, match='needs the lidar'):
        sent_to_navigation(SIM, world='road', voxels='true', lidar='false')
    assert sent_to_navigation(CAR, machine='all')['voxels'] == 'false'
    assert sent_to_navigation(CAR, machine='all', voxels='true')['voxels'] == 'true'
    # No lidar on the car: no cubes either, rather than a launch that refuses.
    car = sent_to_navigation(CAR, machine='all', voxels='true', lidar='false', stands='true')
    assert car['voxels'] == 'false'


def test_the_rust_voxels_the_only_one():
    # The Python (aav_voxels_py) went on 15 Dec (git tag save/python-fallbacks-2026-12-15).
    with pytest.raises(ValueError, match='voxels_impl:=python'):
        nav_nodes(lidar='true', voxels='true', voxels_impl='python')
    for args in ({'voxels': 'true'}, {'screen_cubes': 'true'}):
        rust = nav_nodes(lidar='true', **args)['voxels']
        assert (rust._Node__package, rust._Node__node_executable) == ('aav_voxels', 'voxels')
        # The same nav2.yaml block, and the car's numbers the Python works out for itself.
        assert any(isinstance(x, ParameterFile) for x in rust._Node__parameters)
        cfg = vehicle.load()
        p = given(rust)
        assert list(p['lidar_xyz']) == pytest.approx(cfg['sensors']['lidar_link']['xyz'])
        assert list(p['lidar_rpy']) == pytest.approx(cfg['sensors']['lidar_link']['rpy'])
        v = cfg['vehicle']
        back, front, half = p['body']
        # aav_lidar scan.body_box: the outline, 0.3 m behind and beside, 0.1 m ahead.
        assert back == pytest.approx(-v['body']['rear_overhang'] - 0.3)
        assert front == pytest.approx(v['body']['length'] - v['body']['rear_overhang'] + 0.1)
        assert half == pytest.approx(v['body']['width'] / 2 + 0.3)
    assert 'voxels' not in nav_nodes(lidar='true', voxels_impl='rust')   # no cubes asked for
    with pytest.raises(ValueError, match='voxels_impl'):
        nav_nodes(lidar='true', voxels='true', voxels_impl='c++')


def test_the_sim_and_the_car_pass_voxels_impl_on():
    assert sent_to_navigation(SIM)['voxels_impl'] == 'rust'
    assert sent_to_navigation(SIM, world='road', voxels='true',
                              voxels_impl='Rust')['voxels_impl'] == 'rust'
    assert sent_to_navigation(CAR, machine='all')['voxels_impl'] == 'rust'
    assert sent_to_navigation(CAR, machine='all', voxels='true',
                              voxels_impl='rust')['voxels_impl'] == 'rust'
    with pytest.raises(ValueError, match='voxels_impl'):
        sent_to_navigation(SIM, voxels_impl='go')


def test_lidar_scan_and_things_are_rust():
    nodes = nav_nodes(lidar='true', things='true')
    assert nodes['lidar_scan']._Node__package == vehicle.LIDAR_IMPLS[vehicle.DEFAULT_LIDAR_IMPL]
    assert nodes['things']._Node__package == vehicle.THINGS_IMPLS[vehicle.DEFAULT_THINGS_IMPL]
    rust = nav_nodes(lidar='true', things='true', lidar_impl='rust', things_impl='rust')
    scan, things = rust['lidar_scan'], rust['things']
    assert (scan._Node__package, scan._Node__node_executable) == ('aav_lidar', 'lidar_scan')
    assert (things._Node__package, things._Node__node_executable) == ('aav_things', 'things')
    # The Rust scan reads no vehicle.yaml: the lidar's mount and the outline come with it.
    cfg = vehicle.load()
    assert list(given(scan)['lidar_xyz']) == pytest.approx(cfg['sensors']['lidar_link']['xyz'])
    assert len(given(scan)['body']) == 3
    # The things: the same settings either way.
    assert given(things)['background'] == given(nodes['things'])['background']
    # The Python lidar_scan went on 22 Nov: refused, as any other name.
    with pytest.raises(ValueError, match='lidar_impl:=python'):
        nav_nodes(lidar='true', lidar_impl='python')
    with pytest.raises(ValueError, match='lidar_impl'):
        nav_nodes(lidar='true', lidar_impl='c++')
    with pytest.raises(ValueError, match='things_impl'):
        nav_nodes(lidar='true', things='true', things_impl='go')


def test_the_sim_and_the_car_pass_lidar_impl_and_things_impl_on():
    for key, default in (('lidar_impl', vehicle.DEFAULT_LIDAR_IMPL),
                         ('things_impl', vehicle.DEFAULT_THINGS_IMPL)):
        assert sent_to_navigation(SIM)[key] == default
        assert sent_to_navigation(SIM, world='road', **{key: 'Rust'})[key] == 'rust'
        assert sent_to_navigation(CAR, machine='all')[key] == default
        # The Python things went on 20 Nov, the Python lidar_scan on 22 Nov.
        with pytest.raises(ValueError, match=f'{key}:=python'):
            sent_to_navigation(CAR, machine='all', **{key: 'python'})
        with pytest.raises(ValueError, match=key):
            sent_to_navigation(SIM, **{key: 'go'})


def test_kerbs_run_the_rust_voxels_node_with_its_step_finder():
    assert 'kerb_layer' not in local_costmap(lidar='true')['plugins']
    # No lidar: no kerbs, and no refusal (a world without one runs as before).
    assert 'voxels' not in nav_nodes(kerbs='true')
    nodes = nav_nodes(lidar='true', kerbs='true')
    # The scan stays; the Rust node runs beside it, even if voxels_impl says python.
    assert {'voxels', 'lidar_scan'} <= set(nodes)
    assert nodes['voxels']._Node__package == 'aav_voxels'
    assert given(nodes['voxels'])['steps'] is True
    local = local_costmap(lidar='true', kerbs='true')
    assert 'kerb_layer' in local['plugins']
    assert local['kerb_layer']['steps']['topic'] == '/perception/voxels/steps'
    assert local['lidar_layer']['observation_sources'] == 'lidar'


def test_the_sim_passes_kerbs_on():
    assert sent_to_navigation(SIM, world='road', kerbs='true')['kerbs'] == 'true'
    assert sent_to_navigation(SIM, world='road', kerbs='false')['kerbs'] == 'false'


def test_the_car_command_travels_beside_the_twist_only_when_asked():
    # 1 Dec (the trajectories design, option C): off, no node sends or reads it.
    off = nav_nodes(tracker='mpc', radar='true')
    assert given(off['mpc'])['car_topic'] == ''
    assert given(off['velocity_smoother'])['car_command'] is False
    assert given(off['stop_zone'])['car_in'] == ''
    # On: follower -> smoother -> stop zone -> /drivers/nav/car_cmd, beside the twists.
    on = nav_nodes(tracker='mpc', radar='true', car_command='true')
    assert given(on['mpc'])['car_topic'] == '/drivers/nav/follower/car_cmd'
    assert given(on['velocity_smoother'])['car_command'] is True
    assert ('cmd_car', '/drivers/nav/follower/car_cmd') in remaps(on['velocity_smoother'])
    assert ('car_cmd_smoothed', '/control/car_cmd_smoothed') in remaps(on['velocity_smoother'])
    zone = given(on['stop_zone'])
    assert (zone['car_in'], zone['car_out']) == ('/control/car_cmd_smoothed',
                                                 '/drivers/nav/car_cmd')
    # Without the stop zone, straight to /drivers/nav/car_cmd.
    rs = nav_nodes(tracker='mpc', car_command='true')
    assert ('car_cmd_smoothed', '/drivers/nav/car_cmd') in remaps(rs['velocity_smoother'])
    with pytest.raises(ValueError, match='car_command:='):
        nav_nodes(car_command='yes')


def test_the_follower_tracks_the_trajectory_s_speed_by_default():
    # 3 Dec (Ben, 2 Dec: "lets get that working"): the trajectory on, and both followers
    # that read it take their speed from it, with the behaviour planner.
    for tracker in vehicle.REFERENCE_TRACKERS:
        on = nav_nodes(tracker=tracker, behaviour='true')
        assert given(on[tracker])['trajectory_topic'] == '/world/trajectory'
        assert given(on['behaviour'])['trajectory'] is True
    # reference:=path and trajectory:=false, the fallback: the path's speed.
    off = nav_nodes(tracker='mpc', behaviour='true', reference='path')
    assert given(off['mpc'])['trajectory_topic'] == ''
    off = nav_nodes(tracker='mpc', behaviour='true', trajectory='false')
    assert given(off['mpc'])['trajectory_topic'] == ''
    assert given(off['behaviour'])['trajectory'] is False
    # Nothing writes one (no behaviour planner), or the follower can't read it: the
    # path's speed, not a refusal.
    assert given(nav_nodes(tracker='mpc')['mpc'])['trajectory_topic'] == ''
    # (A follower that can't read one: vehicle.check_reference, test_vehicle.py.)
    with pytest.raises(ValueError, match='path or trajectory'):
        nav_nodes(reference='speed')


# --- the lidar group (docs/designs/2026-12-13_lidar-merge.md) ------------------------------

PERCEPTION = ('lidar_scan', 'voxels', 'things', 'radar_clusters')


def nav_actions(**args):
    """Return every node and include navigation.launch.py makes, the follower's opened."""
    context = context_for(NAV, **{'map': EMPTY_MAP, **args})
    return list(expand(NAV.nodes(context), context))


def the_group(**args):
    """Return (the lidar group's Node or None, its --nodes list, its blocks by node name)."""
    groups = [a for a in nav_actions(**args)
              if isinstance(a, Node) and a._Node__node_executable == 'lidar_group']
    if not groups:
        return None, [], {}
    (group,) = groups
    context = LaunchContext()

    def text(w):
        return w if isinstance(w, str) else perform_substitutions(context, w)

    words = [text(w) for w in group._Node__arguments]
    assert words[0] == '--nodes'
    (path,) = [p.evaluate(context) for p in group._Node__parameters]
    with open(path) as f:
        blocks = {k.lstrip('/'): v['ros__parameters'] for k, v in yaml.safe_load(f).items()}
    return group, words[1].split(','), blocks


def alone(node):
    """Return a node's parameters as it would get them alone: its files' blocks, then dicts."""
    name = node._Node__node_name
    found = {}
    for p in evaluate_parameters(LaunchContext(), node._Node__parameters):
        if isinstance(p, dict):
            found.update(p)
        else:
            path = p.evaluate(LaunchContext()) if isinstance(p, ParameterFile) else p
            with open(str(path)) as f:
                loaded = yaml.safe_load(f) or {}
            for key in (name, '/' + name):
                found.update((loaded.get(key) or {}).get('ros__parameters') or {})
    # Lists as the group's file holds them (launch gives tuples).
    return json.loads(json.dumps(found))


def test_the_group_is_the_default_and_holds_the_nodes_that_run():
    group, names, _ = the_group(lidar='true')
    assert group._Node__package == 'aav_lidar_group' and names == ['lidar_scan']
    # No name=: it would rename all four nodes; theirs are their own.
    assert group._Node__node_name is None
    names = the_group(lidar='true', voxels='true', things='true', kerbs='true', amcl='true',
                      radar='true', radar_clusters='true')[1]
    assert names == list(PERCEPTION)
    started = {a._Node__node_name for a in nav_actions(
        lidar='true', voxels='true', things='true', radar='true', radar_clusters='true')
        if isinstance(a, Node)}
    assert not started & set(PERCEPTION)


def test_each_node_in_the_group_gets_the_parameters_it_gets_alone():
    args = {'lidar': 'true', 'voxels': 'true', 'things': 'true', 'kerbs': 'true',
            'amcl': 'true', 'radar': 'true', 'radar_clusters': 'true',
            'radar_minimum_points': '5', 'use_sim_time': 'true', 'things_names': 'true'}
    _, names, blocks = the_group(**args)
    separate = nav_nodes(**args, lidar_group='false')
    for name in ('lidar_scan', 'voxels', 'things'):
        assert blocks[name] == alone(separate[name]), name
    assert blocks['radar_clusters'] == {'eps': 0.8, 'minimum_points': 5}
    assert blocks['voxels']['steps'] is True and blocks['things']['radar'] is True


def test_without_the_group_each_runs_alone_as_before():
    assert the_group(lidar='true', things='true', lidar_group='false')[0] is None
    nodes = nav_nodes(lidar='true', things='true', lidar_group='false')
    assert {'lidar_scan', 'voxels', 'things'} <= set(nodes)


def test_the_radar_alone_runs_from_its_own_launch_file():
    # No lidar: no group; radar_clusters from its own launch file, as the profiles did.
    assert the_group(radar='true', radar_clusters='true')[0] is None
    for group in ('true', 'false'):
        nodes = nav_nodes(radar='true', radar_clusters='true', lidar_group=group)
        assert nodes['radar_clusters']._Node__package == 'aav_radar_clusters'
    # Not asked for: none (the profiles start it where they always did).
    assert 'radar_clusters' not in nav_nodes(radar='true', lidar_group='true')
    # With the lidar, and lidar_group:=false: alone too.
    assert 'radar_clusters' in nav_nodes(lidar='true', radar='true', radar_clusters='true')


def test_without_virtual_things_the_stop_zone_and_costmap_are_exactly_todays():
    # The peer-to-peer world (docs/designs/2026-12-14_p2p-world.md): a lock's inputs. With
    # the switch off (the default), the stop zone's sources and the costmap's layers are
    # what they were before it existed.
    for args in ({'radar': 'true'}, {'radar': 'true', 'lidar': 'true'},
                 {'lidar': 'true', 'ghost': 'true'}):
        today = settings(**args)
        off = settings(virtual_things='false', **args)
        assert off['collision_monitor']['observation_sources'] == \
            today['collision_monitor']['observation_sources']
        assert 'virtual' not in off['collision_monitor']['observation_sources']
        layers = local_costmap(**args)['plugins']
        assert 'virtual_layer' not in layers
        assert local_costmap(virtual_things='false', **args)['plugins'] == layers
    assert settings(radar='true')['collision_monitor']['observation_sources'] == ['radar']


def test_virtual_things_add_their_own_source_and_layer_only():
    s = settings(radar='true', lidar='true', virtual_things='true')
    assert s['collision_monitor']['observation_sources'] == ['radar', 'lidar', 'virtual']
    assert s['collision_monitor']['virtual']['topic'] == '/safety/virtual/scan'
    local = local_costmap(radar='true', lidar='true', virtual_things='true')
    assert local['plugins'].index('virtual_layer') < local['plugins'].index('inflation_layer')
    assert local['virtual_layer']['observation_sources'] == 'virtual'
    assert local['obstacle_layer']['observation_sources'] == 'radar'
    assert local['lidar_layer']['observation_sources'] == 'lidar'
    # The behaviour's second tracker and the MPC's circles, only with the switch.
    assert given(nav_nodes(tracker='mpc', virtual_things='true')['mpc'])[
        'barriers.virtual_things_topic'] == '/world/virtual/things'
    assert 'barriers.virtual_things_topic' not in given(nav_nodes(tracker='mpc')['mpc'])
    assert given(nav_nodes(behaviour='true', virtual_things='true')['behaviour'])[
        'virtual_things'] is True
