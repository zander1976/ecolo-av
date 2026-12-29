"""
sim.launch.py and aav_sim_models's ravensim.launch.py: what each world and argument starts.

Each test runs a launch file's own setup with some arguments, and looks at what it would
start. Nothing starts: no ROS, no simulator. The defaults must start what sim.launch.py
always has (`pixi run virtualcar` adds setup:=car); the road and test_lot worlds add the car's
sensors and the parts that read them (test_lot renders them since 15 Oct). The lidar is
on by default (15 Oct).
"""

import importlib.util
import os

from aav_sim_models import worlds
from ament_index_python.packages import get_package_prefix
from ament_index_python.packages import get_package_share_directory
from ament_index_python.packages import PackageNotFoundError
from launch import LaunchContext
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.utilities import perform_substitutions
from launch_ros.actions import Node, SetParameter
from launch_ros.descriptions import ParameterFile
from launch_ros.utilities import evaluate_parameters
import pytest
import yaml


def load(package, name):
    path = os.path.join(get_package_share_directory(package), 'launch', name)
    spec = importlib.util.spec_from_file_location(name.replace('.', '_'), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


SIM = load('aav_bringup', 'sim.launch.py')
RAVENSIM = load('aav_sim_models', 'ravensim.launch.py')
# What the parts that read the camera are called: they need a world that renders it.
CAMERA_PARTS = [{'perception': 'true'}, {'camera_obstacles': 'true'}, {'lane': 'true'}]


@pytest.fixture
def hud_package(monkeypatch):
    """
    Let hud:=true find aav_hud, which aav_bringup doesn't depend on.

    The car's install skips aav_hud (tools/car_install.sh), so aav_bringup may not depend
    on it, and colcon test then leaves it off the package path. Where this workspace
    built it, put it back; where it wasn't built (a car computer), skip.
    """
    try:
        get_package_share_directory('aav_hud')
        return
    except PackageNotFoundError:
        pass
    prefix = os.path.join(os.path.dirname(get_package_prefix('aav_bringup')), 'aav_hud')
    if not os.path.isdir(os.path.join(prefix, 'share', 'aav_hud')):
        pytest.skip('aav_hud is not built here (a car computer skips it)')
    monkeypatch.setenv('AMENT_PREFIX_PATH',
                       os.pathsep.join([prefix, os.environ.get('AMENT_PREFIX_PATH', '')]))


def context_for(launch_file, **args):
    """Return a launch context with the file's defaults, and these arguments on top."""
    context = LaunchContext()
    for declared in launch_file.generate_launch_description().get_launch_arguments():
        if declared.default_value is not None:     # a required argument has none
            context.launch_configurations[declared.name] = perform_substitutions(
                context, declared.default_value)
    context.launch_configurations.update(args)
    return context


def started(launch_file, **args):
    return launch_file.launch_setup(context_for(launch_file, **args))


def included(actions):
    """Map each launch file included to the arguments it is given."""
    found = {}
    for a in actions:
        if isinstance(a, IncludeLaunchDescription):
            # Loading the file expands its path; it also checks that the file loads.
            a.launch_description_source.get_launch_description(LaunchContext())
            name = os.path.basename(a.launch_description_source.location)
            found[name] = dict(a.launch_arguments)
    return found


# A Node's name, arguments and parameters: launch_ros keeps them to itself until the
# node starts, so the tests read its own fields.
def node(actions, name):
    """Return the node started directly under this name."""
    return next(a for a in actions if isinstance(a, Node) and a._Node__node_name == name)


def arguments(a):
    return [str(x) for x in a._Node__arguments]


def parameters(a):
    """Return the node's parameters that are given as values (not files), as one dict."""
    found = {}
    for p in evaluate_parameters(LaunchContext(), a._Node__parameters):
        if isinstance(p, dict):
            found.update(p)
    return found


def names(actions):
    """Return the names of the nodes and processes started directly."""
    found = set()
    for a in actions:
        if isinstance(a, Node):
            found.add(a._Node__node_name)
        elif isinstance(a, ExecuteProcess):
            found.add(perform_substitutions(LaunchContext(), a.name))
    return found


# The league (docs/league.md): ours is the simulator's default (Ben, 14 Nov: "Ours default
# now, then delete"; Nav2's stock stack went on 17 Nov); stack:=best is every level's
# champion; a switch given by hand wins over either.
def stack_of(**args):
    """Return what navigation.launch.py and ego are given: the stack's switches, resolved."""
    sent = included(started(SIM, **args))
    nav = sent['navigation.launch.py']
    return {'planner': nav['planner'],
            'tracker': nav['tracker'], 'costmap': nav['costmap'],
            'navigator': nav['navigator'], 'smoother': nav['smoother'],
            'behaviour': nav['behaviour'], 'road_ahead': sent['ego.launch.py']['road_ahead'],
            'ndt_ekf': sent['localization.launch.py']['ndt_ekf'],
            'planner_search': nav['planner_search'],
            'plan_smoothing': nav['plan_smoothing'], 'map_correction': nav['map_correction']}


OURS = {'planner': 'own', 'tracker': 'mpc', 'costmap': 'own',
        'navigator': 'own', 'smoother': 'own', 'behaviour': 'true', 'road_ahead': 'true',
        'ndt_ekf': 'false',
        'planner_search': 'lattice', 'plan_smoothing': 'strong', 'map_correction': 'slow'}
BEST = {'planner': 'own', 'tracker': 'mpc', 'costmap': 'own',
        'navigator': 'own', 'smoother': 'own', 'behaviour': 'false', 'road_ahead': 'false',
        'ndt_ekf': 'false',
        'planner_search': 'lattice', 'plan_smoothing': 'nav2', 'map_correction': 'slow'}


def test_the_default_stack_is_ours():
    assert stack_of() == OURS
    assert stack_of(stack='ours') == OURS


def test_stack_best_is_every_levels_champion():
    assert stack_of(stack='best') == BEST
    # No stack at all: each switch's fallback, the champions'.
    assert stack_of(stack='') == BEST
    # Nav2's stack went (17 Nov, TODO 184).
    with pytest.raises(ValueError, match='stock'):
        stack_of(stack='stock')


def test_a_switch_given_by_hand_wins_over_the_stack():
    # One piece by hand, the rest ours.
    assert stack_of(behaviour='false') == dict(OURS, behaviour='false', road_ahead='false')
    # And one piece ours' on the champions' stack.
    assert stack_of(stack='best', behaviour='true') == dict(BEST, behaviour='true',
                                                            road_ahead='true')


def test_ours_plans_the_lanes_centre_where_the_world_has_a_lane_map(tmp_path):
    # TODO 148 (16 Nov): path:=lane is ours' pick. With a lane map (the road world's) our
    # planner gets it; without one (the empty world, the lot) the lattice alone.
    def lane_route(**args):
        return included(started(SIM, **args))['navigation.launch.py']['lane_route']
    assert lane_route(world='road').endswith('road.lanes.yaml')
    assert lane_route() == ''
    assert lane_route(world='road', stack='best') == ''
    assert lane_route(world='road', path='hybrid') == ''

    # TODO 214: path:=lane_jerk passes with the jerk-limited QP; the others the cosine.
    def pass_shape(**args):
        return included(started(SIM, **args))['navigation.launch.py']['lane_pass_shape']
    assert pass_shape(world='road', path='lane_jerk') == 'jerk'
    assert pass_shape(world='road') == ''

    # 3 Dec: the smooth join is the only one; no lane_join:= (Ben, 2 Dec).
    assert 'lane_join' not in included(started(SIM, world='road'))['navigation.launch.py']

    # lanes_from:= (the tiles' Lanelet2 lanes) went on 18 Dec, the lane layer plan's step 10.
    assert 'lanes_from' not in included(started(SIM, world='road'))['navigation.launch.py']

    # The lane layer plan, step 6: lanemap:=world is the world's own lane layer (the road
    # world's, in git); lane_graph:=lanemap with none given takes it too. Step 9 (22 Dec):
    # that is the default; lane_graph:=lanes_yaml: none.
    def nav(**args):
        return included(started(SIM, **args))['navigation.launch.py']
    assert nav(world='road', lanemap='world')['lanemap'].endswith('road.lanemap')
    assert nav(world='road', lane_graph='lanemap')['lanemap'].endswith('road.lanemap')
    assert nav(world='road')['lanemap'].endswith('road.lanemap')
    assert nav(world='road')['lane_graph'] == 'lanemap'
    assert nav(world='road', lane_graph='lanes_yaml')['lanemap'] == ''

    # A world with a lane map but no lane layer of its own: lanes.yaml, never refused; one
    # with neither (the proving ground): the lattice alone. Typed by hand: refused.
    lanes = tmp_path / 'lanes.yaml'
    lanes.write_text('roads:\n- {name: r, width: 7.0, points: [[0, 0], [10, 0]]}\n')
    for world, lane_map in (('test_lot', str(lanes)), ('proving_ground', '')):
        sent = nav(world=world, lane_map=lane_map)
        assert (sent['lanemap'], sent['lane_graph']) == ('', 'lanes_yaml'), world
    with pytest.raises(ValueError, match='no lane layer'):
        started(SIM, world='test_lot', lanemap='world')

    # 3 Dec: the one MPC is calm and fenced from its own yaml; no switch passes on.
    plain = included(started(SIM, world='road', tracker='mpc'))['navigation.launch.py']
    for gone in ('mpc_reference', 'mpc_lateral_jerk', 'mpc_barriers', 'live_swap'):
        assert gone not in plain, gone


def test_the_global_costmap_is_made_of_chunks_only_where_there_are_chunks(tmp_path):
    # TODO 175: costmap_chunks:=auto is the campus's chunks (pixi run campus makes them);
    # a world without any (the empty world, the lot) keeps the whole map.
    def chunks(**args):
        return included(started(SIM, **args))['navigation.launch.py']['costmap_chunks']
    assert chunks() == ''
    assert chunks(costmap_chunks='auto') == ''
    assert chunks(world='test_lot', costmap_chunks='auto') == ''
    assert chunks(costmap_chunks='off') == ''
    (tmp_path / 'chunks.yaml').write_text('origin: [0, 0]\nsize: 64\n')
    assert chunks(costmap_chunks=str(tmp_path)) == str(tmp_path)
    assert SIM.campus_costmap_chunks('auto', 'test_lot') == ''
    assert SIM.campus_costmap_chunks('off', 'campus') == ''


def test_ego_waits_for_the_road_ahead_only_where_its_writer_runs():
    # The behaviour node writes /world/road_ahead inside navigation: with nav:=false ego
    # must not wait for it, or it holds the point driver at 0 (TODO 94, found 15 Nov).
    sent = included(started(SIM, nav='false'))
    assert sent['ego.launch.py']['road_ahead'] == 'false'
    assert included(started(SIM))['ego.launch.py']['road_ahead'] == 'true'


def test_the_simulated_cars_speed_loop_reaches_ego_and_the_car():
    # TODO 163: the car model runs it, and ego's trace assumes the same one.
    sent = included(started(SIM, speed_loop='firm'))
    assert sent['ego.launch.py']['speed_loop'] == 'firm'
    assert sent['ravensim.launch.py']['speed_loop'] == 'firm'
    assert included(started(SIM))['ego.launch.py']['speed_loop'] == 'default'
    with pytest.raises(ValueError, match='speed_loop:=fast'):
        started(SIM, speed_loop='fast')
    with pytest.raises(ValueError, match='PI'):
        started(SIM, speed_loop='lqi', tracker='mpc')
    # speed_loop_model:= (TODO 163): the car runs one loop, every model plans with another.
    split = included(started(SIM, speed_loop='firm', speed_loop_model='smooth'))
    assert split['ravensim.launch.py']['speed_loop'] == 'firm'
    assert split['ego.launch.py']['speed_loop'] == 'smooth'
    assert split['navigation.launch.py']['speed_loop'] == 'smooth'
    with pytest.raises(ValueError, match='speed_loop_model:=fast'):
        started(SIM, speed_loop_model='fast')
    # The MPCs refuse the LQI as their model, not as the car's loop.
    with pytest.raises(ValueError, match='PI'):
        started(SIM, speed_loop_model='lqi', tracker='mpc')
    sent = included(started(SIM, speed_loop='lqi', speed_loop_model='smooth',
                            tracker='mpc'))
    assert sent['ravensim.launch.py']['speed_loop'] == 'lqi'


def test_the_stacks_switches_are_declared_empty_so_a_hand_set_one_is_seen():
    declared = {a.name: a.default_value
                for a in SIM.generate_launch_description().get_launch_arguments()}
    for name in SIM.STACK_FALLBACK:
        assert perform_substitutions(LaunchContext(), declared[name]) == '', name
    assert perform_substitutions(LaunchContext(), declared['stack']) == 'ours'
    # The car can reverse (Ben, 14 Nov): still the sim's default.
    assert perform_substitutions(LaunchContext(), declared['reversing']) == 'true'


def test_setup_car_is_the_virtual_car_and_a_switch_by_hand_still_wins():
    """
    Start what `pixi run virtualcar` does (setup:=car): the ESP32, the stop-sign watcher.

    Its world is the campus (test_setups.py), which pixi run campus makes outside git: here
    the road world by hand, as CI has no campus.
    """
    actions = started(SIM, setup='car', world='road')
    car = included(actions)
    assert car['ravensim.launch.py']['world'] == 'road'
    assert car['ravensim.launch.py']['esp32'] == 'true'
    assert car['geofence.launch.py']['backend'] == 'sim_esp32'
    # perception:=true: the watcher always; the detector where its model is.
    assert 'stop_sign_watcher' in names(actions)
    root = os.environ.get('PIXI_PROJECT_ROOT', os.getcwd())
    if not SIM.detector_or_warning(root):
        assert car['detector.launch.py']['detector_impl'] == 'rust'
    else:
        assert 'detector.launch.py' not in car
    # The behaviour planner reads the world's lane map's stops (map_stops:=world).
    assert car['navigation.launch.py']['map_stops'].endswith('road.lanes.yaml')
    assert included(started(SIM, setup='car', world='road', map_stops='false'))[
        'navigation.launch.py']['map_stops'] == ''
    lot = included(started(SIM, setup='car', world='test_lot'))
    assert lot['ravensim.launch.py']['world'] == 'test_lot'
    assert lot['ravensim.launch.py']['esp32'] == 'true'
    empty = included(started(SIM, setup='car', world='empty', esp32='false'))
    assert (empty['ravensim.launch.py']['world'], empty['ravensim.launch.py']['esp32']) == (
        'empty', 'false')
    with pytest.raises(ValueError, match='setup:=moon'):
        started(SIM, setup='moon')


def test_with_no_setup_world_and_esp32_keep_their_old_defaults():
    """Every test, dry-run, sim-check and car-test --sim start it with no setup:=."""
    declared = {a.name: perform_substitutions(LaunchContext(), a.default_value)
                for a in SIM.generate_launch_description().get_launch_arguments()}
    assert (declared['setup'], declared['world'], declared['esp32']) == ('', '', '')
    sent = included(started(SIM))['ravensim.launch.py']
    assert (sent['world'], sent['esp32']) == ('empty', 'false')


def test_the_launch_files_defaults_start_what_they_always_have():
    actions = started(SIM)
    sent = included(actions)
    assert set(sent) == {'ravensim.launch.py', 'mux.launch.py', 'ego.launch.py',
                         'io_mux.launch.py', 'scripted.launch.py', 'drive_to_point.launch.py',
                         'localization.launch.py', 'navigation.launch.py',
                         'watchdog.launch.py', 'geofence.launch.py'}
    assert sent['ravensim.launch.py']['world'] == 'empty'
    # ego's commands reach Ravensim through the output mux, only while everything is SIM.
    assert sent['io_mux.launch.py'] == {'target': 'sim', 'source': 'sim', 'io_mux_impl': 'rust'}
    with pytest.raises(ValueError, match='io_mux_impl:=Python'):   # removed 22 Nov
        started(SIM, io_mux_impl='Python')
    nav = sent['navigation.launch.py']
    assert (nav['radar'], nav['lidar'], nav['stop_zone'], nav['camera_obstacles']) == (
        'false', 'false', 'false', 'false')
    # The empty world renders no camera, radar or lidar: the watchdog watches the rest.
    inputs = sent['watchdog.launch.py']['inputs'].split(',')
    # The sensors, then our own nodes the stack starts (warn only: TODO 180).
    sensors = [i for i in inputs if not i.startswith(('node_', 'status_'))]
    assert sensors == 'odom,imu,gps,local,global,steering,speed'.split(',')
    assert {'node_ego', 'node_planner', 'node_mpc', 'status_mpc'} <= set(inputs)
    assert nav['map'].endswith(os.path.join('maps', 'empty.yaml'))
    # No RViz (removed 28 Nov): the nav screen is ours (pixi run nav-view, docs/hud.md).
    assert names(actions) == {'goal_leash', 'imu_filter_madgwick', 'run_info'}


def test_the_proving_ground_has_its_own_longer_map():
    # Rung 5's painted road (x = 90 to 170) is past the empty map's east edge (x = 100).
    nav = included(started(SIM, world='proving_ground'))['navigation.launch.py']
    assert nav['map'].endswith(os.path.join('maps', 'proving_ground.yaml'))


def test_no_rviz_and_no_foxglove_bridge():
    # Both removed 28 Nov (Ben): our own screens show the stack.
    asked = started(SIM, world='road', rviz='true', foxglove='true')
    for actions in (started(SIM, world='road'), asked):
        assert not {'rviz2', 'foxglove_bridge'} & names(actions)
        assert 'foxglove.launch.py' not in included(actions)


def test_run_info_says_which_algorithms_the_run_uses():
    # The cockpit's Algorithms table (aav_run_info): the launch's own choices, resolved.
    info = parameters(node(started(SIM), 'run_info'))
    assert (info['profile'], info['planner'], info['tracker']) == (
        'sim world:=empty', 'own', 'mpc')
    info = parameters(node(started(SIM, stack='best'), 'run_info'))
    assert (info['planner'], info['tracker']) == ('own', 'mpc')
    assert not any(info[k] for k in ('voxels', 'ndt', 'amcl', 'lidar'))
    info = parameters(node(started(SIM, world='road', voxels='true', tracker='mpc'),
                           'run_info'))
    assert (info['profile'], info['tracker'], info['voxels'], info['lidar']) == (
        'sim world:=road', 'mpc', True, True)


def test_every_node_runs_on_simulated_time():
    first = started(SIM)[0]
    assert isinstance(first, SetParameter)
    assert perform_substitutions(LaunchContext(), list(first.name)) == 'use_sim_time'
    assert first.value is True


def test_the_road_world_adds_the_radar_to_navigation_and_its_clusters():
    actions = started(SIM, world='road')
    sent = included(actions)
    # The radar's clusters in the lidar group, in navigation (lidar_group:=true).
    assert 'radar_clusters.launch.py' not in sent
    nav = sent['navigation.launch.py']
    assert (nav['radar_clusters'], nav['radar_minimum_points']) == ('true', '5')
    assert (nav['radar'], nav['lidar'], nav['stop_zone']) == ('true', 'true', 'true')
    assert nav['map'].endswith(os.path.join('maps', 'empty.yaml'))
    # Ours' lane pose reads the camera (17 Nov), so the watchdog watches it.
    inputs = sent['watchdog.launch.py']['inputs'].split(',')
    # The sensors, then our own nodes the stack starts (warn only: TODO 180).
    sensors = [i for i in inputs if not i.startswith(('node_', 'status_'))]
    assert sensors == 'odom,imu,gps,local,global,camera,radar,lidar,steering,speed'.split(',')
    # Nothing reads it on the champions' stack (best), so the watchdog leaves it alone.
    stock = included(started(SIM, world='road', stack='best'))['watchdog.launch.py']
    assert 'camera' not in stock['inputs'].split(',')
    assert {'node_ego', 'node_planner', 'node_mpc', 'status_mpc'} <= set(inputs)


def test_the_navigation_group_is_the_default():
    # TODO 23, 15 Dec: one program; nav_group:=false, the five programs, still works.
    assert included(started(SIM, world='road'))['navigation.launch.py']['nav_group'] == 'true'
    sent = included(started(SIM, world='road', nav_group='false'))
    assert sent['navigation.launch.py']['nav_group'] == 'false'


def test_without_the_lidar_group_the_radar_clusters_start_alone():
    sent = included(started(SIM, world='road', lidar_group='false'))
    assert sent['radar_clusters.launch.py'] == {'minimum_points': '5'}
    nav = sent['navigation.launch.py']
    assert (nav['lidar_group'], nav['radar_clusters']) == ('false', 'false')
    # No navigation: alone too.
    assert included(started(SIM, world='road', nav='false'))['radar_clusters.launch.py'] == {
        'minimum_points': '5'}


def test_the_lidar_alone_guards_the_car_with_the_radar_off():
    sent = included(started(SIM, world='road', radar='false'))
    nav = sent['navigation.launch.py']
    assert (nav['radar'], nav['lidar'], nav['stop_zone']) == ('false', 'true', 'true')
    assert 'radar_clusters.launch.py' not in sent
    assert sent['ravensim.launch.py']['radar'] == 'false'
    assert 'radar' not in sent['watchdog.launch.py']['inputs']
    assert 'lidar' in sent['watchdog.launch.py']['inputs'].split(',')
    # No lidar, nothing to watch (TODO 246): its silence would stop the car for nothing.
    off = included(started(SIM, world='road', lidar='false'))['watchdog.launch.py']
    assert 'lidar' not in off['inputs'].split(',')


def test_the_watchdog_hears_when_ravensims_car_is_on_stands():
    # The stands interlock's beat, as on the car: sim_adapter beats it while Ravensim's car
    # is on its jacks (on_stands:=true, pixi run jacks); the wheels' cross check pauses only
    # while it beats (20 Dec).
    for stands in ('true', 'false'):
        sent = included(started(SIM, world='road', on_stands=stands))['watchdog.launch.py']
        assert (sent['stands_topic'], sent['stands_max_age']) == ('/safety/stands', '0.3')


def test_faults_route_the_camera_and_the_watchdog_can_be_left_out():
    sent = included(started(SIM, world='road', faults='true'))
    assert sent['ravensim.launch.py']['faults'] == 'true'
    assert 'camera' in sent['watchdog.launch.py']['inputs'].split(',')
    assert 'watchdog.launch.py' not in included(started(SIM, world='road', watchdog='false'))


def test_the_watchdog_wants_the_hud_only_where_one_runs(hud_package):
    assert 'hud' not in included(started(SIM))['watchdog.launch.py']['inputs'].split(',')
    sent = included(started(SIM, hud='true'))
    assert 'hud.launch.py' in sent
    assert 'hud' in sent['watchdog.launch.py']['inputs'].split(',')
    # sim-check --faults: no window, the check itself beats for it.
    sent = included(started(SIM, watch_hud='true'))
    assert 'hud.launch.py' not in sent
    assert 'hud' in sent['watchdog.launch.py']['inputs'].split(',')


def test_the_mux_needs_the_watchdogs_heartbeat_only_where_it_runs():
    assert included(started(SIM))['mux.launch.py']['sensor_lock'] == 'true'
    # Without the watchdog, nothing would ever open the fail-safe lock: the car couldn't drive.
    assert included(started(SIM, watchdog='false'))['mux.launch.py']['sensor_lock'] == 'false'
    # The point driver stops when the watchdog goes quiet, as the mux holds it: only if one runs.
    point = 'drive_to_point.launch.py'
    assert included(started(SIM))[point]['watchdog'] == 'true'
    assert included(started(SIM))[point]['drive_by_wheels'] == 'true'
    assert included(started(SIM, watchdog='false'))[point]['watchdog'] == 'false'


MUX = load('aav_command_mux', 'mux.launch.py')


def mux_files(**args):
    """Return the parameter files mux.launch.py gives twist_mux, in order."""
    context = context_for(MUX, **{'geofence_lock': 'true', 'programs_lock': 'true', **args})
    node = MUX.mux(context)[0]
    return [os.path.basename(str(p))
            for p in evaluate_parameters(context, node._Node__parameters)
            if not isinstance(p, dict)]


def test_the_geofence_runs_with_its_lock_and_a_sim_sized_circle():
    sent = included(started(SIM))
    assert sent['geofence.launch.py'] == {'backend': 'sim', 'radius': '200.0',
                                          'centre_x': '0.0', 'centre_y': '0.0',
                                          'max_speed': '', 'use_sim_time': 'true',
                                          'fix_topic': '/localization/gps/odom',
                                          'geofence_impl': 'rust'}
    assert included(started(SIM, spine='true'))['geofence.launch.py']['backend'] == 'spine'
    assert included(started(SIM, esp32='true'))['geofence.launch.py']['backend'] == \
        'sim_esp32'
    # Its circle round where the car starts, and ego's own cap.
    sent = included(started(SIM, start_y='0.3', sim_speed='3'))
    assert (sent['geofence.launch.py']['centre_y'], sent['geofence.launch.py']['max_speed']) \
        == ('0.3', '3')
    assert sent['mux.launch.py']['geofence_lock'] == 'true'
    # The scripted driver may be asked for ego's simulator cap too; never less than its 2.0.
    assert sent['scripted.launch.py']['scripted_max_speed'] == '3.0'
    # nav_speed:= slows navigation alone (RUN ALL's repositioning), ego keeps sim_speed's.
    fast = included(started(SIM, sim_speed='3', nav_speed='1'))
    assert fast['navigation.launch.py']['max_speed'] == '1'
    assert fast['ego.launch.py']['sim_max_speed'] == '3'
    assert sent['navigation.launch.py']['max_speed'] == '3'
    slow = included(started(SIM, sim_speed='1'))['scripted.launch.py']
    assert slow['scripted_max_speed'] == '2.0'
    assert 'scripted_max_speed' not in included(started(SIM))['scripted.launch.py']
    sent = included(started(SIM, geofence_radius='12'))
    assert sent['geofence.launch.py']['radius'] == '12'
    # Without the geofence, nothing would ever open its fail-safe lock: no program could drive.
    sent = included(started(SIM, geofence='false'))
    assert 'geofence.launch.py' not in sent
    assert sent['mux.launch.py']['geofence_lock'] == 'false'


def test_the_mux_geofence_lock_file():
    assert mux_files(geofence_lock='false') == ['twist_mux.yaml', 'no_geofence_lock.yaml']
    assert mux_files(sensor_lock='false', geofence_lock='false') == [
        'twist_mux.yaml', 'no_sensor_lock.yaml', 'no_geofence_lock.yaml']
    with pytest.raises(ValueError, match='geofence_lock'):
        MUX.mux(context_for(MUX, geofence_lock='maybe', programs_lock='true'))


def test_the_mux_wants_the_guards_heartbeat_only_where_the_guard_runs():
    # 27 Dec: the guard stops a program only by its lock, so its silence must hold them;
    # but a lock nobody sends would hold every program for good.
    assert mux_files(programs_lock='false') == ['twist_mux.yaml', 'no_programs_lock.yaml']
    with pytest.raises(ValueError, match='programs_lock'):
        MUX.mux(context_for(MUX, geofence_lock='true', programs_lock='maybe'))
    road = {'world': 'road'}
    assert included(started(SIM, **road))['mux.launch.py']['programs_lock'] == 'true'
    for off in ({**road, 'nav': 'false'}, {**road, 'radar': 'false', 'lidar': 'false'},
                {'world': 'empty'}):    # no sensors there
        assert included(started(SIM, **off))['mux.launch.py']['programs_lock'] == 'false', off


def test_the_mux_lock_is_fail_safe_unless_told_no_watchdog_runs():
    # twist_mux.yaml's 1 s timeout: silence locks.
    assert mux_files() == ['twist_mux.yaml']
    # After it, under the same node name, so it wins: a dict (/**) would lose to it.
    assert mux_files(sensor_lock='false') == ['twist_mux.yaml', 'no_sensor_lock.yaml']
    with pytest.raises(ValueError, match='sensor_lock'):
        MUX.mux(context_for(MUX, sensor_lock='maybe', geofence_lock='true',
                            programs_lock='true'))


@pytest.fixture
def detector_model(monkeypatch):
    """
    Let perception:=true find the detector's model, which isn't in git.

    CI has no models/ (19 Dec: these tests passed on a Mac only), so sim.launch.py leaves
    the detector out. Tests of the detector's arguments pretend the model is there.
    """
    monkeypatch.setattr(SIM, 'detector_or_warning', lambda *args, **kwargs: '')


def test_the_labs_empty_room_stays_in_the_lab(hud_package, detector_model):
    # 29 Dec: places:=true alone gave the road's things the lab's baked room, and whatever
    # stood where a lab wall is was taken for the wall.
    road = included(started(SIM, world='road', things='true', places='true'))
    assert road['navigation.launch.py']['things_scene'] == ''
    lab = included(started(SIM, world='road', things='true', places='true', on_stands='true'))
    assert lab['navigation.launch.py']['things_scene'].endswith('scenes/lab/scene.yaml')


def test_named_things_need_the_road_users(hud_package, detector_model):
    # sim-check --parked-car, 12 Dec: with stop signs only, a parked car was never named.
    named = included(started(SIM, world='road', perception='true', things='true',
                             things_names='true'))
    labels = named['detector.launch.py']['labels'].split(',')
    assert labels[0] == 'stop sign' and 'car' in labels and 'person' in labels
    plain = included(started(SIM, world='road', perception='true'))
    assert plain['detector.launch.py']['labels'] == 'stop sign'
    # 14 Dec: named, the detector sends weak boxes too (a still thing's vehicle name).
    assert named['detector.launch.py']['confidence'] == '0.3'
    assert plain['detector.launch.py']['confidence'] == '0.5'


@pytest.mark.parametrize('lidar, cameras, names', [
    ('real', 'real', 'true'), ('true', 'real', 'false'), ('real', 'true', 'false')])
def test_a_real_camera_names_only_a_real_lidars_things(hud_package, detector_model,
                                                       lidar, cameras, names):
    # 28 Dec: a real camera and a virtual lidar: the real person's name was on a stop
    # sign's post. The detector still looks for people wherever the camera is real.
    sent = included(started(SIM, world='road', perception='true', things='true',
                            things_names='true', lidar=lidar, cameras=cameras))
    assert sent['navigation.launch.py']['things_names'] == names
    people = 'person' in sent['detector.launch.py']['labels'].split(',')
    assert people == (cameras == 'real')


def test_the_road_worlds_full_graph(hud_package, detector_model):
    actions = started(SIM, world='road', perception='true', lane='true',
                      camera_obstacles='true', hud='true', obstacle='true', start_y='0.3')
    sent = included(actions)
    # camera_obstacles needs the road users (12 Dec: it had stop signs only).
    labels = sent['detector.launch.py'].pop('labels').split(',')
    assert labels[0] == 'stop sign' and 'person' in labels and 'car' in labels
    assert sent['detector.launch.py'] == {'use_sim_time': 'true', 'detector_impl': 'rust',
                                          'confidence': '0.5'}
    assert sent['lane_finder.launch.py'] == {'lane_finder_impl': 'rust'}
    assert 'lane_follower.launch.py' not in sent   # removed 19 Nov (TODO 264)
    assert sent['hud.launch.py'] == {}   # aav_hud's window (15 Oct)
    assert sent['navigation.launch.py']['camera_obstacles'] == 'true'
    assert (sent['ravensim.launch.py']['obstacle'], sent['ravensim.launch.py']['start_y']) == (
        'true', '0.3')
    assert {'stop_sign_watcher', 'camera_obstacles'} <= names(actions)


def test_the_detector_is_rust_and_needs_its_model(monkeypatch, tmp_path):
    # The Rust detector only since 17 Dec (aav_detector_py removed). Its model isn't in
    # git (CI has none): pretend it is here, then that it isn't.
    (tmp_path / 'models').mkdir()
    (tmp_path / 'models' / 'rf-detr-nano.onnx').write_bytes(b'')
    monkeypatch.setenv('PIXI_PROJECT_ROOT', str(tmp_path))
    for impl in ('Rust', 'auto', ''):
        sent = included(started(SIM, world='road', perception='true', detector_impl=impl))
        assert sent['detector.launch.py']['detector_impl'] == 'rust'
    monkeypatch.setenv('PIXI_PROJECT_ROOT', str(tmp_path / 'nowhere'))
    sent = included(started(SIM, world='road', perception='true', detector_impl='rust'))
    assert 'detector.launch.py' not in sent    # no model: a warning, and no detector
    assert 'no detector' in SIM.detector_or_warning(str(tmp_path / 'nowhere'))
    assert SIM.detector_or_warning(str(tmp_path), platform='linux') == ''
    # A Mac reads the Core ML package first, the ONNX file after.
    package = str(tmp_path / 'models' / 'rf-detr-nano.mlpackage')
    assert SIM.detector_or_warning(str(tmp_path), platform='darwin',
                                   exists=lambda path: path == package) == ''
    with pytest.raises(ValueError, match='save/camera-stream-detector-py'):
        started(SIM, world='road', perception='true', detector_impl='python')
    with pytest.raises(ValueError, match='detector_impl:=cpp'):
        started(SIM, world='road', perception='true', detector_impl='cpp')


@pytest.mark.parametrize('part', CAMERA_PARTS)
def test_the_cameras_parts_need_a_world_with_a_camera(part):
    with pytest.raises(ValueError, match='world:=road'):
        started(SIM, world='empty', **part)
    started(SIM, world='test_lot', **part)  # the lot renders the cameras: no error


def test_the_screens(hud_package):
    sent = included(started(SIM, hud='true', map='true'))
    assert sent['hud.launch.py'] == {} and sent['map.launch.py'] == {}


def test_the_lane_followers_are_gone():
    # TODO 264 (19 Nov): the costmap draws the lanes; lane:=fake and the follower went.
    with pytest.raises(ValueError, match='lane:=fake'):
        started(SIM, world='road', lane='fake')
    assert 'lane_follower.launch.py' not in included(started(SIM, world='road', lane='true'))


def test_camera_lanes_start_the_lane_finder_and_reach_the_costmap():
    # lanes:=camera (TODO 264): the lane finder's lines into the global costmap.
    sent = included(started(SIM, world='road', lanes='camera'))
    assert sent['lane_finder.launch.py'] == {'lane_finder_impl': 'rust'}
    nav = sent['navigation.launch.py']
    assert (nav['lane_source'], nav['lane_costs']) == ('camera', '')
    both = included(started(SIM, world='road', lanes='both'))['navigation.launch.py']
    assert both['lane_source'] == 'both' and both['lane_costs'].endswith('road.lanes.yaml')
    # Off (ours' lanes level): the lane source stays the map's (the lane finder may still
    # run, for ours' lane pose).
    off = included(started(SIM, world='road'))
    assert off['navigation.launch.py']['lane_source'] == 'map'
    assert 'lane_finder.launch.py' not in included(started(SIM, world='road', pose='ekf'))
    with pytest.raises(ValueError, match='lane_source:=camera'):
        started(SIM, world='empty', lanes='camera')


def test_bad_values_stop_the_launch():
    with pytest.raises(ValueError, match='pick one of'):
        started(SIM, world='moon')
    with pytest.raises(ValueError, match='lane:=maybe'):
        started(SIM, lane='maybe')


def cameras_command(actions):
    """Return the cameras' command line (sim_cameras), or None if they don't run."""
    for a in actions:
        if isinstance(a, ExecuteProcess) and a.name and \
                perform_substitutions(LaunchContext(), a.name) == 'sim_cameras':
            return [perform_substitutions(LaunchContext(), c) for c in a.cmd]
    return None


def test_esp32_stand_in_is_the_rust_firmware_on_the_same_port_and_name():
    """esp32:=true runs virtual_esp32 as sim_esp32; esp32_impl:= takes only rust (17 Dec)."""
    assert included(started(SIM, esp32='true'))['ravensim.launch.py']['esp32_impl'] == 'rust'
    port = 47000 + int(os.environ.get('ROS_DOMAIN_ID', '0'))
    rust = node(started(RAVENSIM, esp32='true'), 'sim_esp32')
    assert (rust._Node__package, rust._Node__node_executable) == ('aav_spine_sim',
                                                                  'virtual_esp32')
    assert parameters(rust)['port'] == port
    assert parameters(rust)['status_port'] == 8766
    assert parameters(rust)['use_sim_time'] is True
    # The bridge sends version 1 frames: the Rust one reads the same.
    assert parameters(rust)['frame_version'] == 1
    # The bridge's steering sign, so the car turns the way it means (TODO 10a).
    assert parameters(rust)['steering_sign'] == -1.0
    other = node(started(RAVENSIM, esp32='true', esp32_status_port='8796'), 'sim_esp32')
    assert parameters(other)['status_port'] == 8796
    for gone in ('cpp', 'python'):
        with pytest.raises(ValueError, match='esp32_impl'):
            started(RAVENSIM, esp32='true', esp32_impl=gone)


def test_ravensim_runs_the_sensors_only_where_the_world_renders_them():
    actions = started(RAVENSIM, world='empty')
    assert parameters(node(actions, 'sim_adapter'))['radar'] is False
    assert parameters(node(actions, 'simulator'))['lidar'] is False
    # One node per sensor, as on the car; the radar's only where the world renders it.
    assert 'simulator' in names(actions)
    # The GPS is its part's launch file (the digital twin, step 2), included; so is the
    # IMU (physics and sensor parts, step 1), with no model under plain.
    assert included(actions)['part_gps.launch.py'] == {'gps_part': 'real',
                                                       'use_sim_time': 'true',
                                                       'gps_announce_delay': '0.0'}
    assert included(actions)['part_imu.launch.py'] == {'imu_part': 'sim',
                                                       'use_sim_time': 'true'}
    assert parameters(node(actions, 'simulator'))['sensor_noise'] == 'plain'
    assert not {'sim_radar', 'sim_camera_relay', 'sim_cameras'} & names(actions)
    for world in ('road', 'test_lot'):
        actions = started(RAVENSIM, world=world)
        assert parameters(node(actions, 'sim_adapter'))['radar'] is True, world
        assert parameters(node(actions, 'sim_adapter'))['rendered'] is True, world
        assert 'sim_radar' in names(actions), world
        assert parameters(node(actions, 'simulator'))['world'].endswith(f'{world}.sdf')
        assert cameras_command(actions) is not None, world
    # No Gazebo left: no gz sim, no bridges, no spawning.
    road = names(started(RAVENSIM, world='road'))
    assert not any(n.startswith(('gz_', 'spawn_')) for n in road)


def remaps(a):
    """Return the node's remappings, as (from, to) text."""
    return [tuple(part if isinstance(part, str)
                  else perform_substitutions(LaunchContext(), list(part)) for part in pair)
            for pair in (a._Node__remappings or [])]


def test_faults_route_the_lidar_through_its_relay():
    # TODO 246: fault.lidar can stop or freeze the lidar, only with faults:=true.
    plain = started(RAVENSIM, world='road')
    assert 'sim_lidar_relay' not in names(plain)
    assert remaps(node(plain, 'simulator')) == []
    faulty = started(RAVENSIM, world='road', faults='true')
    assert {'sim_lidar_relay', 'sim_camera_relay'} <= names(faulty)
    assert remaps(node(faulty, 'simulator')) == [('/sensors/lidar/points',
                                                  '/vehicle/sim/lidar/points')]
    # No lidar, no relay.
    no_lidar = started(RAVENSIM, world='road', faults='true', lidar='false')
    assert 'sim_lidar_relay' not in names(no_lidar)


def test_real_sensors_go_through_their_own_nodes():
    # 28 Dec: Ravensim's lidar and front left picture are moved aside; nothing else changes.
    actions = started(RAVENSIM, world='road', lidar='real', cameras='real')
    assert remaps(node(actions, 'simulator')) == [('/sensors/lidar/points',
                                                   '/vehicle/sim/lidar/points')]
    assert parameters(node(actions, 'sim_adapter'))['lidar'] is True
    assert ('front_left=/vehicle/sim/camera/front_left/image_raw'
            in ' '.join(cameras_command(actions)))
    assert not {'sim_lidar_relay', 'sim_camera_relay'} & names(actions)
    with pytest.raises(ValueError, match='faults'):
        started(RAVENSIM, world='road', lidar='real', faults='true')


def test_the_real_sensors_arguments_are_the_same_in_both_files():
    part = load('aav_sim_models', 'part_real_sensors.launch.py')
    assert SIM.REAL_SENSORS == {k: v for k, (v, _) in part.ARGUMENTS.items()}


def test_a_sensor_shared_by_another_computer_is_a_real_one_from_there():
    # The Garage, step 6: the same path as a sensor plugged in here, but no driver here.
    sent = included(started(SIM, world='road', world_range='LOCALHOST',
                            lidar='from/lab_mac', cameras='from/den_pc'))
    assert (sent['ravensim.launch.py']['lidar'],
            sent['ravensim.launch.py']['cameras']) == ('real', 'real')
    asked = sent['part_real_sensors.launch.py']
    assert (asked['real_lidar_from'], asked['real_camera_from']) == ('lab_mac', 'den_pc')
    assert asked['world_range'] == 'LOCALHOST'
    part = load('aav_sim_models', 'part_real_sensors.launch.py')
    context = LaunchContext()
    context.launch_configurations.update(asked)
    actions = part.parts(context)
    assert names(actions) == {'real_lidar', 'real_camera_driver', 'real_camera', 'sensor_link'}
    assert parameters(node(actions, 'sensor_link'))['lidar_from'] == 'lab_mac'
    assert node(actions, 'real_camera_driver').node_executable == 'republish'
    # Plugged in here: the stock drivers, and no link.
    here = included(started(SIM, world='road', lidar='real', cameras='real'))
    context = LaunchContext()
    context.launch_configurations.update(here['part_real_sensors.launch.py'])
    assert 'sensor_link' not in names(part.parts(context))


def test_a_shared_sensor_is_said_under_its_computers_name():
    share = load('aav_sim_models', 'share_sensor.launch.py')
    context = LaunchContext()
    context.launch_configurations.update(computer='lab_mac', sensor='lidar', camera='0',
                                         lidar_ip='192.168.1.201', lidar_port='2368')
    drivers = share.setup(context)
    assert names(drivers) == {'lidar_driver', 'lidar_cloud'}
    context.launch_configurations['sensor'] = 'gps'
    with pytest.raises(ValueError, match='camera or lidar'):
        share.setup(context)


def test_ravensim_obstacle_and_start_pose():
    actions = started(RAVENSIM, world='road', obstacle='true', start_y='0.3', start_yaw='0.1')
    sim = parameters(node(actions, 'simulator'))
    assert (sim['start_y'], sim['start_yaw']) == (0.3, 0.1)
    assert sim['obstacle'] is True
    assert sim['obstacle_model'].endswith(os.path.join('obstacle', 'model.sdf'))
    assert (sim['obstacle_x'], sim['obstacle_y']) == (15.5, 0.0)
    assert parameters(node(started(RAVENSIM, world='road'), 'simulator'))['obstacle'] is False


def test_ravensim_body_springs_from_vehicle_yaml_or_a_hidden_car(tmp_path):
    def springs(value):
        return parameters(node(started(RAVENSIM, world='empty', body_springs=value),
                               'simulator'))['body_springs']
    assert springs('false') == ''
    assert springs('true').endswith(os.path.join('config', 'vehicle.yaml'))
    # RUN ALL's hidden car (tools/run_all.py): another file's springs, the drivers' unchanged.
    hidden = tmp_path / 'hidden-vehicle.yaml'
    hidden.write_text('vehicle: {}\n')
    assert springs(str(hidden)) == str(hidden)
    with pytest.raises(RuntimeError, match='true, false or a vehicle file'):
        springs(str(tmp_path / 'none.yaml'))


def test_the_cameras_lockstep_under_software_rendering(monkeypatch):
    monkeypatch.delenv('AAV_SOFTWARE_GL', raising=False)
    assert parameters(node(started(RAVENSIM, world='road'), 'simulator'))[
        'camera_lockstep'] is False
    monkeypatch.setenv('AAV_SOFTWARE_GL', '1')     # tools/software_gl.sh
    assert parameters(node(started(RAVENSIM, world='road'), 'simulator'))[
        'camera_lockstep'] is True
    # Said outright, either way; and never with no cameras to wait for.
    assert parameters(node(started(RAVENSIM, world='road', camera_lockstep='false'),
                           'simulator'))['camera_lockstep'] is False
    assert parameters(node(started(RAVENSIM, world='road', cameras='false'),
                           'simulator'))['camera_lockstep'] is False
    monkeypatch.delenv('AAV_SOFTWARE_GL')
    assert parameters(node(started(RAVENSIM, world='road', camera_lockstep='true'),
                           'simulator'))['camera_lockstep'] is True
    sent = included(started(SIM, world='road', camera_lockstep='true'))['ravensim.launch.py']
    assert sent['camera_lockstep'] == 'true'


def test_virtual_cars_side_by_side_run_at_real_time():
    # pixi run virtualcars (the digital twin, step 5): real_time_factor and
    # camera_lockstep:=false reach the simulator, through sim.launch.py.
    sent = included(started(SIM, world='road', real_time_factor='1.0',
                            camera_lockstep='false'))['ravensim.launch.py']
    assert (sent['real_time_factor'], sent['camera_lockstep']) == ('1.0', 'false')
    assert included(started(SIM, world='road'))['ravensim.launch.py'][
        'real_time_factor'] == '1.0'
    sim = parameters(node(started(RAVENSIM, world='road', real_time_factor='1.0',
                                  camera_lockstep='false'), 'simulator'))
    assert (sim['real_time_factor'], sim['camera_lockstep']) == (1.0, False)
    fast = parameters(node(started(RAVENSIM, world='road', real_time_factor='0'), 'simulator'))
    assert fast['real_time_factor'] == 0.0


def test_virtual_cars_run_a_slower_clock_the_single_car_keeps_1000():
    # Every node on sim time wakes for each /clock: virtual cars send clock_hz:=200.
    assert included(started(SIM, world='road'))['ravensim.launch.py']['clock_hz'] == '1000'
    assert included(started(SIM, world='road', clock_hz='200'))['ravensim.launch.py'][
        'clock_hz'] == '200'
    assert parameters(node(started(RAVENSIM, world='road', clock_hz='200'),
                           'simulator'))['clock_hz'] == 200.0


def test_the_cameras_graphics_pass_through():
    sent = included(started(SIM, world='road', graphics='simple'))['ravensim.launch.py']
    assert sent['graphics'] == 'simple'
    assert included(started(SIM, world='road'))['ravensim.launch.py']['graphics'] == 'auto'


def test_the_season_passes_through():
    sent = included(started(SIM, world='road', season='christmas'))['ravensim.launch.py']
    assert sent['season'] == 'christmas'
    assert included(started(SIM, world='road'))['ravensim.launch.py']['season'] == 'auto'


def test_the_sun_time_passes_through():
    sent = included(started(SIM, world='road', sun_time='2026-06-21T17:30'))
    assert sent['ravensim.launch.py']['sun_time'] == '2026-06-21T17:30'
    assert included(started(SIM, world='road'))['ravensim.launch.py']['sun_time'] == ''


def test_the_old_simulator_names_are_refused():
    with pytest.raises(ValueError, match='old name'):
        started(SIM, simulator='own')
    with pytest.raises(ValueError, match='Gazebo was removed'):
        started(SIM, simulator='gazebo')


def test_the_lidar_only_where_the_world_renders_it():
    road = started(RAVENSIM, world='road', lidar='true')
    assert parameters(node(road, 'simulator'))['lidar'] is True
    lot = started(RAVENSIM, world='test_lot', lidar='true')
    assert parameters(node(lot, 'simulator'))['lidar'] is True
    actions = started(RAVENSIM, world='empty', lidar='true')
    assert parameters(node(actions, 'simulator'))['lidar'] is False


def test_the_lidar_is_on_by_default():
    road = started(RAVENSIM, world='road')
    assert parameters(node(road, 'simulator'))['lidar'] is True
    assert included(started(SIM, world='road'))['ravensim.launch.py']['lidar'] == 'true'
    off = started(RAVENSIM, world='road', lidar='false')
    assert parameters(node(off, 'simulator'))['lidar'] is False


def test_the_chase_camera_only_where_the_world_renders_it():
    road = started(RAVENSIM, world='road')
    assert '--cameras' not in cameras_command(road)     # all four, the chase camera too
    jpeg = node(road, 'chase_jpeg')
    assert (jpeg.node_package, jpeg.node_executable) == ('image_transport', 'republish')
    assert included(started(SIM, world='road'))['ravensim.launch.py']['chase_camera'] == 'true'
    for actions in (started(RAVENSIM, world='empty'),
                    started(RAVENSIM, world='road', chase_camera='false')):
        assert 'chase_jpeg' not in names(actions)
    cmd = cameras_command(started(RAVENSIM, world='road', chase_camera='false'))
    assert cmd[cmd.index('--cameras') + 1] == 'front_left,front_right,rear'


def test_cameras_chase_starts_the_chase_camera_alone():
    # The tools' scenes (20 Dec: the hard stop, RUN ALL, the Lab): a picture to watch, the
    # car's own cameras off.
    road = started(RAVENSIM, world='road', cameras='chase')
    cmd = cameras_command(road)
    assert cmd[cmd.index('--cameras') + 1] == 'chase'
    assert 'chase_jpeg' in names(road)
    assert 'sim_camera_relay' not in names(started(RAVENSIM, world='road', cameras='chase',
                                                   faults='true'))
    assert included(started(SIM, world='road', cameras='chase'))[
        'ravensim.launch.py']['cameras'] == 'chase'
    assert 'chase_jpeg' not in names(started(RAVENSIM, world='empty', cameras='chase'))
    # The measured sensors' camera slot names the car's cameras: left out (20 Dec: the
    # cameras refused "--camera-rate: no camera called front_left").
    measured = cameras_command(started(RAVENSIM, world='road', cameras='chase',
                                       sensor_noise='measured'))
    assert '--camera-rate' not in measured


def test_the_spine_in_the_loop_runs_the_rust_bridge_unless_asked():
    def bridge(**args):
        actions = started(RAVENSIM, world='empty', spine='true', **args)
        a = node(actions, 'spine_bridge')
        return a.node_package, a.node_executable

    assert bridge() == ('aav_spine', 'spine_bridge')
    with pytest.raises(ValueError, match='bridge:=python'):     # went 15 Dec
        bridge(bridge='python')
    with pytest.raises(ValueError, match='bridge:=cpp'):
        bridge(bridge='cpp')


def test_ndt_needs_the_test_lot_the_lidar_and_its_map(tmp_path, monkeypatch):
    # docs/designs/2026-10-29_ndt.md: off without its map (ndt_ekf:=auto, 3 Dec).
    monkeypatch.chdir(tmp_path)
    assert 'ndt.launch.py' not in included(started(SIM, world='test_lot'))
    map_file = tmp_path / 'test_lot.pcd'
    with pytest.raises(ValueError, match='world:=test_lot'):
        started(SIM, ndt='true', ndt_map=str(map_file))         # the empty world
    with pytest.raises(ValueError, match='lidar:=true'):
        started(SIM, world='test_lot', lidar='false', ndt='true', ndt_map=str(map_file))
    with pytest.raises(ValueError, match='pixi run ndt-map drive'):
        started(SIM, world='test_lot', ndt='true', ndt_map=str(map_file))
    map_file.write_bytes(b'')
    sent = included(started(SIM, world='test_lot', ndt='true', ndt_map=str(map_file),
                            start_y='4.0', start_yaw='1.0'))['ndt.launch.py']
    # The start pose is the car's, as AMCL's; on simulated time.
    assert sent == {'use_sim_time': 'true', 'ndt_map': str(map_file), 'ndt_x': '0.0',
                    'ndt_y': '4.0', 'ndt_yaw': '1.0', 'ndt_chunks': ''}


def campus_files(folder):
    made = folder / 'maps' / 'campus'
    made.mkdir(parents=True)
    (made / 'campus.sdf').write_text(
        '<sdf><world><plugin name="ravensim::sensors"/></world></sdf>')
    (made / 'place.yaml').write_text('start: {x: 49.25, y: -70.75, yaw: 0.5}\n')
    (folder / 'maps' / 'ndt').mkdir()
    (folder / 'maps' / 'ndt' / 'campus.pcd').write_bytes(b'')


def test_the_campus_starts_the_car_in_its_lot_with_its_own_maps(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    campus_files(tmp_path)
    sent = included(started(SIM, world='campus', ndt='true'))
    ravensim = sent['ravensim.launch.py']
    assert (ravensim['start_x'], ravensim['start_y'], ravensim['start_yaw']) == (
        '49.25', '-70.75', '0.5')
    ndt = sent['ndt.launch.py']
    assert (ndt['ndt_x'], ndt['ndt_y']) == ('49.25', '-70.75')
    assert ndt['ndt_map'].endswith('campus.pcd') and ndt['ndt_min_score'] == '1.3'
    assert sent['geofence.launch.py']['centre_x'] == '49.25'
    # No chunks made: the whole map.
    assert ndt['ndt_chunks'] == ''


def test_ndt_on_the_campus_takes_its_chunks_when_they_are_made(tmp_path, monkeypatch):
    # TODO 175: scored as good as the whole map (15 Nov), so the default once made.
    monkeypatch.chdir(tmp_path)
    campus_files(tmp_path)
    (tmp_path / 'maps' / 'campus' / 'chunks' / 'ndt').mkdir(parents=True)
    (tmp_path / 'maps' / 'campus' / 'chunks' / 'chunks.yaml').write_text('size: 64\n')
    ndt = included(started(SIM, world='campus', ndt='true'))['ndt.launch.py']
    assert ndt['ndt_chunks'] == os.path.join('maps', 'campus', 'chunks', 'ndt')
    # off: the whole map; another map of the campus: no chunks of it.
    assert included(started(SIM, world='campus', ndt='true', ndt_chunks='off'))[
        'ndt.launch.py']['ndt_chunks'] == ''
    other = tmp_path / 'other.pcd'
    other.write_bytes(b'')
    assert included(started(SIM, world='campus', ndt='true', ndt_map=str(other)))[
        'ndt.launch.py']['ndt_chunks'] == ''


def test_ndt_takes_its_cubes_from_the_voxels_where_they_were_baked(tmp_path, monkeypatch):
    # The default since 15 Dec: the voxels/ layer beside the chunks, where baked; else
    # the chunks' points; ndt_cubes:=pcd by hand. ndt.launch.py checks the layer.
    monkeypatch.chdir(tmp_path)
    campus_files(tmp_path)
    chunks = tmp_path / 'maps' / 'campus' / 'chunks'
    (chunks / 'ndt').mkdir(parents=True)
    (chunks / 'chunks.yaml').write_text('size: 64\n')
    assert 'ndt_cubes' not in included(started(SIM, world='campus', ndt='true'))[
        'ndt.launch.py']
    (chunks / 'voxels').mkdir()
    assert included(started(SIM, world='campus', ndt='true'))[
        'ndt.launch.py']['ndt_cubes'] == 'voxels'
    assert included(started(SIM, world='campus', ndt='true', ndt_cubes='pcd'))[
        'ndt.launch.py']['ndt_cubes'] == 'pcd'


def test_the_campus_start_can_be_moved(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    campus_files(tmp_path)
    ravensim = included(started(SIM, world='campus', start_x='124', start_y='-98'))[
        'ravensim.launch.py']
    assert (ravensim['start_x'], ravensim['start_y']) == ('124', '-98')


def test_ndt_ekf_is_on_by_default_where_the_world_has_its_map(tmp_path, monkeypatch):
    # auto, the default since 3 Dec: off with no NDT map (the global EKF on GPS alone)...
    monkeypatch.chdir(tmp_path)

    def localization(**args):
        sent = included(started(SIM, **args))
        return sent['localization.launch.py']['ndt_ekf'], 'ndt.launch.py' in sent

    assert localization(world='test_lot') == ('false', False)
    # ... on once the lot's map is there, NDT with it.
    (tmp_path / 'maps' / 'ndt').mkdir(parents=True)
    (tmp_path / SIM.DEFAULT_NDT_MAP).write_bytes(b'')
    assert localization(world='test_lot') == ('true', True)
    # Not where NDT can't run: no lidar, or a world without its own NDT map.
    assert localization(world='test_lot', lidar='false') == ('false', False)
    assert localization(world='road') == ('false', False)
    # Given by hand, false wins; so does the stack's GPS-only pose.
    assert localization(world='test_lot', ndt_ekf='false') == ('false', False)
    assert localization(world='test_lot', pose='gps_ekf') == ('false', False)


def test_ndt_ekf_starts_ndt_and_feeds_its_pose_to_the_global_ekf(tmp_path):
    map_file = tmp_path / 'test_lot.pcd'
    map_file.write_bytes(b'')
    sent = included(started(SIM, world='test_lot', ndt_ekf='true', ndt_map=str(map_file)))
    assert sent['localization.launch.py']['ndt_ekf'] == 'true'
    assert 'ndt.launch.py' in sent                      # ndt:=true is implied
    with pytest.raises(ValueError, match='lidar:=true'):
        started(SIM, world='test_lot', lidar='false', ndt_ekf='true', ndt_map=str(map_file))


LOCALIZATION = load('aav_localization', 'localization.launch.py')
# ekf_global, the localization slot's part (the digital twin, step 2).
PART_LOCALIZATION = load('aav_localization', 'part_localization.launch.py')


def global_ekf_files(**args):
    """Return the parameter files ekf_global is given, by name."""
    (ekf,) = PART_LOCALIZATION.global_ekf(context_for(PART_LOCALIZATION, **args))
    return [os.path.basename(str(p.evaluate(LaunchContext())))
            for p in ekf._Node__parameters if isinstance(p, ParameterFile)]


def test_the_global_ekf_reads_ndt_only_with_ndt_ekf():
    assert global_ekf_files() == ['ekf_global.yaml']
    assert global_ekf_files(ndt_ekf='true') == ['ekf_global.yaml', 'ekf_global_ndt.yaml']
    path = os.path.join(get_package_share_directory('aav_localization'), 'config',
                        'ekf_global_ndt.yaml')
    with open(path) as f:
        p = yaml.safe_load(f)['ekf_global']['ros__parameters']
    assert p['pose0'] == '/localization/ndt/pose'
    # x, y and yaw only: a flat lot (design N1); never height, roll or pitch.
    assert [i for i, on in enumerate(p['pose0_config']) if on] == [0, 1, 5]
    assert p['pose0_differential'] is False
    assert 0 < p['pose0_rejection_threshold'] < 10
    # NDT's poses come late (the cloud's stamp): put each in at its own time.
    assert p['smooth_lagged_data'] is True and p['history_length'] >= 0.5


def test_ndt_leads_only_with_pose_source_ndt(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)     # maps/ndt/ is looked for here: not this computer's own
    # TODO 210, a challenger: off by default (today's GPS-led EKF, the GPS watched as ever).
    sent = included(started(SIM, world='test_lot'))
    assert sent['localization.launch.py']['pose_source'] == 'gps'
    inputs = sent['watchdog.launch.py']['inputs'].split(',')
    assert 'gps' in inputs and 'pose_check' not in inputs
    assert sent['geofence.launch.py']['fix_topic'] == '/localization/gps/odom'
    map_file = tmp_path / 'test_lot.pcd'
    map_file.write_bytes(b'')
    sent = included(started(SIM, world='test_lot', pose_source='ndt', ndt_map=str(map_file)))
    assert 'ndt.launch.py' in sent                      # NDT runs
    assert sent['localization.launch.py']['pose_source'] == 'ndt'
    assert sent['localization.launch.py']['pose_trust_score'] == ''   # the lot: the file's
    # The GPS's checks warn only; pose_check's HOLD stops; the geofence hears either's fix.
    inputs = sent['watchdog.launch.py']['inputs'].split(',')
    assert {'gps_check', 'pose_check'} <= set(inputs) and 'gps' not in inputs
    assert sent['geofence.launch.py']['fix_topic'] == '/localization/pose_check/fix'
    with pytest.raises(ValueError, match='pose_source'):
        started(SIM, world='test_lot', pose_source='lidar')
    # NDT beside the GPS: pose_check watches the two.
    sent = included(started(SIM, world='test_lot', ndt_ekf='true', ndt_map=str(map_file)))
    assert {'gps', 'pose_check'} <= set(sent['watchdog.launch.py']['inputs'].split(','))
    with pytest.raises(ValueError, match='truth_pose'):
        started(SIM, world='test_lot', pose_source='ndt', truth_pose='true',
                ndt_map=str(map_file))


def test_ndt_leading_on_the_campus_has_the_campus_trust_score(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    campus_files(tmp_path)
    sent = included(started(SIM, world='campus', pose_source='ndt'))
    assert float(sent['localization.launch.py']['pose_trust_score']) == pytest.approx(
        worlds.CAMPUS_POSE_TRUST)


def test_ndt_min_score_typed_by_hand_wins_over_the_worlds(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    campus_files(tmp_path)
    sent = included(started(SIM, world='campus'))['ndt.launch.py']
    assert float(sent['ndt_min_score']) == pytest.approx(worlds.CAMPUS_NDT_MIN_SCORE)
    sent = included(started(SIM, world='campus', ndt_min_score='1.3'))['ndt.launch.py']
    assert float(sent['ndt_min_score']) == pytest.approx(1.3)
    assert float(sent['ndt_min_height']) == pytest.approx(worlds.CAMPUS_NDT_FLOOR)


def test_beside_the_gps_pose_check_only_watches():
    context = context_for(LOCALIZATION, ndt_ekf='true')
    (check,) = LOCALIZATION.pose_check_node(context)
    values = {}
    for v in evaluate_parameters(context, check._Node__parameters):
        if isinstance(v, dict):
            values.update(v)
    assert values['leads'] is False
    assert LOCALIZATION.pose_check_node(
        context_for(LOCALIZATION, ndt_ekf='true', gps='false')) == []


def test_with_ndt_leading_the_global_ekf_reads_both_through_pose_check():
    assert LOCALIZATION.pose_check_node(context_for(LOCALIZATION)) == []
    assert global_ekf_files(pose_source='ndt') == [
        'ekf_global.yaml', 'ekf_global_ndt.yaml', 'ekf_global_ndt_leads.yaml']
    path = os.path.join(get_package_share_directory('aav_localization'), 'config',
                        'ekf_global_ndt_leads.yaml')
    with open(path) as f:
        p = yaml.safe_load(f)['ekf_global']['ros__parameters']
    # The receiver's own sigma here (no gps_cov_scale), so its own gate: 10 sigma.
    assert p == {'pose0': '/localization/pose_check/ndt_pose',
                 'odom1': '/localization/pose_check/gps_odom',
                 'odom1_pose_rejection_threshold': 10.0}
    context = context_for(LOCALIZATION, pose_source='ndt', pose_trust_score='1.7')
    (check,) = LOCALIZATION.pose_check_node(context)
    assert check._Node__node_executable == 'pose_check'
    values = {}
    for v in evaluate_parameters(context, check._Node__parameters):
        if isinstance(v, dict):
            values.update(v)
    assert values['trust_score'] == 1.7
    with pytest.raises(ValueError, match='pose_source'):
        global_ekf_files(pose_source='both')


def test_the_wide_ndt_gate_is_ravensims_default_and_only_where_ndt_feeds_the_filter():
    # 6 Dec, the GPS drifts; Ravensim's default since 14 Dec (narrow: 5 sigma, as before).
    assert included(started(SIM, world='test_lot'))['localization.launch.py'][
        'ndt_gate'] == 'wide'
    assert included(started(SIM, world='test_lot', ndt_gate='narrow'))[
        'localization.launch.py']['ndt_gate'] == 'narrow'
    assert global_ekf_files(ndt_ekf='true', ndt_gate='narrow') == [
        'ekf_global.yaml', 'ekf_global_ndt.yaml']
    assert global_ekf_files(ndt_ekf='true', ndt_gate='wide') == [
        'ekf_global.yaml', 'ekf_global_ndt.yaml', 'ekf_global_ndt_wide.yaml']
    assert global_ekf_files(pose_source='ndt', ndt_gate='wide')[-1] == \
        'ekf_global_ndt_wide.yaml'
    assert global_ekf_files(ndt_gate='wide') == ['ekf_global.yaml']     # no NDT, no gate
    path = os.path.join(get_package_share_directory('aav_localization'), 'config',
                        'ekf_global_ndt_wide.yaml')
    with open(path) as f:
        p = yaml.safe_load(f)['ekf_global']['ros__parameters']
    assert p == {'pose0_rejection_threshold': 20.0}
    with pytest.raises(ValueError, match='ndt_gate'):
        global_ekf_files(ndt_ekf='true', ndt_gate='open')


def local_ekf_files(**args):
    """Return the parameter files ekf_local is given, by name."""
    (ekf,) = LOCALIZATION.local_ekf(context_for(LOCALIZATION, **args))
    return [os.path.basename(str(p.evaluate(LaunchContext())))
            for p in ekf._Node__parameters if isinstance(p, ParameterFile)]


def test_the_local_ekf_reads_its_one_file():
    # Its KISS-ICP twin (kiss_ekf:=true, ekf_local_kiss.yaml) went on 13 Dec.
    assert local_ekf_files() == ['ekf_local.yaml']


def test_the_campus_widens_the_fence_by_itself():
    # 200 m held the car at a campus junction 197 m from the start (15 Nov).
    assert SIM.fence_radius('', 'campus') == '600.0'
    assert SIM.fence_radius('', 'road') == '200.0'
    assert SIM.fence_radius(' 350 ', 'campus') == '350'


def test_the_watchdog_watches_only_our_nodes_that_run():
    # TODO 180 (Ben, 14 Nov: warn only): each name a node_* input of sensor_watchdog.yaml.
    ours = SIM.our_nodes(nav=True, costmap='own', planner='own', tracker='mpc',
                         navigator='own', smoother='own', behaviour=True, cubes=True,
                         things=False)
    assert 'node_planner' in ours and 'node_mpc' in ours
    assert 'node_things' not in ours
    trial = SIM.our_nodes(nav=True, costmap='own', planner='', tracker='mpc',
                          navigator='own', smoother='own', behaviour=False, cubes=False,
                          things=False)
    assert 'node_planner' not in trial
    assert {'node_mpc', 'status_mpc'} <= set(trial)
    # TODO 171 (Ben, 18 Nov: warn only): their status topics too, status_* inputs.
    assert {'status_costmap_local', 'status_costmap_global', 'status_planner',
            'status_navigator', 'status_mpc'} <= set(ours)
    assert 'status_planner' not in trial
    assert 'status_navigator' in trial
    assert SIM.our_nodes(nav=False, costmap='own', planner='own', tracker='mpc',
                         navigator='own', smoother='own', behaviour=True, cubes=False,
                         things=False) == ['node_ego', 'node_look_ahead']
    config = os.path.join(get_package_share_directory('aav_safety'), 'config',
                          'sensor_watchdog.yaml')
    with open(config) as f:
        rules = yaml.safe_load(f)['sensor_watchdog']['ros__parameters']
    for name in ours + trial:
        kind = 'status' if name.startswith('status_') else 'node'
        assert rules[name]['kind'] == kind and rules[name]['stop'] is False, name


def test_lane_pose_runs_the_lane_finder_and_feeds_the_global_ekf():
    # Ours' pick since 17 Nov (TODO 155), where a camera and a lane map are; the champions'
    # stack (best): the EKF on GPS alone; off without a camera when the stack chose it.
    assert included(started(SIM, world='road'))['localization.launch.py'][
        'lane_pose'] == 'true'
    assert included(started(SIM, world='road', stack='best'))['localization.launch.py'][
        'lane_pose'] == 'false'
    assert included(started(SIM, world='road', cameras='false'))['localization.launch.py'][
        'lane_pose'] == 'false'
    assert included(started(SIM, world='road', pose='ekf'))['localization.launch.py'][
        'lane_pose'] == 'false'
    actions = started(SIM, world='road', lane_pose='true')
    sent = included(actions)
    assert sent['localization.launch.py']['lane_pose'] == 'true'
    # The world's own lane map, though lane_map:= is empty (the behaviour planner's).
    assert sent['localization.launch.py']['lane_map'].endswith('road.lanes.yaml')
    assert sent['lane_finder.launch.py'] == {'lane_finder_impl': 'rust'}
    assert included(started(SIM, world='road', lane_pose='true',
                            lane_finder_impl='learned'))['lane_finder.launch.py'] == {
        'lane_finder_impl': 'learned'}
    with pytest.raises(ValueError, match='lane_finder_impl:=python'):   # removed 22 Nov
        started(SIM, world='road', lane_pose='true', lane_finder_impl='python')
    assert 'lane_follower.launch.py' not in sent        # nothing steers by the lane
    with pytest.raises(ValueError, match='lane_pose'):
        started(SIM, world='road', lane_pose='true', cameras='false')
    with pytest.raises(ValueError, match='truth_pose'):
        started(SIM, world='road', lane_pose='true', truth_pose='true')


def global_ekf_dicts(**args):
    """Return the parameters ekf_global is given as values (not files), as one dict."""
    context = context_for(PART_LOCALIZATION, **args)
    (ekf,) = PART_LOCALIZATION.global_ekf(context)
    found = {}
    for p in evaluate_parameters(context, ekf._Node__parameters):
        if isinstance(p, dict):
            found.update(p)
    return found


def test_the_global_ekf_reads_the_lane_pose_only_with_lane_pose():
    assert not any(k.startswith('pose') for k in global_ekf_dicts())
    p = global_ekf_dicts(lane_pose='true', lane_map='/x/lanes.yaml')
    assert p['pose0'] == '/localization/lane/pose'
    # x and y only: the covariance says which way across the lane.
    assert [i for i, on in enumerate(p['pose0_config']) if on] == [0, 1]
    assert 0 < p['pose0_rejection_threshold'] < 10
    assert p['smooth_lagged_data'] is True
    # With NDT's pose too, NDT keeps pose0 and the lane's is pose1.
    both = global_ekf_dicts(lane_pose='true', lane_map='/x/lanes.yaml', ndt_ekf='true')
    assert both['pose1'] == '/localization/lane/pose' and 'pose0' not in both
    (lane,) = LOCALIZATION.lane_pose_node(context_for(LOCALIZATION, lane_pose='true',
                                                      lane_map='/x/lanes.yaml'))
    assert lane._Node__node_executable == 'lane_pose'
    assert lane._Node__package == 'aav_lane_pose'      # Rust, the default (13 Dec)
    with pytest.raises(ValueError, match='lane_pose_impl'):     # the Python went 15 Dec
        LOCALIZATION.lane_pose_node(context_for(
            LOCALIZATION, lane_pose='true', lane_map='/x/lanes.yaml', lane_pose_impl='python'))
    assert LOCALIZATION.lane_pose_node(context_for(LOCALIZATION)) == []
    with pytest.raises(ValueError, match='lane_map'):
        LOCALIZATION.lane_pose_node(context_for(LOCALIZATION, lane_pose='true'))


def test_ours_runs_the_things_so_the_behaviour_can_hold_for_what_moves():
    # Ben, 16 Nov: "if we see a car people or stuff moving around us we should likely just
    # stop": the behaviour's hold reads the things (stacks.yaml's behaviour level).
    assert included(started(SIM, world='road'))['navigation.launch.py']['things'] == 'true'
    assert included(started(SIM, world='road', stack='best'))['navigation.launch.py'][
        'things'] == 'false'
    # The empty world has no lidar: the stack's things are off there, not an error.
    assert included(started(SIM))['navigation.launch.py']['things'] == 'false'


# rc_pad:=true (23 Nov): a PS4 gamepad as the FS-i6X, through the spine's own RC rules.
def test_rc_pad_fits_the_spine_a_receiver_and_starts_the_gamepad():
    actions = started(RAVENSIM, spine='true', rc_pad='true')
    assert {'rc_pad_joy', 'rc_pad', 'spine_sim'} <= names(actions)
    assert parameters(node(actions, 'spine_sim'))['rc'] is True
    assert parameters(node(actions, 'rc_pad'))['mode_start'] == 'high'
    assert parameters(node(actions, 'rc_pad'))['use_sim_time'] is True


def test_without_rc_pad_the_spine_has_no_receiver():
    actions = started(RAVENSIM, spine='true')
    assert not {'rc_pad_joy', 'rc_pad'} & names(actions)
    assert parameters(node(actions, 'spine_sim'))['rc'] is False


def test_rc_pad_needs_the_spine_and_a_mode_it_knows():
    with pytest.raises(ValueError, match='spine'):
        started(RAVENSIM, rc_pad='true')
    with pytest.raises(ValueError, match='high'):
        started(RAVENSIM, spine='true', rc_pad='true', rc_pad_mode='middle')


def test_sim_passes_rc_pad_to_ravensim():
    sent = included(started(SIM, spine='true', rc_pad='true', rc_pad_mode='low'))
    assert sent['ravensim.launch.py']['rc_pad'] == 'true'
    assert sent['ravensim.launch.py']['rc_pad_mode'] == 'low'


def test_goal_snap_reaches_navigation_off_by_default():
    assert included(started(SIM))['navigation.launch.py']['goal_snap'] == 'off'
    assert included(started(SIM, goal_snap='line'))['navigation.launch.py']['goal_snap'] == 'line'


def test_the_trajectory_reaches_navigation_on_by_default():
    # 3 Dec (Ben, 2 Dec: "lets get that working"); trajectory:=false, the fallback.
    assert included(started(SIM))['navigation.launch.py']['trajectory'] == 'true'
    sent = included(started(SIM, trajectory='false'))
    assert sent['navigation.launch.py']['trajectory'] == 'false'


def test_the_reference_reaches_navigation_the_trajectory_by_default():
    # 3 Dec: the followers take the trajectory's speed; reference:=path, the fallback.
    assert included(started(SIM))['navigation.launch.py']['reference'] == 'trajectory'
    sent = included(started(SIM, reference='path'))
    assert sent['navigation.launch.py']['reference'] == 'path'


def test_the_navigator_keeps_the_line_by_default():
    # 3 Dec (Ben, 2 Dec: "replan_from:=path should be the default then").
    assert included(started(SIM))['navigation.launch.py']['replan_from'] == 'path'
    sent = included(started(SIM, replan_from='car'))
    assert sent['navigation.launch.py']['replan_from'] == 'car'


def test_the_joysticks_driver_is_stock_unless_asked():
    # 1 Dec: our Ackermann joystick driver is a challenger, passed on to teleop.launch.py.
    assert included(started(SIM, teleop='true'))['teleop.launch.py']['joy_teleop'] == 'stock'
    sent = included(started(SIM, teleop='true', joy_teleop='ackermann'))
    assert sent['teleop.launch.py']['joy_teleop'] == 'ackermann'
    with pytest.raises(ValueError, match='joy_teleop'):
        started(SIM, teleop='true', joy_teleop='angle')


# Who's who (docs/designs/2026-12-03_digital-twin.md, step 1): car_file:=.
def a_car_file(tmp_path, kind='virtual', name='mpc-1'):
    path = tmp_path / f'{name}.yaml'
    path.write_text(f"name: {name}\ncolour: '#3cb44b'\nkind: {kind}\n")
    return str(path)


def test_no_car_file_no_announcer():
    assert 'car_announcer' not in names(started(SIM))


def test_a_car_file_announces_a_virtual_car_on_its_own_domain(tmp_path, monkeypatch):
    from aav_io_mux import domains
    asked = []
    monkeypatch.setattr(domains, 'car_on', lambda domain: asked.append(domain))
    monkeypatch.setenv('ROS_DOMAIN_ID', '61')
    path = a_car_file(tmp_path)
    actions = started(SIM, car_file=path)
    # It says the parts too (/system/parts), no keeper running (step 3).
    assert parameters(node(actions, 'car_announcer')) == {'car_file': path, 'parts': True}
    assert asked == [61]
    monkeypatch.setattr(domains, 'car_on', lambda domain: 'mpc-1')
    with pytest.raises(ValueError, match="domain 61 already has car 'mpc-1'"):
        started(SIM, car_file=path)
    monkeypatch.setenv('ROS_DOMAIN_ID', '42')
    with pytest.raises(ValueError, match='only on ROS domain 61-80, not 42'):
        started(SIM, car_file=path)
    with pytest.raises(ValueError, match='this launch starts a virtual car'):
        started(SIM, car_file=a_car_file(tmp_path, 'real', 'orin'))


def test_the_stands_check_is_off_by_default():
    sent = included(started(SIM))
    assert 'stands.launch.py' not in sent
    assert sent['ravensim.launch.py']['stands_twin'] == 'false'
    assert (sent['io_mux.launch.py']['target'], sent['io_mux.launch.py']['source']) == (
        'sim', 'sim')
    sim = started(RAVENSIM)
    assert 'part_imu.launch.py' in included(sim) and 'part_gps.launch.py' in included(sim)
    assert parameters(node(sim, 'sim_adapter'))['source'] == 'sim'


def test_stands_twin_plays_the_real_car_on_its_stands():
    # The virtual CUJ 4 (twin step 7): this car's wheels and lidar feed the stands model.
    sent = included(started(SIM, stands_twin='true', stands_publisher='stands_beat'))
    mux = sent['io_mux.launch.py']
    assert (mux['target'], mux['source'], mux['stands_publisher']) == (
        'stands', '', 'stands_beat')
    topics = mux['stands_topics'].split(',')
    assert {'/sensors/lidar/points', '/sensors/imu/data_raw', '/sensors/gps/fix',
            '/vehicle/odom'} <= set(topics)
    assert sent['stands.launch.py']['use_sim_time'] == 'true'
    assert sent['localization.launch.py']['ndt_ekf'] == 'false'
    with pytest.raises(ValueError, match='stands_twin'):
        started(SIM, stands_twin='true', ndt_ekf='true')
    # Ravensim: the body on its stands, out of the twin's way; no sim_imu or sim_gps here.
    sim = started(RAVENSIM, stands_twin='true')
    simulator = node(sim, 'simulator')
    assert parameters(simulator)['on_stands'] is True
    moved = dict(remaps(simulator))
    assert moved['vehicle/sim/truth'] == 'vehicle/sim/body/truth'
    assert moved['sensors/lidar/points'] == '/sensors/lidar/points_raw'
    assert 'part_imu.launch.py' not in included(sim)
    assert 'part_gps.launch.py' not in included(sim)
    adapter = node(sim, 'sim_adapter')
    assert parameters(adapter)['source'] == 'stands'
    assert dict(remaps(adapter)) == {
        'control/sim/actuator_cmd': 'control/car/actuator_cmd'}
    with pytest.raises(ValueError, match='stands_twin'):
        started(RAVENSIM, stands_twin='true', esp32='true')


def declared(module):
    """Return the launch arguments a launch file declares."""
    from launch.actions import DeclareLaunchArgument
    return {a.name for a in module.generate_launch_description().entities
            if isinstance(a, DeclareLaunchArgument)}


def test_the_detectors_runtime_is_not_the_backend_argument():
    """
    An included launch file's arguments can reach the next one included (17 Dec).

    The detector's runtime was `backend`: the geofence's `backend` (`sim`, from
    sim.launch.py) reached the Rust detector, which stopped ("backend:=sim: auto, coreml
    or ort").
    """
    detector = declared(load('aav_detector', 'detector.launch.py'))
    assert 'detector_backend' in detector
    assert 'backend' not in detector


def test_the_level_body_is_off_until_asked_and_only_warns():
    def level(actions):
        return [a for a in actions if isinstance(a, Node)
                and (a.node_package, a.node_executable) == ('aav_level_body', 'level_body')]

    plain = started(SIM)
    assert not level(plain)
    assert 'status_level_body' not in included(plain)['watchdog.launch.py']['inputs'].split(',')
    on = started(SIM, level_body='true', deskew='true')
    assert len(level(on)) == 1
    sent = included(on)
    assert 'status_level_body' in sent['watchdog.launch.py']['inputs'].split(',')
    assert sent['navigation.launch.py']['level_body'] == 'true'
    assert sent['navigation.launch.py']['deskew'] == 'true'
