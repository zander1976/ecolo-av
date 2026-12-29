"""
car.launch.py: the machine files, and the launch arguments that win over them.

Each test runs a launch file's own setup, car.launch.py's or sensors.launch.py's, with
some arguments, and looks at what it would start. Nothing starts: no ROS, no devices.
"""

import importlib.util
import json
import os

from aav_description import stacks, vehicle
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.conditions import InvalidConditionExpressionError
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters
import pytest
import yaml


def load(package, name):
    path = os.path.join(get_package_share_directory(package), 'launch', name)
    spec = importlib.util.spec_from_file_location(name.replace('.', '_'), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


CAR = load('aav_bringup', 'car.launch.py')
SENSORS = load('aav_sensors', 'sensors.launch.py')
MACHINES = sorted(f[:-len('.yaml')] for f in os.listdir(
    os.path.join(get_package_share_directory('aav_bringup'), 'config', 'machines')))


@pytest.fixture(autouse=True)
def no_car_lane_map_here(monkeypatch, tmp_path):
    """Put the car's lane map nowhere, unless a test gives one: the same on every computer."""
    monkeypatch.setattr(vehicle, 'CAR_LANE_MAP', str(tmp_path / 'nowhere' / 'lanes.yaml'))
    monkeypatch.setattr(vehicle, 'CAR_TILES', str(tmp_path / 'nowhere' / 'chunks'))
    # Nor a place somebody picked on this computer's page.
    monkeypatch.setenv('XDG_RUNTIME_DIR', str(tmp_path / 'nowhere'))


def context_for(launch_file, **args):
    """Return a launch context with the file's defaults, and these arguments on top."""
    context = LaunchContext()
    for declared in launch_file.generate_launch_description().get_launch_arguments():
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


def nodes(actions):
    return {(a.node_package, a.node_executable) for a in actions if isinstance(a, Node)}


@pytest.mark.parametrize('machine', MACHINES)
def test_every_machine_file_loads_and_starts(machine):
    assert CAR.load_machine(machine)['parts']
    started(CAR, machine=machine)


@pytest.mark.parametrize('machine', ['orin', 'all'])
def test_every_machine_runs_rfdetr(machine):
    # RF-DETR is the car's detector since 20 Oct; since 17 Dec the Rust one, from its ONNX
    # (ONNX Runtime: TensorRT, then CUDA, then the CPU on the Orin).
    config = CAR.load_machine(machine)
    assert config['parts']['detector']
    assert config['detector']['model'] == 'models/rf-detr-nano.onnx'
    assert 'detector' not in config.get('camera_stream', {})


def ready(monkeypatch, tmp_path, platform='linux'):
    """Make this computer one where the detector runs: built, its model, ONNX Runtime."""
    (tmp_path / 'models').mkdir(exist_ok=True)
    (tmp_path / 'models' / 'rf-detr-nano.onnx').write_text('')
    monkeypatch.setattr(CAR, 'workspace', lambda: str(tmp_path))
    monkeypatch.setattr(CAR, 'PLATFORM', platform)
    monkeypatch.setattr(CAR, 'built', lambda package, program: True)
    monkeypatch.setattr(CAR, 'onnxruntime', lambda: ('/opt/libonnxruntime.so', 'here'))
    return tmp_path


def test_the_detector_needs_its_program_model_and_runtime(monkeypatch, tmp_path):
    ready(monkeypatch, tmp_path)
    context = context_for(CAR, machine='orin')
    actions, read = CAR.detector(context, 'orin', {}, 'rust')
    sent = included(actions)['detector.launch.py']
    assert sent['model'] == str(tmp_path / 'models' / 'rf-detr-nano.onnx')
    assert (sent['detector'], sent['detector_impl']) == ('rfdetr', 'rust')
    assert read == ['/sensors/camera/front_left/image_raw']
    # Each missing piece skips it, saying why; the launch goes on.
    monkeypatch.setattr(CAR, 'onnxruntime', lambda: ('', 'no ONNX Runtime library'))
    assert CAR.detector(context, 'orin', {}, 'rust') == ([], [])
    assert CAR.SKIPPED['detector'] == 'no ONNX Runtime library'
    monkeypatch.setattr(CAR, 'PLATFORM', 'darwin')            # a Mac has it linked in
    assert CAR.detector(context, 'orin', {'model': 'models/rf-detr-nano.onnx'}, 'rust')[0]
    (tmp_path / 'models' / 'rf-detr-nano.onnx').unlink()
    assert CAR.detector(context, 'orin', {'model': 'models/rf-detr-nano.onnx'}, 'rust') == (
        [], [])
    assert 'export_model.py' in CAR.SKIPPED['detector']
    monkeypatch.setattr(CAR, 'built', lambda package, program: False)
    assert CAR.detector(context, 'orin', {}, 'rust') == ([], [])
    assert 'not built' in CAR.SKIPPED['detector']


def test_a_model_the_detector_cant_load_is_an_error():
    context = context_for(CAR, machine='orin')
    with pytest.raises(RuntimeError, match='export_model.py --format onnx'):
        CAR.detector(context, 'orin', {'model': 'models/rf-detr-nano.engine'}, 'rust')
    with pytest.raises(RuntimeError, match='RF-DETR only'):
        CAR.detector(context, 'orin', {'detector': 'yolo'}, 'rust')
    with pytest.raises(RuntimeError, match='raw pictures only'):
        CAR.detector(context, 'orin', {'compressed': True}, 'rust')
    with pytest.raises(ValueError, match='save/camera-stream-detector-py'):
        started(CAR, machine='orin', detector_impl='python')


def test_gps_false_turns_the_gps_off_where_the_machine_file_has_it():
    assert CAR.load_machine('all')['parts']['gps']
    on = included(started(CAR, machine='all'))
    assert on['sensors.launch.py']['gps'] == 'true'
    assert on['localization.launch.py']['gps'] == 'true'
    off = included(started(CAR, machine='all', gps='false'))
    assert off['sensors.launch.py']['gps'] == 'false'
    assert off['localization.launch.py']['gps'] == 'false'
    assert started(SENSORS, imu='false', gps='false') == []


def test_gps_true_starts_no_gps_where_none_is_plugged_in():
    for machine in ('laptop', 'motor_pi'):
        assert 'sensors.launch.py' not in included(started(CAR, machine=machine, gps='true'))


@pytest.mark.parametrize('value', ['False', '0'])
def test_false_is_read_as_ros_reads_it(value):
    assert included(started(CAR, machine='all', gps=value))['sensors.launch.py']['gps'] == \
        'false'


def test_the_gps_driver_argument_picks_the_driver():
    sent = included(started(CAR, machine='all', gps_driver='nmea'))
    assert sent['sensors.launch.py']['gps_driver'] == 'nmea'
    ublox = started(SENSORS, imu='false', gps_driver='ublox')
    assert nodes(ublox) == {('ublox_gps', 'ublox_gps_node')}
    nmea = included(started(SENSORS, imu='false', gps_driver='nmea'))
    assert nmea['gps_nmea.launch.py']['port'] == '/dev/aav/gps'


def test_ublox_gps_is_the_default():
    assert ('ublox_gps', 'ublox_gps_node') in nodes(started(SENSORS))


def test_the_imu_driver_is_the_rust_one():
    # The C++ driver (yahboom_imu_cpp) is gone, and with it the imu_driver argument.
    assert ('aav_imu_yahboom', 'imu_node') in nodes(started(SENSORS))
    assert 'imu_driver' not in included(started(CAR, machine='all'))['sensors.launch.py']


def test_the_radar_clusters_are_the_rust_node(monkeypatch):
    # The C++ node (aav_object_detection's dbscan) is gone: aav_radar_clusters replaced it.
    monkeypatch.setattr(CAR, 'load_machine', lambda machine: {'parts': {'radar_clusters': True}})
    sent = included(started(CAR, machine='orin'))
    assert sent['radar_clusters.launch.py'] == {
        'mock': 'false', 'eps': '0.8', 'minimum_points': '15'}
    clusters = load('aav_radar_clusters', 'radar_clusters.launch.py')
    started_nodes = {(a.node_package, a.node_executable)
                     for a in clusters.generate_launch_description().entities
                     if isinstance(a, Node)}
    assert ('aav_radar_clusters', 'radar_clusters') in started_nodes
    # With navigation on the same computer: in the lidar group, through navigation.
    monkeypatch.setattr(CAR, 'load_machine', lambda machine: {
        'parts': {'radar_clusters': True, 'navigation': True, 'lidar': True}})
    sent = included(started(CAR, machine='orin'))
    assert 'radar_clusters.launch.py' not in sent
    nav = sent['navigation.launch.py']
    assert (nav['lidar_group'], nav['radar_clusters'], nav['radar_eps'],
            nav['radar_minimum_points']) == ('true', 'true', '0.8', '15')
    sent = included(started(CAR, machine='orin', lidar_group='false'))
    assert sent['radar_clusters.launch.py']['minimum_points'] == '15'
    assert sent['navigation.launch.py']['radar_clusters'] == 'false'


def test_the_navigation_group_is_a_switch():
    # TODO 23: on by default since 15 Dec; nav_group:=false reaches navigation.
    assert included(started(CAR, machine='all'))['navigation.launch.py'][
        'nav_group'] == 'true'
    assert included(started(CAR, machine='all', nav_group='false'))[
        'navigation.launch.py']['nav_group'] == 'false'


def test_the_map_and_the_start_pose_reach_their_launch_files():
    sent = included(started(CAR, machine='all', map='/maps/site.yaml', start_x='1.5',
                            start_y='-2.0', start_yaw='0.3'))
    assert sent['navigation.launch.py']['map'] == '/maps/site.yaml'
    assert (sent['localization.launch.py']['start_x'], sent['localization.launch.py']['start_y'],
            sent['localization.launch.py']['start_yaw']) == ('1.5', '-2.0', '0.3')
    assert sent['localization.launch.py']['gps'] == 'true'
    default = included(started(CAR, machine='all'))['navigation.launch.py']['map']
    assert default.endswith(os.path.join('maps', 'empty.yaml'))


def a_hall(tmp_path):
    """Make a folder of maps: a mapped hall, and the campus's lanes beside it."""
    for name in ('scenes/hall/ndt/ndt.pcd', 'scenes/hall/ndt/map2d.yaml',
                 'campus/lanes.yaml', 'campus/campus.yaml'):
        path = tmp_path / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text('lanes: []\n')
    return str(tmp_path)


def test_a_picked_place_gives_its_maps_and_no_other_places(monkeypatch, tmp_path):
    # TODO T4: the page wrote the pick; the car starts again with it.
    maps = a_hall(tmp_path)
    monkeypatch.setattr(vehicle, 'CAR_LANE_MAP', f'{maps}/campus/lanes.yaml')
    monkeypatch.setenv('XDG_RUNTIME_DIR', str(tmp_path))
    (tmp_path / 'aav').mkdir()
    (tmp_path / 'aav' / 'place.json').write_text('{"place": "hall", "start": [1, 2, 0.5]}')
    car = included(started(CAR, machine='orin', web_maps=maps, places='true'))
    hall = f'{maps}/scenes/hall/ndt/'
    assert car['ndt.launch.py']['ndt_map'] == hall + 'ndt.pcd'
    assert car['ndt.launch.py']['ndt_x'] == '1.0' and car['ndt.launch.py']['ndt_yaw'] == '0.5'
    nav = car['navigation.launch.py']
    assert nav['map'] == nav['amcl_map'] == hall + 'map2d.yaml' and nav['amcl'] == 'true'
    # The campus's lanes, the car's default, are another place's.
    assert nav['lane_map'] == '' and nav['lanemap'] == ''
    page = json.loads(car['web.launch.py']['place'])
    assert (page['id'], page['how'], page['restart']) == ('hall', 'page', 'systemd')
    assert page['asked'] == {'ndt': hall + 'ndt.pcd', 'occupancy': hall + 'map2d.yaml',
                             'amcl': hall + 'map2d.yaml'}
    # One typed by hand wins, and the page is told.
    car = included(started(CAR, machine='orin', web_maps=maps, places='true', map='/x.yaml'))
    assert car['navigation.launch.py']['map'] == '/x.yaml'
    assert json.loads(car['web.launch.py']['place'])['by_hand'] == ['map:=/x.yaml']


def test_nobody_picked_changes_nothing(monkeypatch, tmp_path):
    monkeypatch.setenv('XDG_RUNTIME_DIR', str(tmp_path))
    plain = included(started(CAR, machine='orin', place='none'))
    page = included(started(CAR, machine='orin'))
    assert page['navigation.launch.py'] == plain['navigation.launch.py']
    assert 'ndt.launch.py' not in page
    said = json.loads(page['web.launch.py']['place'])
    assert (said['id'], said['how']) == ('', 'none')
    assert said['asked']['occupancy'].endswith('empty.yaml')


def test_the_lidar_runs_where_its_packets_go_and_navigation_reads_it():
    # The Jetson (orin) gets the VLP-16's packets: its driver runs there, and navigation
    # there reads it, with the stop zone watching it.
    sent = included(started(CAR, machine='orin'))
    assert sent['sensors.launch.py']['lidar'] == 'true'
    # Its cloud corrected for the car's motion (A21), but never on stands.
    assert sent['sensors.launch.py']['lidar_deskew'] == 'true'
    assert included(started(CAR, machine='orin', stands='true'))[
        'sensors.launch.py']['lidar_deskew'] == 'false'
    nav = sent['navigation.launch.py']
    assert (nav['lidar'], nav['stop_zone']) == ('true', 'true')
    # lidar:=false switches it off everywhere, whatever the machine file says. The lidar is
    # the Orin's only sensor now (imu/gps are on the localization Pi), so sensors.launch.py
    # drops out entirely.
    off = included(started(CAR, machine='orin', lidar='false', stands='true'))
    assert 'sensors.launch.py' not in off
    assert (off['navigation.launch.py']['lidar'],
            off['navigation.launch.py']['stop_zone']) == ('false', 'false')
    # A machine without the part starts no driver.
    assert 'sensors.launch.py' not in included(started(CAR, machine='laptop'))


def test_the_car_reverses_only_when_asked_and_where_the_lidar_sees_behind():
    # On by default since 1 Nov (Ben: "reverse and uturn should be in"): the roof lidar
    # watches behind.
    default = included(started(CAR, machine='orin'))['navigation.launch.py']
    assert default['reversing'] == 'true'
    off = included(started(CAR, machine='orin', reversing='false'))['navigation.launch.py']
    assert off['reversing'] == 'false'
    # Without the lidar nothing sees behind (the radar faces forward): forward only.
    blind = included(started(CAR, machine='orin', lidar='false', stands='true'))[
        'navigation.launch.py']
    assert blind['reversing'] == 'false'


def test_the_rear_camera_sees_behind_only_when_its_detector_reads_it_for_people():
    rear = '/sensors/camera/rear/image_raw'
    assert CAR.watches_behind({'extra_images': rear, 'labels': ''})
    assert CAR.watches_behind({'extra_images': f'/a, {rear}', 'labels': 'person, car'})
    assert not CAR.watches_behind({'extra_images': rear})            # stop signs only
    assert not CAR.watches_behind({'labels': ''})                    # the front camera only
    assert not CAR.watches_behind(None)


def test_the_watchdog_guards_navigation():
    sent = included(started(CAR, machine='all'))
    assert sent['watchdog.launch.py']['inputs'] == 'odom,imu,local,global,gps,speed,hud,joy,lidar'
    # The speed always (a runaway throttle); the steering only where it is measured: the
    # CAN spine, not today's UART with legacy.yaml's uplink off (audit #1).
    can = included(started(CAR, machine='all', actuators='can'))
    assert {'speed', 'steering'} <= set(can['watchdog.launch.py']['inputs'].split(','))
    # The lidar where this machine runs it (TODO 246's step 5e); lidar:=false, none.
    no_lidar = included(started(CAR, machine='all', lidar='false', stands='true'))
    assert 'lidar' not in no_lidar['watchdog.launch.py']['inputs'].split(',')
    alone = included(started(CAR, machine='motor_pi_alone'))     # no lidar on that Pi
    assert 'lidar' not in alone['watchdog.launch.py']['inputs'].split(',')
    no_gps = included(started(CAR, machine='all', gps='false'))
    assert 'gps' not in no_gps['watchdog.launch.py']['inputs']
    # The safety drivers rely on the HUD: watched unless the session has no screen.
    no_hud = included(started(CAR, machine='all', watch_hud='false'))
    assert 'hud' not in no_hud['watchdog.launch.py']['inputs'].split(',')
    # And on the stick: a dead pad holds every program (the audit of 23 Dec, 1.5).
    no_joy = included(started(CAR, machine='all', watch_joy='false'))
    assert 'joy' not in no_joy['watchdog.launch.py']['inputs'].split(',')
    # On the ground the wheels' cross check never pauses: no stands topic at all.
    assert 'stands_topic' not in sent['watchdog.launch.py']
    # On its stands (target:=stands) the interlock's heartbeat pauses it, 0.3 s a beat.
    stands = included(started(CAR, machine='orin', target='stands'))['watchdog.launch.py']
    assert (stands['stands_topic'], stands['stands_max_age']) == ('/safety/stands', '0.3')


def test_bad_values_stop_the_launch():
    with pytest.raises(RuntimeError, match='no such machine file'):
        started(CAR, machine='nowhere')
    with pytest.raises(InvalidConditionExpressionError):
        started(CAR, machine='all', gps='maybe')
    with pytest.raises(RuntimeError, match='pick one of'):
        started(SENSORS, gps_driver='garmin')


def test_one_stop_sign_watcher_next_to_the_mux():
    for machine in MACHINES:
        parts = CAR.load_machine(machine)['parts']
        watcher = ('aav_stop_sign', 'stop_sign_watcher') in nodes(started(CAR, machine=machine))
        assert watcher == bool(parts.get('mux')), machine


def test_the_geofence_runs_wherever_the_mux_does():
    # The mux's geofence lock is fail-safe too: silence holds every program.
    for machine in MACHINES:
        parts = CAR.load_machine(machine)['parts']
        sent = included(started(CAR, machine=machine))
        assert ('geofence.launch.py' in sent) == bool(parts.get('mux')), machine
        if parts.get('mux'):
            assert sent['mux.launch.py'].get('geofence_lock', 'true') == 'true', machine
            # The car's default fence: a 30 m circle round the marked start spot, and
            # today's backend (the 2025-26 ESP32, which coasts: geofence.py coasts).
            assert sent['geofence.launch.py'] == {
                'backend': 'uart', 'radius': '30.0', 'centre_x': '0.0', 'centre_y': '0.0',
                'site': '', 'max_speed': '0.3', 'gps': 'true', 'stands': 'false',
                'off': 'false', 'roll_limit': '1.0', 'fix_topic': '/localization/gps/odom',
                'geofence_impl': 'rust'}, machine
    lot = included(started(CAR, machine='all', geofence_site='bench_road', start_x='5',
                           actuators='can', stands='true'))['geofence.launch.py']
    assert (lot['site'], lot['centre_x'], lot['backend'], lot['stands']) == (
        'bench_road', '5', 'spine', 'true')
    # Indoors on the ground (26 Dec): no fence, never by claiming the wheels are up.
    hall = included(started(CAR, machine='all', gps='false', geofence='false'))
    assert (hall['geofence.launch.py']['off'], hall['geofence.launch.py']['stands']) == (
        'true', 'false')
    assert hall['navigation.launch.py']['program_zone'] == 'true'     # the guard stays


def test_the_mux_wants_the_guards_heartbeat_exactly_where_the_guard_runs():
    # 27 Dec: the guard's lock is fail-safe, so the two must agree: a guard with no
    # heartbeat asked for could die unseen; a heartbeat nobody sends holds every program.
    for args in ({}, {'stands': 'true'}, {'target': 'stands'}, {'radar': 'false'}):
        for machine in MACHINES:
            sent = included(started(CAR, machine=machine, **args))
            if 'mux.launch.py' not in sent:
                continue
            guard = sent.get('navigation.launch.py', {}).get('program_zone', 'false')
            assert sent['mux.launch.py']['programs_lock'] == guard, (machine, args)
    assert included(started(CAR, machine='orin'))['mux.launch.py']['programs_lock'] == 'true'


def test_navigation_on_the_ground_needs_a_sensor_that_looks_ahead():
    # The audit of 23 Dec, 1.10: lidar:=false started navigation that saw nothing.
    with pytest.raises(ValueError, match='no forward sensor'):
        started(CAR, machine='all', lidar='false')
    started(CAR, machine='all', lidar='false', stands='true')


def test_the_safety_nodes_are_rust():
    # Ben, 16 Nov: "lets remove python were possible". The geofence, stop_hold and the
    # goal leash in Rust (aav_safety); the Python nodes went on 20 Nov.
    sent = started(CAR, machine='all')
    assert included(sent)['geofence.launch.py']['geofence_impl'] == 'rust'
    assert ('aav_safety', 'goal_leash') in nodes(sent)
    if 'navigation.launch.py' in included(sent):
        assert included(sent)['navigation.launch.py']['stop_hold_impl'] == 'rust'
    for name in ('geofence_impl', 'stop_hold_impl', 'goal_leash_impl'):
        with pytest.raises(ValueError, match=name):
            started(CAR, machine='all', **{name: 'python'})


def test_the_sensor_watchdog_runs_wherever_the_mux_does():
    # The mux's sensors lock needs the watchdog's heartbeat (fail-safe: silence holds the car),
    # so the two always start together, whichever machine navigation is on.
    for machine in MACHINES:
        parts = CAR.load_machine(machine)['parts']
        sent = included(started(CAR, machine=machine))
        assert ('watchdog.launch.py' in sent) == bool(parts.get('mux')), machine
        if parts.get('mux'):
            assert sent['mux.launch.py'].get('sensor_lock', 'true') == 'true', machine


def test_the_rust_nodes_are_the_cars_and_only_the_esp32s_python_is_a_switch_away():
    # Ben, 16 Nov: ego, behaviour, the watchdog and localization_health in Rust on the car
    # too. Their Python twins went on 20 and 22 Nov: each *_impl:=python is refused. The
    # ESP32's bridge and rc_driver still fall back (docs/car-day.md).
    switches = {'ego.launch.py': 'ego_impl', 'navigation.launch.py': 'behaviour_impl',
                'watchdog.launch.py': 'watchdog_impl',
                'localization.launch.py': 'localization_health_impl',
                # Ben, 17 Nov: both muxes too, the ESP32's heartbeat ("Rust tomorrow").
                'io_mux.launch.py': 'io_mux_impl'}
    # And the ESP32's UART bridge and rc_driver, wherever legacy_uart runs.
    legacy = {'legacy_impl', 'rc_impl'}
    sent = included(started(CAR, machine='all'))
    for name, switch in switches.items():
        assert sent[name][switch] == 'rust', name
    for gone in ('ego_impl', 'behaviour_impl', 'watchdog_impl', 'localization_health_impl',
                 'io_mux_impl'):
        with pytest.raises(ValueError, match=gone):
            started(CAR, machine='all', **{gone: 'python'})
    for impl in legacy:
        assert included(started(CAR, machine='motor_pi'))['legacy.launch.py'][impl] == 'rust'
        # The Python fall-backs went on 15 Dec (git tag save/python-fallbacks-2026-12-15).
        with pytest.raises(ValueError, match=impl):
            started(CAR, machine='motor_pi', **{impl: 'python'})
    with pytest.raises(ValueError, match='legacy_impl'):
        started(CAR, machine='motor_pi', legacy_impl='c')
    with pytest.raises(ValueError, match='watchdog_impl'):
        started(CAR, machine='all', watchdog_impl='c')


def test_joy_alive_is_rust_by_default_and_python_one_switch_away():
    # Ben, 17 Nov: the Motor Pi alone's joystick path in Rust too (joy_alive_impl).
    for machine in ('motor_pi_alone', 'all'):
        assert included(started(CAR, machine=machine))['teleop.launch.py'][
            'joy_alive_impl'] == 'rust', machine
    with pytest.raises(ValueError, match='joy_alive_impl'):
        started(CAR, machine='motor_pi_alone', joy_alive_impl='python')


def test_peoples_car_commands_are_off_unless_asked():
    # Ben, 1 Dec: "ackermann all the way down". The joystick's driver stays stock and the
    # RC sends no car command unless asked; car_command:=true reaches rc_driver too.
    sent = included(started(CAR, machine='motor_pi_alone'))
    assert sent['teleop.launch.py']['joy_teleop'] == 'stock'
    assert sent['legacy.launch.py']['car_command'] == 'false'
    sent = included(started(CAR, machine='motor_pi_alone', joy_teleop='ackermann',
                            car_command='true'))
    assert sent['teleop.launch.py']['joy_teleop'] == 'ackermann'
    assert sent['legacy.launch.py']['car_command'] == 'true'
    with pytest.raises(ValueError, match='joy_teleop'):
        started(CAR, machine='motor_pi_alone', joy_teleop='angle')


def test_stop_sign_watcher_is_rust_and_the_python_is_refused():
    # Ben, 17 Nov: the Motor Pi alone's stop_signs part in Rust too (stop_sign_impl).
    def watcher(**args):
        actions = started(CAR, machine='motor_pi_alone', **args)
        found = [package for package, exe in nodes(actions) if exe == 'stop_sign_watcher']
        assert len(found) == 1, args
        return found[0]

    assert watcher() == 'aav_stop_sign'
    assert watcher(stop_sign_impl='Rust') == 'aav_stop_sign'
    with pytest.raises(ValueError, match='stop_sign_impl:=python'):   # removed 22 Nov
        started(CAR, machine='motor_pi_alone', stop_sign_impl='python')
    with pytest.raises(ValueError, match='stop_sign_impl'):
        started(CAR, machine='motor_pi_alone', stop_sign_impl='c')


def test_the_laptop_can_take_the_orins_place():
    # Ben, 20 Nov: the joystick and the hardware screen on a laptop, the heartbeat made
    # there; the Motor Pi runs only its bridge (car motor_pi).
    sent = included(started(CAR, machine='laptop_orin'))
    assert sent['io_mux.launch.py']['target'] == 'car'      # the output mux: the heartbeat
    assert 'teleop.launch.py' in sent                       # the joystick, plugged in here
    assert 'scripted.launch.py' in sent                     # drive 3 m and stop
    assert 'drive_to_point.launch.py' in sent               # drive to a point and stop
    # By the wheels alone: on the real car only when somebody asks for it.
    assert sent['drive_to_point.launch.py']['drive_by_wheels'] == 'false'
    asked = included(started(CAR, machine='laptop_orin', drive_by_wheels='true'))
    assert asked['drive_to_point.launch.py']['drive_by_wheels'] == 'true'
    found = {exe for _, exe in nodes(started(CAR, machine='laptop_orin'))}
    assert 'legacy_uart_bridge' not in found                # the Pi's, never two
    pi = CAR.load_machine('motor_pi')['parts']
    assert pi.get('legacy_uart') and not pi.get('mux') and not pi.get('ego')


def test_the_orin_can_watch_while_the_laptop_drives():
    # Ben, 20 Nov: record everything while the laptop drives (laptop_orin): the Orin reads
    # its sensors and works out where the car is, and decides nothing.
    parts = CAR.load_machine('orin_sensors')['parts']
    for part in ('mux', 'ego', 'navigation', 'scripted', 'drive_to_point', 'teleop',
                 'legacy_uart', 'spine', 'stop_signs'):
        assert not parts.get(part), part
    sent = included(started(CAR, machine='orin_sensors'))
    assert 'io_mux.launch.py' not in sent


def test_the_output_mux_runs_next_to_ego_for_the_real_car():
    # The real backends read only /control/car/actuator_cmd: the output mux, target car,
    # must run wherever ego does, and nowhere else (two would both judge the same ego).
    for machine in MACHINES:
        parts = CAR.load_machine(machine)['parts']
        sent = included(started(CAR, machine=machine))
        assert ('io_mux.launch.py' in sent) == bool(parts.get('ego')), machine
        if parts.get('ego'):
            assert sent['io_mux.launch.py'] == {
                'target': 'car', 'source': 'real', 'io_mux_impl': 'rust',
                'latch_file': '~/.local/state/aav/output-mux-latch'}, machine


def test_lane_keeping_is_off_until_a_machine_file_turns_it_on(monkeypatch):
    # The lane part is the lane finder alone (the follower went on 19 Nov, TODO 264).
    for machine in MACHINES:
        assert not CAR.load_machine(machine)['parts'].get('lane'), machine
        assert 'lane_finder.launch.py' not in included(started(CAR, machine=machine))
    monkeypatch.setattr(CAR, 'load_machine', lambda machine: {'parts': {'lane': True}})
    sent = included(started(CAR, machine='orin'))
    # The Rust lane_finder by default (Ben, 18 Nov); the Python went on 22 Nov: refused.
    assert sent['lane_finder.launch.py'] == {'debug_image': 'false',
                                             'lane_finder_impl': 'rust'}
    learned = included(started(CAR, machine='orin', lane_finder_impl='learned'))
    assert learned['lane_finder.launch.py']['lane_finder_impl'] == 'learned'
    with pytest.raises(ValueError, match='lane_finder_impl:=python'):
        started(CAR, machine='orin', lane_finder_impl='python')
    with pytest.raises(ValueError, match='lane_finder_impl'):
        started(CAR, machine='orin', lane_finder_impl='c')
    assert 'lane_follower.launch.py' not in sent


def test_the_detector_is_named_after_its_machine(monkeypatch, tmp_path):
    ready(monkeypatch, tmp_path)
    context = context_for(CAR, machine='orin')
    actions, _ = CAR.detector(context, 'orin', {'confidence': 0.6}, 'rust')
    sent = included(actions)['detector.launch.py']
    assert sent['node_name'] == 'object_detector_orin'
    assert sent['labels'] == 'stop sign'
    assert sent['picture'] == ''
    assert sent['confidence'] == '0.6'
    # The rest are passed too, at the detector's own defaults: none can leak in.
    assert sent['image'] == '/sensors/camera/front_left/image_raw'
    assert sent['device'] == 'auto'
    # The Orin's own file: TensorRT or nothing, never the CPU with one log line (the audit
    # of 23 Dec, 2.6).
    assert CAR.load_machine('orin')['detector']['device'] == 'tensorrt'


def camera_said(actions):
    """Return the camera status each machine says (its ros2 topic pub's message), by node."""
    said = {}
    for a in actions:
        if isinstance(a, ExecuteProcess) and not isinstance(a, Node):
            cmd = [''.join(part.perform(LaunchContext()) for part in arg) for arg in a.cmd]
            if CAR.CAMERA_STATUS in cmd:
                said[cmd[cmd.index('-n') + 1]] = yaml.safe_load(cmd[-1])
    return said


def test_a_missing_camera_model_is_said_loudly_and_the_car_still_starts(monkeypatch, tmp_path):
    # The camera stays optional: no model here, the detector doesn't start, the rest does;
    # and NO CAMERA is said, latched, for the HUD and the web page (level 2, ERROR).
    ready(monkeypatch, tmp_path)
    (tmp_path / 'models' / 'rf-detr-nano.onnx').unlink()
    monkeypatch.setattr(CAR, 'found', lambda program: True)   # the decoder is here
    actions = started(CAR, machine='orin')
    said = camera_said(actions)['camera_status_orin']
    assert said['level'] == bytes([2])
    assert said['message'].startswith('NO CAMERA - the detector did not start')
    assert 'rf-detr-nano.onnx' in said['message'] and said['hardware_id'] == 'orin'
    sent = included(actions)
    assert 'watchdog.launch.py' in sent and 'detector.launch.py' not in sent
    # The streams still run, with their own (empty) detections for the watchdog.
    assert sent['camera_stream.launch.py']['publish_detections'] == 'true'


def test_the_camera_words():
    # A machine with no camera part says nothing.
    assert CAR.camera_words([], None, False, False, '') is None
    assert CAR.camera_words(['front_left'], None, True, True, '') == (
        False, 'front_left: looking for stop signs')
    assert CAR.camera_words([], 'no gst', True, True, '')[0]
    assert CAR.camera_words(['front_left'], None, True, False, 'no model') == (
        True, 'the detector did not start: no model')
    assert CAR.camera_words([], None, True, True, '') == (
        False, 'the detector: looking for stop signs')
    # The streams on purpose without a detector: no stop signs seen either.
    assert CAR.camera_words(['front_left'], None, False, False, '')[0]


def test_the_camera_status_message_reads_back_as_ros_sets_it():
    # DiagnosticStatus.level is a byte: ros2 topic pub needs it as YAML's !!binary.
    from diagnostic_msgs.msg import DiagnosticStatus
    from rosidl_runtime_py.set_message import set_message_fields
    action = CAR.camera_status('all', True, "it's: missing")
    cmd = [''.join(part.perform(LaunchContext()) for part in arg) for arg in action.cmd]
    message = DiagnosticStatus()
    set_message_fields(message, yaml.safe_load(cmd[-1]))
    assert message.level == DiagnosticStatus.ERROR
    assert message.message == "NO CAMERA - it's: missing"
    assert (message.name, message.hardware_id) == ('camera', 'all')
    assert cmd[cmd.index('--qos-durability') + 1] == 'transient_local'


@pytest.mark.parametrize('machine', MACHINES)
def test_each_machine_files_detector_settings_are_known(machine, monkeypatch, tmp_path):
    ready(monkeypatch, tmp_path)
    settings = CAR.load_machine(machine).get('detector') or {}
    CAR.detector(context_for(CAR, machine=machine), machine, settings, 'rust')
    with pytest.raises(RuntimeError, match='takes no'):
        CAR.detector(context_for(CAR, machine=machine), machine, {'modle': 'x.onnx'}, 'rust')


def test_the_spine_bridge_is_the_rust_one_unless_asked():
    # aav_spine (Rust) took over from aav_spine_py's Python node; bridge:=python went 15 Dec.
    spine = load('aav_spine_py', 'spine.launch.py')
    assert nodes(spine.bridge(context_for(spine))) == {('aav_spine', 'spine_bridge')}
    with pytest.raises(ValueError, match='bridge:=python'):
        spine.bridge(context_for(spine, bridge='python'))
    bench = load('aav_bringup', 'bench.launch.py')
    assert ('aav_spine', 'spine_bridge') in nodes(started(bench))


@pytest.fixture
def socketcan(monkeypatch):
    """ros2_socketcan as if installed (it's Linux only), so the spine part starts."""
    real = CAR.installed
    monkeypatch.setattr(CAR, 'installed', lambda p: p == 'ros2_socketcan' or real(p))


def test_the_car_passes_its_bridge_choice_to_the_spine(monkeypatch, socketcan):
    monkeypatch.setattr(CAR, 'load_machine', lambda machine: {'parts': {'spine': True}})
    assert included(started(CAR, machine='orin'))['spine.launch.py']['bridge'] == 'rust'
    with pytest.raises(ValueError, match='bridge:=python'):
        started(CAR, machine='orin', bridge='python')
    with pytest.raises(ValueError, match='bridge:=cpp'):
        started(CAR, machine='orin', bridge='cpp')


# The car's wiring, as Ben described it on 23 Oct (the hardware lead confirms): the
# actuators on the ESP32, driven through the Motor Pi's UART; the CAN bus straight to the
# Orin, with the wheel sensors on it (docs/can-plan.md).

# legacy.launch.py's languages, by default: Rust since 17 Nov (Ben, "Rust tomorrow"); the
# port and frame empty, so legacy.yaml's; no car command.
RUST_LEGACY = {'require_ready': 'true', 'legacy_impl': 'rust', 'rc_impl': 'rust',
               'adaptive_brake': 'false', 'port': '', 'frame_version': '4',
               'full_throttle_speed': '',
               'car_command': 'false'}


def test_the_car_as_wired_today(socketcan):
    # The Orin reads its CAN bus for the wheels only...
    orin = included(started(CAR, machine='orin'))
    assert orin['spine.launch.py']['role'] == 'sensors'
    assert 'legacy.launch.py' not in orin
    # ...and the Motor Pi drives the ESP32, with no UDP encoder beside the CAN wheels.
    motor_pi = included(started(CAR, machine='motor_pi'))
    assert motor_pi['legacy.launch.py'] == {'uart': 'true', 'encoder': 'false', **RUST_LEGACY}
    assert 'spine.launch.py' not in motor_pi
    # One computer with everything: the same two.
    everything = included(started(CAR, machine='all'))
    assert everything['spine.launch.py']['role'] == 'sensors'
    assert everything['legacy.launch.py'] == {'uart': 'true', 'encoder': 'false', **RUST_LEGACY}


def test_a_motor_pi_gives_its_own_port_and_frame():
    # The car's Motor Pi since 30 Nov: UART5 (its GPIO14/15 are burnt), the Rust firmware.
    # Its car.env says so; legacy.yaml, shared with the simulator, stays as it is.
    sent = included(started(CAR, machine='motor_pi_alone', legacy_port='/dev/ttyAMA1',
                            frame_version='2', full_throttle_speed='0.9'))['legacy.launch.py']
    assert (sent['port'], sent['frame_version'], sent['full_throttle_speed']) == (
        '/dev/ttyAMA1', '2', '0.9')
    # Not given: empty, so the bridge keeps legacy.yaml's.
    sent = included(started(CAR, machine='motor_pi_alone'))['legacy.launch.py']
    assert (sent['port'], sent['frame_version'], sent['full_throttle_speed']) == ('', '4', '')


def test_actuators_can_makes_the_can_spine_the_one_backend(socketcan):
    assert included(started(CAR, machine='orin', actuators='can'))['spine.launch.py'][
        'role'] == 'spine'
    assert 'legacy.launch.py' not in included(started(CAR, machine='motor_pi',
                                                      actuators='can'))
    everything = included(started(CAR, machine='all', actuators='can'))
    assert everything['spine.launch.py']['role'] == 'spine'
    assert 'legacy.launch.py' not in everything
    with pytest.raises(ValueError, match='actuators:=pwm'):
        started(CAR, machine='orin', actuators='pwm')


def test_the_udp_encoder_never_runs_beside_the_can_wheels(monkeypatch, socketcan):
    # Both would publish /vehicle/odom: the sensor mux would doubt, and the output mux stop.
    monkeypatch.setattr(CAR, 'load_machine', lambda machine: {'parts': {
        'spine': True, 'legacy_uart': True, 'legacy_encoder': True}})
    assert included(started(CAR, machine='orin'))['legacy.launch.py'] == {
        'uart': 'true', 'encoder': 'false', **RUST_LEGACY}
    monkeypatch.setattr(CAR, 'load_machine', lambda machine: {'parts': {
        'legacy_uart': True, 'legacy_encoder': True}})
    assert included(started(CAR, machine='orin'))['legacy.launch.py']['encoder'] == 'true'


def test_no_socketcan_skips_the_can_bus(monkeypatch):
    # Everything else as it really is: a package that isn't here can't be included.
    real = CAR.installed
    monkeypatch.setattr(CAR, 'installed', lambda p: p != 'ros2_socketcan' and real(p))
    sent = included(started(CAR, machine='orin'))
    assert 'spine.launch.py' not in sent


def test_the_sensors_role_starts_no_can_sender():
    spine = load('aav_spine_py', 'spine.launch.py')

    def socketcan_parts(**args):
        # The path as written: ros2_socketcan is Linux only, so it may not resolve here.
        return {part for a in spine.bus(context_for(spine, **args))
                for part in ('receiver', 'sender')
                if f'socket_can_{part}.launch.py' in str(a.launch_description_source.location)}

    assert socketcan_parts(role='sensors') == {'receiver'}
    assert socketcan_parts() == {'receiver', 'sender'}
    for role in ('sensors', 'spine'):
        context = context_for(spine, role=role)
        [node] = spine.bridge(context)
        given = [p for p in evaluate_parameters(context, node._Node__parameters)
                 if isinstance(p, dict)]
        assert any(p.get('role') == role for p in given), role
    with pytest.raises(ValueError, match='role:=drive'):
        spine.bus(context_for(spine, role='drive'))


# The camera streams (aav_camera_stream, docs/camera-pipeline.md): the camera Pi's H.264
# streams to the Orin, one node per front camera; the detector reads their pictures.

@pytest.fixture
def orin_kit(monkeypatch, tmp_path):
    """Make this computer the Orin: JetPack's GStreamer, ONNX Runtime, the model there."""
    ready(monkeypatch, tmp_path)
    monkeypatch.setattr(CAR, 'found', lambda program: program)
    return tmp_path


def with_parts(monkeypatch, machine='orin', **parts):
    """Return the machine file, with some parts switched on or off."""
    config = CAR.load_machine(machine)
    config = {**config, 'parts': {**config['parts'], **parts}}
    monkeypatch.setattr(CAR, 'load_machine', lambda name: config)
    return config


def test_the_orin_streams_both_front_cameras_and_the_detector_reads_them(orin_kit):
    sent = included(started(CAR, machine='orin'))
    stream = sent['camera_stream.launch.py']
    assert stream['host'] == '192.168.1.108'                     # CAM1-PI
    assert stream['cameras'] == 'front_left,front_right'
    assert stream['decoder'] == 'gst-nvidia'
    assert stream['camera_stream_impl'] == 'rust'
    assert 'detector' not in stream and 'model' not in stream   # the streams run no model
    assert (stream['source'], stream['time_code'], stream['use_sim_time']) == (
        'real', 'false', 'false')
    # The pictures go to the detector; its boxes are the only detections.
    assert (stream['publish_image'], stream['publish_detections']) == ('true', 'false')
    detector = sent['detector.launch.py']
    assert detector['image'] == '/sensors/camera/front_left/image_raw'
    assert detector['extra_images'] == '/sensors/camera/front_right/image_raw'
    assert detector['model'] == str(orin_kit / 'models' / 'rf-detr-nano.onnx')
    assert (detector['detector_impl'], detector['node_name']) == ('rust', 'object_detector_orin')
    assert detector['labels'] == 'stop sign'
    # The watchdog, next to the mux here, watches both through the detector's boxes.
    inputs = sent['watchdog.launch.py']['inputs'].split(',')
    assert inputs[-2:] == ['front_left_stream', 'front_right_stream']
    # The stop-sign watcher reads the same /perception/detections.
    assert ('aav_stop_sign', 'stop_sign_watcher') in nodes(started(CAR, machine='orin'))


def test_without_the_detector_the_streams_send_their_own_detections(orin_kit, monkeypatch):
    # No ONNX Runtime yet (the car kit's Jetson build): the streams run alone, and their
    # empty detections keep the watchdog's camera rules fed.
    monkeypatch.setattr(CAR, 'onnxruntime', lambda: ('', 'no ONNX Runtime library'))
    sent = included(started(CAR, machine='orin'))
    assert 'detector.launch.py' not in sent
    stream = sent['camera_stream.launch.py']
    assert (stream['publish_image'], stream['publish_detections']) == ('false', 'true')
    assert 'front_left_stream' in sent['watchdog.launch.py']['inputs']
    # The same with the detector switched off in the machine file.
    with_parts(monkeypatch, detector=False)
    stream = included(started(CAR, machine='orin'))['camera_stream.launch.py']
    assert (stream['publish_image'], stream['publish_detections']) == ('false', 'true')


def test_no_decoder_program_skips_the_streams(orin_kit, monkeypatch):
    asked = []
    monkeypatch.setattr(CAR, 'found', lambda program: asked.append(program))
    actions = started(CAR, machine='orin')
    assert 'camera_stream.launch.py' not in included(actions)
    assert asked == ['/usr/bin/gst-launch-1.0']                 # JetPack's own
    said = camera_said(actions)['camera_status_orin']
    assert said['message'].startswith('NO CAMERA - the camera streams did not start')


def test_the_camera_stream_is_rust_only(orin_kit):
    sent = included(started(CAR, machine='orin'))
    assert sent['camera_stream.launch.py']['camera_stream_impl'] == 'rust'
    for impl in ('python', 'c'):
        with pytest.raises(ValueError, match='camera_stream_impl'):
            started(CAR, machine='orin', camera_stream_impl=impl)


def test_the_stream_settings_are_checked(orin_kit, monkeypatch):
    config = with_parts(monkeypatch)
    streams = dict(config['camera_stream'])
    for bad, match in (({'hots': 'pi'}, 'takes no'),
                       ({'source': 'sim'}, 'takes no'),           # the car's own: real
                       ({'publish_detections': True}, 'takes no'),  # the car decides
                       ({'decoder': 'nvdec'}, 'decoder:=nvdec'),
                       ({'decoder': 'opencv'}, 'opencv'),
                       ({'model': 'models/rf-detr-nano.onnx'}, 'run no model'),
                       ({'detector': 'rfdetr'}, 'run no model'),
                       ({'cameras': ' , '}, 'no cameras')):
        config['camera_stream'] = {**streams, **bad}
        with pytest.raises(RuntimeError, match=match):
            started(CAR, machine='orin')
    config['camera_stream'] = {k: v for k, v in streams.items() if k != 'host'}
    with pytest.raises(RuntimeError, match="camera Pi's address"):
        started(CAR, machine='orin')


def test_the_detector_reads_the_streams_unless_told(orin_kit, monkeypatch):
    config = with_parts(monkeypatch)
    # A camera that isn't streamed: the streams keep their own detections, no pictures.
    config['detector'] = {'image': '/sensors/camera/rear/image_raw'}
    sent = included(started(CAR, machine='orin'))
    assert sent['detector.launch.py']['image'] == '/sensors/camera/rear/image_raw'
    assert (sent['camera_stream.launch.py']['publish_image'],
            sent['camera_stream.launch.py']['publish_detections']) == ('false', 'true')
    # One streamed camera read: the pictures go out, and the streams' detections stay on
    # (the other camera's watchdog rule needs them).
    config['detector'] = {'extra_images': '/sensors/camera/rear/image_raw'}
    sent = included(started(CAR, machine='orin'))
    assert sent['detector.launch.py']['image'] == '/sensors/camera/front_left/image_raw'
    assert (sent['camera_stream.launch.py']['publish_image'],
            sent['camera_stream.launch.py']['publish_detections']) == ('true', 'true')
    # Without the streams the detector reads front_left, its own default.
    with_parts(monkeypatch, camera_stream=False)['detector'] = {}
    sent = included(started(CAR, machine='orin'))
    assert sent['detector.launch.py']['image'] == '/sensors/camera/front_left/image_raw'
    assert sent['detector.launch.py']['extra_images'] == ''


def test_usb_cam_and_the_stream_never_both_give_front_left(orin_kit, monkeypatch):
    with_parts(monkeypatch, camera=True)
    with pytest.raises(RuntimeError, match='pick one'):
        started(CAR, machine='orin')


def test_camera_obstacles_gets_the_streams_lenses_and_road_users(orin_kit, monkeypatch):
    with_parts(monkeypatch, camera_obstacles=True)
    actions = started(CAR, machine='orin')
    labels = included(actions)['detector.launch.py']['labels'].split(',')
    assert labels[0] == 'stop sign' and 'person' in labels and 'car' in labels
    [node] = [a for a in actions
              if isinstance(a, Node) and a.node_executable == 'camera_obstacles']
    given = [p for p in evaluate_parameters(context_for(CAR), node._Node__parameters)
             if isinstance(p, dict)]
    topics = [p['camera_info_topics'] for p in given if 'camera_info_topics' in p][-1]
    assert '/sensors/camera/front_left/camera_info' in topics
    assert '/sensors/camera/front_right/camera_info' in topics
    assert '/sensors/camera/rear/camera_info' in topics            # kept from its file


def test_the_lane_finder_gets_the_front_left_picture_from_the_stream(orin_kit, monkeypatch):
    with_parts(monkeypatch, lane=True, detector=False)
    assert included(started(CAR, machine='orin'))['camera_stream.launch.py'][
        'publish_image'] == 'true'


def test_the_watchdog_has_a_rule_for_every_streamed_camera():
    # car.launch.py asks for <camera>_stream: each must exist, for that camera's frame.
    share = get_package_share_directory
    with open(os.path.join(share('aav_camera_stream'), 'config', 'cameras.yaml')) as f:
        cameras = yaml.safe_load(f)['cameras']
    with open(os.path.join(share('aav_safety'), 'config', 'sensor_watchdog.yaml')) as f:
        rules = yaml.safe_load(f)['sensor_watchdog']['ros__parameters']
    for camera, settings in cameras.items():
        rule = rules[f'{camera}_stream']
        assert (rule['topic'], rule['kind']) == ('/perception/detections', 'detections')
        assert rule['frame_id'] == settings['frame_id'], camera
        assert rule['stop'] is True, camera


def test_the_car_day_stack_is_the_defaults():
    # docs/tests.md, "The stack for every test on the ground": the best of the Gazebo
    # trials. Change a default here and the plan changes with it.
    nav = included(started(CAR, machine='orin'))['navigation.launch.py']
    assert nav['planner'] == 'own'               # ours since Nav2 went (17 Nov)
    assert nav['reversing'] == 'true'
    assert nav['voxels'] == 'false'
    assert nav.get('tracker', vehicle.DEFAULT_TRACKER) == 'mpc'   # the MPC, the only one
    assert (nav['navigator'], nav['costmap'], nav['smoother']) == ('own', 'own', 'own')
    assert nav.get('amcl', 'false') == 'false'
    loc = included(started(CAR, machine='orin'))['localization.launch.py']
    assert loc.get('ndt_ekf', 'false') == 'false'
    # NDT leading (TODO 210) is the sim's challenger: the car refuses it without NDT and
    # the lot's map (TODO 261), and NDT is off.
    assert loc['pose_source'] == 'gps'
    assert 'ndt.launch.py' not in included(started(CAR, machine='orin'))
    with pytest.raises(ValueError, match='pose_source'):
        started(CAR, machine='orin', pose_source='ndt')


@pytest.fixture
def lot_map(tmp_path):
    path = tmp_path / 'lot.pcd'
    path.write_text('')
    return str(path)


def test_ndt_runs_on_the_orin_only_when_asked_with_its_map(lot_map):
    # TODO 261: as sim.launch.py runs it, from the start pose; the machine file's ndt part.
    sent = included(started(CAR, machine='orin', ndt='true', ndt_map=lot_map, start_x='4',
                            start_y='-2', start_yaw='0.5'))
    assert sent['ndt.launch.py'] == {
        'use_sim_time': 'false', 'ndt_map': lot_map, 'ndt_chunks': '', 'ndt_cubes': 'pcd',
        'ndt_x': '4',
        'ndt_y': '-2', 'ndt_yaw': '0.5', 'ndt_from_global': 'false', 'ndt_min_score': '',
        'ndt_min_height': '', 'ndt_site': 'car'}
    # Into the global EKF (ndt_ekf:=auto, with its map, 3 Dec); the GPS still leads the
    # watchdog and the geofence.
    assert sent['localization.launch.py']['pose_source'] == 'gps'
    assert sent['localization.launch.py']['ndt_ekf'] == 'true'
    # NDT and the GPS both feed it: apart, they stop the car (the audit's A19).
    assert {'gps', 'pose_check'} <= set(sent['watchdog.launch.py']['inputs'].split(','))
    no_gps = included(started(CAR, machine='orin', ndt='true', ndt_map=lot_map, gps='false',
                              stands='true'))
    assert 'pose_check' not in no_gps['watchdog.launch.py']['inputs']
    assert sent['geofence.launch.py']['fix_topic'] == '/localization/gps/odom'
    for machine in MACHINES:
        parts = CAR.load_machine(machine)['parts']
        found = 'ndt.launch.py' in included(started(CAR, machine=machine, ndt='true',
                                                    ndt_map=lot_map))
        assert found == bool(parts.get('ndt')), machine
    assert CAR.load_machine('orin')['parts']['ndt']
    # The voxel map's baked levels, a switch on the car (the simulator's default).
    voxels = included(started(CAR, machine='orin', ndt='true', ndt_map=lot_map,
                              ndt_cubes='voxels'))
    assert voxels['ndt.launch.py']['ndt_cubes'] == 'voxels'


def campus_tiles(root, approved=True):
    """Make a small campus on the car: the link to chunks-1 (approved or not), NDT chunks."""
    from aav_description import tiles_link
    for name in ('chunks-0', 'chunks-1'):
        (root / name / 'ndt').mkdir(parents=True)
        (root / name / 'chunks.yaml').write_text('version: 3\norigin: [0, 0]\nsize: 64\n')
    tiles_link.write_approval(root / 'chunks-0', 'Ben')
    if approved:
        tiles_link.write_approval(root / 'chunks-1', 'Ben')
    os.symlink('chunks-1', root / 'chunks')
    return root / 'chunks'


def test_ndt_chunks_default_to_the_campus_tiles_resolved_once(monkeypatch, tmp_path, lot_map):
    # The map joiner's G1 and step 6: one tiles folder on the car, the link resolved once.
    link = campus_tiles(tmp_path / 'campus')
    monkeypatch.setattr(vehicle, 'CAR_TILES', str(link))
    sent = included(started(CAR, machine='orin', ndt='true'))
    real = str((tmp_path / 'campus' / 'chunks-1' / 'ndt').resolve())
    assert sent['ndt.launch.py']['ndt_chunks'] == real
    assert sent['ndt.launch.py']['ndt_map'] == ''
    # A map given by hand is its whole map, as before.
    assert included(started(CAR, machine='orin', ndt='true', ndt_map=lot_map))[
        'ndt.launch.py']['ndt_chunks'] == ''
    # NDT never turns on by itself for the tiles (ndt_ekf:=auto waits for ndt_map:=).
    assert 'ndt.launch.py' not in included(started(CAR, machine='orin'))


def test_an_unapproved_folder_behind_the_link_is_refused(monkeypatch, tmp_path):
    link = campus_tiles(tmp_path / 'campus', approved=False)
    monkeypatch.setattr(vehicle, 'CAR_TILES', str(link))
    with pytest.raises(ValueError, match='not approved'):
        started(CAR, machine='orin', ndt='true')


def test_ndt_ekf_is_on_with_a_map_and_never_needs_one(lot_map):
    # ndt_ekf:=auto (3 Dec): no map given, the GPS and the EKF alone, as before.
    sent = included(started(CAR, machine='orin'))
    assert sent['localization.launch.py']['ndt_ekf'] == 'false'
    assert 'ndt.launch.py' not in sent
    # A map given and there: NDT runs, and the global EKF takes its pose.
    sent = included(started(CAR, machine='orin', ndt_map=lot_map))
    assert sent['localization.launch.py']['ndt_ekf'] == 'true'
    assert 'ndt.launch.py' in sent
    # Given but missing, or no lidar: off, not refused.
    missing = included(started(CAR, machine='orin', ndt_map=lot_map + '.gone'))
    assert missing['localization.launch.py']['ndt_ekf'] == 'false'
    assert 'ndt.launch.py' not in missing
    blind = included(started(CAR, machine='orin', ndt_map=lot_map, lidar='false',
                             stands='true'))
    assert blind['localization.launch.py']['ndt_ekf'] == 'false'
    # By hand: false keeps NDT scored only; true without a map is refused.
    sent = included(started(CAR, machine='orin', ndt='true', ndt_map=lot_map,
                            ndt_ekf='false'))
    assert sent['localization.launch.py']['ndt_ekf'] == 'false' and 'ndt.launch.py' in sent
    with pytest.raises(ValueError, match='ndt_map'):
        started(CAR, machine='orin', ndt_ekf='true')


def test_ndt_needs_its_map_and_the_lidar(lot_map):
    with pytest.raises(ValueError, match='ndt_map'):
        started(CAR, machine='orin', ndt='true')
    with pytest.raises(ValueError, match='lidar'):
        started(CAR, machine='orin', ndt='true', ndt_map=lot_map, lidar='false')


def test_ndt_leads_only_with_ndt_and_its_map(lot_map):
    # TODO 210 on the car: refused without ndt:=true and ndt_map, with a clear message.
    for args in ({}, {'ndt': 'true'}, {'ndt_map': lot_map, 'ndt_ekf': 'false'}):
        with pytest.raises(ValueError, match='ndt:=true and ndt_map'):
            started(CAR, machine='orin', pose_source='ndt', **args)
    with pytest.raises(ValueError, match='use gps or ndt'):
        started(CAR, machine='orin', pose_source='amcl')
    # With both: wired as sim.launch.py wires it.
    sent = included(started(CAR, machine='orin', pose_source='ndt', ndt='true',
                            ndt_map=lot_map))
    assert sent['localization.launch.py']['pose_source'] == 'ndt'
    assert sent['geofence.launch.py']['fix_topic'] == '/localization/pose_check/fix'
    inputs = sent['watchdog.launch.py']['inputs'].split(',')
    assert 'gps' not in inputs and {'gps_check', 'pose_check'} <= set(inputs)
    assert 'ndt.launch.py' in sent
    # The default stays the GPS's.
    inputs = included(started(CAR, machine='orin'))['watchdog.launch.py']['inputs'].split(',')
    assert 'gps' in inputs and 'pose_check' not in inputs


LEGACY = load('aav_legacy', 'legacy.launch.py')


def test_the_adaptive_brake_is_off_on_the_car_unless_asked():
    # TODO 258: legacy_uart_bridge's, after its pi loop; off by default.
    assert included(started(CAR, machine='motor_pi'))['legacy.launch.py'][
        'adaptive_brake'] == 'false'
    assert included(started(CAR, machine='motor_pi', adaptive_brake='true'))[
        'legacy.launch.py']['adaptive_brake'] == 'true'
    # The CAN spine runs its speed loop in its firmware: no adaptive brake there yet.
    with pytest.raises(ValueError, match='adaptive_brake'):
        started(CAR, machine='orin', actuators='can', adaptive_brake='true')


def test_the_adaptive_brake_needs_the_pi_loop_and_takes_vehicle_yaml(monkeypatch):
    car = vehicle.load()
    off = context_for(LEGACY)
    assert LEGACY.adaptive_brake(off, car) == {'adaptive_brake': False}
    asked = context_for(LEGACY, adaptive_brake='true')
    # legacy.yaml's open loop asks for no brake to adapt: refused, saying why.
    with pytest.raises(ValueError, match='speed_loop.mode open'):
        LEGACY.adaptive_brake(asked, car)
    monkeypatch.setattr(LEGACY.yaml, 'safe_load', lambda f: {
        'legacy_uart_bridge': {'ros__parameters': {'speed_loop.mode': 'pi'}}})
    params = LEGACY.adaptive_brake(asked, car)
    assert params['adaptive_brake'] is True
    assert params['brake.safe_max'] == float(car['brake']['safe_max'])
    assert params['adaptive_brake.max_brake'] == float(car['actuators']['max_brake'])
    assert params['adaptive_brake.brake_dead_time'] == float(
        car['actuators'].get('brake_dead_time', 0.0))


def test_the_boot_self_test_runs_wherever_the_mux_does(socketcan):
    # TODO 255: READY or NOT READY next to the mux; never in the sim or the bench.
    for machine in MACHINES:
        parts = CAR.load_machine(machine)['parts']
        sent = included(started(CAR, machine=machine))
        assert ('self_test.launch.py' in sent) == bool(parts.get('mux')), machine
    orin = included(started(CAR, machine='orin'))
    test = orin['self_test.launch.py']
    # Today's car: the UART bridge's frames (no uplink); the orin's lidar: its stop zone.
    assert test['self_test_actuators'] == 'link'
    assert test['self_test_locks'].split(',') == ['watchdog', 'geofence', 'output_gate',
                                                  'stop_zone']
    assert set(test['self_test_clocks'].split(',')) == {'imu', 'odom', 'gps'}
    assert 'gps' not in included(started(CAR, machine='orin', gps='false', stands='true'))[
        'self_test.launch.py']['self_test_clocks']
    # The CAN spine: its status, and spine_bridge refuses to arm until READY.
    can = included(started(CAR, machine='orin', actuators='can'))
    assert can['self_test.launch.py']['self_test_actuators'] == 'status'
    assert can['spine.launch.py']['require_ready'] == 'true'
    # No navigation here: no stop zone to watch.
    alone = included(started(CAR, machine='motor_pi_alone'))['self_test.launch.py']
    assert 'stop_zone' not in alone['self_test_locks']


def test_arming_the_uart_car_waits_for_the_self_test_where_it_can_pass():
    def asked(**args):
        return included(started(CAR, **args))['legacy.launch.py']['require_ready']
    assert asked(machine='motor_pi') == 'true'
    # The Motor Pi alone has no IMU or odometry: the self-test never says READY there.
    assert asked(machine='motor_pi_alone') == 'false'
    assert asked(machine='motor_pi', require_ready='false') == 'false'
    with pytest.raises(ValueError, match='require_ready'):
        started(CAR, machine='motor_pi', require_ready='maybe')


def test_the_self_test_launch_checks_its_names():
    test = load('aav_self_test', 'self_test.launch.py')
    node = test.node(context_for(test, self_test_clocks='imu,gps'))[0]
    assert (node.node_package, node.node_executable) == ('aav_self_test', 'boot_self_test')
    with pytest.raises(ValueError, match='self_test_locks'):
        test.node(context_for(test, self_test_locks='watchdog,fence'))
    with pytest.raises(ValueError, match='self_test_actuators'):
        test.node(context_for(test, self_test_actuators='both'))


def test_the_dash_starts_the_two_screens_and_nothing_that_drives():
    actions = started(CAR, machine='dash')
    files = included(actions)
    # aav_bringup doesn't depend on aav_hud (a car computer may skip the screens), so
    # colcon's own test run can't see it: there the parts are skipped with a warning.
    if CAR.installed('aav_hud'):
        assert set(files) == {'hud.launch.py', 'map.launch.py'}
        assert all(args['fullscreen'] == 'true' for args in files.values())
    else:
        assert not files
    assert not nodes(actions)


def test_the_orin_serves_its_web_page_to_the_car_network(monkeypatch):
    """TODO 310: the Orin's page, read only, on every address, judged as the car."""
    real = CAR.installed
    # aav_bringup doesn't depend on aav_hud, so colcon's own test run can't see it (as
    # the dash's test): there the part is skipped with a warning.
    if real('aav_hud'):
        web = included(started(CAR, machine='orin'))['web.launch.py']
        assert (web['bind'], web['port'], web['profile']) == ('0.0.0.0', '8780', 'car')
        assert web.get('drive', 'false') == 'false'    # no Drive tab on the car
        assert web['host'] == 'aav-orin'
        # The car picker: only the real car's own domain, never a virtual car's (61-80).
        assert web['domains'] == '42'
        off = included(started(CAR, machine='orin', web_views='', web_tls=''))['web.launch.py']
        assert off['views'] == '' and off['tls_cert'] == ''
        alone = included(started(CAR, machine='orin', web_bind='127.0.0.1'))
        assert alone['web.launch.py']['bind'] == '127.0.0.1'
    monkeypatch.setattr(CAR, 'installed', lambda p: p != 'aav_hud' and real(p))
    assert 'web.launch.py' not in included(started(CAR, machine='orin'))


def test_the_orins_page_gets_its_views_and_https_only_where_their_files_are(tmp_path):
    """Screens in the browser, step 1 (R10): the Orin's paths, each only when its files are."""
    views, maps, tls = tmp_path / 'web-views', tmp_path / 'campus', tmp_path / 'tls'
    out, off = CAR.web_options(str(views), str(maps), str(tls), 'aav-orin')
    assert out == {'host': 'aav-orin', 'views': '', 'views_assets': '', 'maps': '',
                   'tls_cert': '', 'tls_key': ''}
    assert len(off) == 2 and 'web-views --to-orin' in off[0] and 'pixi run tls' in off[1]
    for folder in (views, maps, tls):
        folder.mkdir()
    (views / 'index.html').write_text('<canvas id="views"></canvas>')
    (tls / 'aav.pem').write_text('certificate')
    out, off = CAR.web_options(str(views), str(maps), str(tls), 'aav-orin')
    assert (out['views'], out['views_assets']) == (str(views), str(maps))
    assert not out['tls_cert'] and 'aav-key.pem' in off[0]     # half a pair: no HTTPS
    (tls / 'aav-key.pem').write_text('key')
    out, off = CAR.web_options(str(views), str(maps), str(tls), 'aav-orin')
    assert (out['tls_cert'], out['tls_key']) == (str(tls / 'aav.pem'), str(tls / 'aav-key.pem'))
    assert not off
    # Empty turns each off, quietly; the campus model only with the views.
    out, off = CAR.web_options('', str(maps), '', '')
    assert not any(out.values()) and not off
    # The defaults are the Orin's paths (pixi run web-views/campus/tls --to-orin).
    defaults = context_for(CAR).launch_configurations
    assert defaults['web_views'] == '~/aav/web-views'
    assert defaults['web_views_assets'] == '~/aav/maps/campus'
    assert defaults['web_maps'] == '~/aav/maps'
    assert defaults['web_tls'] == '~/.config/aav/tls'
    assert defaults['web_host'] == 'aav-orin'


def test_the_orins_page_streams_the_chunks_only_where_the_maps_are(tmp_path):
    """Screens in the browser, step 3 (R10): web_maps:= only when the folder is there."""
    views, maps = tmp_path / 'web-views', tmp_path / 'maps'
    views.mkdir()
    (views / 'index.html').write_text('<canvas id="views"></canvas>')
    out, off = CAR.web_options(str(views), '', '', '', str(maps))
    assert out['maps'] == '' and 'streams no chunks' in off[0]
    maps.mkdir()
    out, off = CAR.web_options(str(views), '', '', '', str(maps))
    assert out['maps'] == str(maps) and not off
    # No views, no maps: the folder means nothing without the Views tab.
    out, off = CAR.web_options('', '', '', '', str(maps))
    assert out['maps'] == '' and not off
    # colcon's own run can't see aav_hud (aav_bringup doesn't depend on it): skipped there.
    if CAR.installed('aav_hud'):
        web = included(started(CAR, machine='orin', web_views=str(views),
                               web_maps=str(maps)))['web.launch.py']
        assert web['maps'] == str(maps)


def test_a_camera_pi_starts_nothing_in_ros_and_the_battery_pi_only_the_sensors():
    assert not included(started(CAR, machine='camera_pi'))
    assert set(included(started(CAR, machine='battery_pi'))) == {'sensors.launch.py'}


def test_the_joystick_runs_on_the_motor_pi_where_it_is_plugged_in():
    # Seen on the car, 21 Oct and 21 Nov: /dev/input/js0 on the Motor Pi. The Orin has
    # the mux and no joystick; the localization Pi has neither.
    assert 'teleop.launch.py' in included(started(CAR, machine='motor_pi'))
    assert 'teleop.launch.py' not in included(started(CAR, machine='orin'))
    assert 'teleop.launch.py' not in included(started(CAR, machine='localization'))


def test_goal_snap_reaches_navigation_off_by_default():
    assert included(started(CAR, machine='orin'))['navigation.launch.py']['goal_snap'] == 'off'
    sent = included(started(CAR, machine='orin', goal_snap='line'))
    assert sent['navigation.launch.py']['goal_snap'] == 'line'


def test_the_behaviour_planner_is_on_by_default_and_ego_waits_only_for_one_that_runs():
    # Ben, 13 Dec: "Car = ours": the behaviour planner and the things run on the car.
    def sent(**arguments):
        files = included(started(CAR, **arguments))
        nav = files.get('navigation.launch.py', {})
        return nav.get('behaviour'), nav.get('things'), files['ego.launch.py']['road_ahead']

    assert sent(machine='orin') == ('true', 'true', 'true')
    # Off by hand: no planner, and ego waits for none.
    assert sent(machine='orin', behaviour='false')[0::2] == ('false', 'false')
    # No navigation here: no planner, and ego waits for none.
    assert sent(machine='motor_pi_alone') == (None, None, 'false')


def test_the_real_car_waits_behind_what_stands_in_a_lane_and_never_passes():
    # Ben, 23 Dec: the pass into the oncoming lane trusts 30 m of sight and has no abort,
    # so the real car waits behind instead (the audit, docs/history/audit-2026-12-23-...).
    assert included(started(CAR, machine='orin'))['navigation.launch.py']['go_round'] == \
        'false'


def test_the_trajectory_reaches_navigation_on_by_default():
    # 3 Dec (Ben, 2 Dec), untested on the car; trajectory:=false, the fallback.
    assert included(started(CAR, machine='orin'))['navigation.launch.py']['trajectory'] == \
        'true'
    sent = included(started(CAR, machine='orin', trajectory='false'))
    assert sent['navigation.launch.py']['trajectory'] == 'false'


def test_the_reference_reaches_navigation_the_trajectory_by_default():
    # 3 Dec, untested on the car; reference:=path, the fallback.
    assert included(started(CAR, machine='orin'))['navigation.launch.py']['reference'] == \
        'trajectory'
    sent = included(started(CAR, machine='orin', reference='path'))
    assert sent['navigation.launch.py']['reference'] == 'path'


def test_the_navigator_keeps_the_line_by_default():
    # 3 Dec (Ben, 2 Dec: "replan_from:=path should be the default then").
    assert included(started(CAR, machine='orin'))['navigation.launch.py']['replan_from'] == \
        'path'
    sent = included(started(CAR, machine='orin', replan_from='car'))
    assert sent['navigation.launch.py']['replan_from'] == 'car'


# Who's who (docs/designs/2026-12-03_digital-twin.md, step 1): car_file:=.
def a_car_file(tmp_path, kind='real', name='orin'):
    path = tmp_path / f'{name}.yaml'
    path.write_text(f"name: {name}\ncolour: '#e6194b'\nkind: {kind}\n")
    return str(path)


@pytest.fixture
def nobody_there(monkeypatch):
    """Stand in for the domain check's probe, without ROS: nobody holds the domain."""
    from aav_io_mux import domains
    asked = []
    monkeypatch.setattr(domains, 'car_on', lambda domain: asked.append(domain))
    return asked


def test_no_car_file_no_announcer():
    for machine in MACHINES:
        assert ('aav_parts', 'car_announcer') not in nodes(started(CAR, machine=machine))


def test_a_car_file_announces_the_car_where_ego_runs(tmp_path, monkeypatch, nobody_there):
    monkeypatch.setenv('ROS_DOMAIN_ID', '42')
    path = a_car_file(tmp_path)
    assert ('aav_parts', 'car_announcer') in nodes(started(CAR, machine='orin', car_file=path))
    assert nobody_there == [42]
    # Elsewhere only the domain is checked: the Orin's announcement is already there.
    assert ('aav_parts', 'car_announcer') not in nodes(
        started(CAR, machine='camera_pi', car_file=path))
    assert nobody_there == [42]


def test_a_car_file_refuses_a_wrong_domain_or_a_virtual_car(tmp_path, monkeypatch, nobody_there):
    monkeypatch.setenv('ROS_DOMAIN_ID', '61')
    with pytest.raises(ValueError, match='only on ROS domain 42, not 61'):
        started(CAR, machine='orin', car_file=a_car_file(tmp_path))
    monkeypatch.setenv('ROS_DOMAIN_ID', '42')
    with pytest.raises(ValueError, match='this launch starts a real car'):
        started(CAR, machine='orin', car_file=a_car_file(tmp_path, 'virtual', 'mpc-1'))
    assert nobody_there == []


def test_a_car_file_refuses_a_domain_with_a_car(tmp_path, monkeypatch):
    from aav_io_mux import domains
    monkeypatch.setattr(domains, 'car_on', lambda domain: 'orin')
    monkeypatch.setenv('ROS_DOMAIN_ID', '42')
    with pytest.raises(ValueError, match="domain 42 already has car 'orin'"):
        started(CAR, machine='orin', car_file=a_car_file(tmp_path))


# The real car on its stands (the digital twin, step 6): target:=stands.
def test_the_car_target_is_car_by_default_and_unchanged():
    sent = included(started(CAR, machine='orin'))
    assert sent['io_mux.launch.py'] == {'target': 'car', 'source': 'real', 'io_mux_impl': 'rust',
                                        'latch_file': '~/.local/state/aav/output-mux-latch'}


def test_target_stands_takes_its_topics_from_the_car_file(monkeypatch, nobody_there):
    monkeypatch.setenv('ROS_DOMAIN_ID', '42')
    real = os.path.join(get_package_share_directory('aav_description'), 'config', 'cars',
                        'real.yaml')
    sent = included(started(CAR, machine='orin', target='stands', car_file=real,
                            stands_publisher='interlock'))
    assert sent['io_mux.launch.py'] == {
        'target': 'stands', 'source': 'real', 'io_mux_impl': 'rust',
        'latch_file': '~/.local/state/aav/output-mux-latch',
        'stands_topics': '/sensors/imu/data_raw,/sensors/gps/fix,/sensors/lidar/points',
        'stands_publisher': 'interlock'}


def test_target_stands_without_a_car_file_takes_stands_nowhere_and_trusts_nobody():
    sent = included(started(CAR, machine='orin', target='stands'))
    assert sent['io_mux.launch.py']['stands_topics'] == ''
    assert sent['io_mux.launch.py']['stands_publisher'] == ''


def test_the_car_refuses_any_other_target():
    for bad in ('sim', 'bench', 'stand'):
        with pytest.raises(ValueError, match='the car takes car or stands'):
            started(CAR, machine='orin', target=bad)


def mux_parameters(**args):
    """Each mux io_mux.launch.py would start, and its parameters."""
    io_mux = load('aav_io_mux', 'io_mux.launch.py')
    context = context_for(io_mux, **args)
    found = {}
    for a in io_mux.launch_setup(context):
        params = evaluate_parameters(context, a._Node__parameters)
        found[a.node_executable] = dict(kv for p in params for kv in p.items())
    return found


def test_the_muxes_get_the_stands_rules_for_target_stands_only():
    car = mux_parameters(target='car', stands_topics='/sensors/imu/data_raw',
                         stands_publisher='interlock')
    assert car == {'sensor_mux': {'source': 'real'},
                   'output_mux': {'target': 'car', 'screens': '', 'command_publisher': 'ego'}}
    stands = mux_parameters(target='stands', stands_topics='/sensors/imu/data_raw',
                            stands_publisher='interlock')
    assert stands == {
        'sensor_mux': {'source': 'real', 'stands_topics': '/sensors/imu/data_raw'},
        'output_mux': {'target': 'stands', 'screens': '', 'command_publisher': 'ego',
                       'stands_topics': '/sensors/imu/data_raw',
                       'stands_publisher': 'interlock'}}


def test_the_output_mux_keeps_its_latch_only_where_told():
    assert 'state_file' not in mux_parameters(target='sim')['output_mux']
    kept = mux_parameters(target='car', latch_file='~/.local/state/aav/output-mux-latch')
    assert kept['output_mux']['state_file'] == '~/.local/state/aav/output-mux-latch'


def sensor_publishers(sent):
    """Count who would publish the three stands topics, from what one machine includes."""
    count = {'/sensors/lidar/points': 0, '/sensors/imu/data_raw': 0, '/sensors/gps/fix': 0}
    sensors = sent.get('sensors.launch.py', {})
    if sensors.get('imu') == 'true':
        count['/sensors/imu/data_raw'] += 1
    if sensors.get('gps') == 'true':
        count['/sensors/gps/fix'] += 1
    if (sensors.get('lidar') == 'true'
            and sensors.get('lidar_points', '/sensors/lidar/points') == '/sensors/lidar/points'):
        count['/sensors/lidar/points'] += 1
    if 'stands.launch.py' in sent:
        # stands_twin's stand-ins: sim_imu, sim_gps and lidar_merge.
        for topic in count:
            count[topic] += 1
    return count


def the_car(**args):
    """Sum sensor_publishers over the real car's computers: the Orin and the localization Pi."""
    total = {}
    for machine in ('orin', 'localization'):
        for topic, n in sensor_publishers(included(started(CAR, machine=machine,
                                                           **args))).items():
            total[topic] = total.get(topic, 0) + n
    return total


def test_the_stands_model_is_off_by_default():
    # The digital twin, step 7: nothing of it unless asked.
    for machine in MACHINES:
        sent = included(started(CAR, machine=machine))
        assert 'stands.launch.py' not in sent, machine
        assert 'lidar_points' not in sent.get('sensors.launch.py', {}), machine
    orin = included(started(CAR, machine='orin'))
    assert orin['io_mux.launch.py']['target'] == 'car'
    assert the_car() == {'/sensors/lidar/points': 1, '/sensors/imu/data_raw': 1,
                         '/sensors/gps/fix': 1}


def test_stands_twin_gives_exactly_one_publisher_each_all_stands():
    assert the_car(stands_twin='true') == {'/sensors/lidar/points': 1,
                                           '/sensors/imu/data_raw': 1,
                                           '/sensors/gps/fix': 1}
    orin = included(started(CAR, machine='orin', stands_twin='true'))
    # The lidar's cloud goes to lidar_merge; the stands model runs beside it, on wall time.
    assert orin['sensors.launch.py']['lidar_points'] == '/sensors/lidar/points_raw'
    assert orin['stands.launch.py'] == {'use_sim_time': 'false', 'world': '', 'start_x': '',
                                        'start_y': '', 'start_yaw': ''}
    # target stands, with the real car file's stands slots; NDT off; no fence.
    mux = orin['io_mux.launch.py']
    assert mux['target'] == 'stands'
    assert set(mux['stands_topics'].split(',')) == {
        '/sensors/imu/data_raw', '/sensors/gps/fix', '/sensors/lidar/points'}
    assert orin['localization.launch.py']['ndt_ekf'] == 'false'
    assert orin['geofence.launch.py']['stands'] == 'true'
    # The localization Pi starts neither of its drivers.
    pi = included(started(CAR, machine='localization', stands_twin='true'))
    assert 'sensors.launch.py' not in pi and 'stands.launch.py' not in pi


def test_stands_twin_refuses_ndt(tmp_path):
    for typed in ({'ndt': 'true', 'ndt_map': str(tmp_path / 'm.pcd')}, {'ndt_ekf': 'true'},
                  {'pose_source': 'ndt'}):
        with pytest.raises(ValueError, match='stands_twin'):
            started(CAR, machine='orin', stands_twin='true', **typed)


def test_the_stands_launch_starts_the_twin_the_merge_and_the_stand_ins(tmp_path, monkeypatch):
    stands = load('aav_stands', 'stands.launch.py')
    world = os.path.join(get_package_share_directory('aav_sim_models'), 'worlds',
                         'test_lot.sdf')
    started_nodes = stands.stands_nodes(context_for(stands, world=world))
    assert nodes(started_nodes) == {('aav_stands', 'stands_twin'),
                                    ('aav_stands', 'lidar_merge'),
                                    ('aav_sim_nodes', 'sim_imu'),
                                    ('aav_sim_nodes', 'sim_gps')}
    # Physics and sensor parts (G9): the real car's sim_imu and sim_gps get no model file,
    # so their covariances stay today's.
    context = context_for(stands, world=world)
    for a in stands.stands_nodes(context):
        if isinstance(a, Node) and a.node_executable in ('sim_imu', 'sim_gps'):
            params = evaluate_parameters(context, a._Node__parameters)
            assert not any('model_file' in p for p in params), a.node_executable
    monkeypatch.setattr(stands, 'LOCAL_CAMPUS', str(tmp_path / 'not_here.sdf'))
    with pytest.raises(ValueError, match='campus'):
        stands.campus_world(str(tmp_path / 'none.sdf'), str(tmp_path / 'gone.sdf'))
    place = tmp_path / 'place.yaml'
    place.write_text('start: {x: 5.0, y: -3.0, yaw: 0.5}\n')
    assert stands.start_pose(str(tmp_path / 'w.sdf'), ('', '2', '')) == (5.0, 2.0, 0.5)
    assert stands.flat_boxes([[0, 1, 2, 3, 4, 5]]) == [0.0, 1.0, 2.0, 3.0, 4.0, 5.0]
    with pytest.raises(ValueError, match='six'):
        stands.flat_boxes([[0, 1]])


# The car runs ours' picks (Ben, 13 Dec: "Car = ours"): stacks.yaml's car stack.
OURS_ON_THE_ROAD = {'behaviour': 'true', 'things': 'true', 'kerbs': 'true',
                    'plan_smoothing': 'strong', 'local_chunks': 'true',
                    'map_correction': 'slow', 'tracker': 'mpc', 'planner': 'own'}


def test_the_cars_defaults_are_ours_picks():
    # One source: car.launch.py reads stacks.yaml's car stack, which is ours' picks. If
    # either changes alone, this fails (and test_stacks.py's test_the_car_runs_ours_picks).
    context = context_for(CAR, machine='all')
    nav = included(CAR.launch_setup(context))['navigation.launch.py']
    league = stacks.load()
    for switch, value in stacks.switches(league, 'ours').items():
        assert context.launch_configurations[switch] == value, switch
    for switch, value in OURS_ON_THE_ROAD.items():
        assert nav[switch] == value, switch


def test_every_pick_can_be_undone_by_hand_or_by_stack_best():
    nav = included(started(CAR, machine='all', behaviour='false', things='false',
                           kerbs='false', plan_smoothing='nav2',
                           local_chunks='false'))['navigation.launch.py']
    assert (nav['behaviour'], nav['things'], nav['kerbs']) == ('false', 'false', 'false')
    assert (nav['plan_smoothing'], nav['local_chunks']) == ('nav2', 'false')
    # stack:=best: every champion, the car as it was before 13 Dec.
    best = included(started(CAR, machine='all', stack='best'))
    nav = best['navigation.launch.py']
    assert (nav['behaviour'], nav['things'], nav['kerbs'], nav['plan_smoothing'],
            nav['lane_route'], nav['costmap_chunks']) == ('false', 'false', 'false', 'nav2',
                                                          '', '')
    assert best['localization.launch.py']['lane_pose'] == 'false'
    with pytest.raises(ValueError, match='stack:=teleport'):
        started(CAR, machine='all', stack='teleport')


def test_without_its_lane_map_the_car_still_starts_and_the_lane_parts_step_back():
    sent = included(started(CAR, machine='all'))
    nav, loc = sent['navigation.launch.py'], sent['localization.launch.py']
    assert (nav['lane_route'], nav['lane_map'], nav['map_stops']) == ('', '', '')
    assert (loc['lane_pose'], loc['lane_map']) == ('false', '')
    # Even typed by hand: never refused for a missing lane map.
    sent = included(started(CAR, machine='all', lane_pose='true', lane_route='true'))
    assert sent['localization.launch.py']['lane_pose'] == 'false'
    assert sent['navigation.launch.py']['lane_route'] == ''


def test_with_its_lane_map_the_lane_parts_run(tmp_path, monkeypatch):
    lanes = tmp_path / 'lanes.yaml'
    lanes.write_text('roads: []\n')
    sent = included(started(CAR, machine='all', lane_map=str(lanes)))
    nav, loc = sent['navigation.launch.py'], sent['localization.launch.py']
    assert (nav['lane_route'], nav['lane_map'], nav['map_stops']) == (str(lanes),) * 3
    # No lane layer beside it (tiles copied before the layer): lanes.yaml, never refused.
    assert nav['lane_graph'] == 'lanes_yaml' and nav['lane_costs'] == ''
    assert (loc['lane_pose'], loc['lane_map'], loc['lane_pose_impl']) == (
        'true', str(lanes), 'rust')
    assert nav['lanemap'] == loc['lanemap'] == ''
    # With the tiles' lane layer beside it (the default since 22 Dec, the lane layer
    # plan's step 9): every lane part reads it, lane pose too.
    (tmp_path / 'chunks').mkdir()
    (tmp_path / 'chunks' / 'chunks.yaml').write_text(
        'origin: [0, 0]\nsize: 64\nlayers: {lanemap: 1}\n')
    sent = included(started(CAR, machine='all', lane_map=str(lanes)))
    nav, loc = sent['navigation.launch.py'], sent['localization.launch.py']
    assert nav['lane_graph'] == 'lanemap'
    assert nav['lanemap'] == loc['lanemap'] == str(tmp_path / 'chunks')
    assert included(started(CAR, machine='all', lane_map=str(lanes), lane_graph='lanes_yaml'))[
        'navigation.launch.py']['lanemap'] == ''
    with pytest.raises(ValueError, match='lane_pose_impl'):     # the Python went 15 Dec
        started(CAR, machine='all', lane_map=str(lanes), lane_pose_impl='python')
    # The default place: where pixi run campus --to-orin copies it.
    monkeypatch.setattr(vehicle, 'CAR_LANE_MAP', str(lanes))
    assert included(started(CAR, machine='all'))['localization.launch.py'][
        'lane_pose'] == 'true'
    assert included(started(CAR, machine='all', lane_map='none'))['localization.launch.py'][
        'lane_pose'] == 'false'


def test_the_orin_runs_the_lane_finder_for_the_lane_pose(orin_kit, tmp_path):
    # The Orin streams the front cameras and runs localization: the lane pose's lines
    # come from the lane part there, which its machine file leaves off.
    assert not CAR.load_machine('orin')['parts'].get('lane')
    assert 'lane_finder.launch.py' not in included(started(CAR, machine='orin'))
    lanes = tmp_path / 'lanes.yaml'
    lanes.write_text('roads: []\n')
    sent = included(started(CAR, machine='orin', lane_map=str(lanes)))
    assert sent['lane_finder.launch.py']['lane_finder_impl'] == 'rust'
    assert sent['camera_stream.launch.py']['publish_image'] == 'true'
    off = included(started(CAR, machine='orin', lane_map=str(lanes), lane_pose='false'))
    assert 'lane_finder.launch.py' not in off


def test_the_things_wait_for_a_lidar_where_navigation_runs():
    nav = included(started(CAR, machine='all', lidar='false', stands='true'))[
        'navigation.launch.py']
    assert nav['things'] == 'false' and nav['behaviour'] == 'true'


def test_the_car_runs_only_its_one_way_of_each_level():
    # The follower: the MPC, the only one since 15 Dec (MPPI went).
    nav = included(started(CAR, machine='all'))['navigation.launch.py']
    assert nav['tracker'] == 'mpc'
    with pytest.raises(ValueError, match='tracker:=mppi'):
        started(CAR, machine='all', tracker='mppi')
    with pytest.raises(ValueError, match='tracker:=stanley'):
        started(CAR, machine='all', tracker='stanley')


def test_the_peer_world_is_off_by_default_and_needs_its_link():
    # The peer-to-peer world (docs/designs/2026-12-14_p2p-world.md, step 6): nothing of it
    # starts on the car by default, and navigation gets virtual_things false.
    sent = included(started(CAR, machine='orin'))
    assert 'world_peer.launch.py' not in sent
    assert sent['navigation.launch.py']['virtual_things'] == 'false'
    with pytest.raises(ValueError, match='world_peer'):
        started(CAR, machine='orin', virtual_things='true')
    on = included(started(CAR, machine='orin', world_peer='true'))
    assert on['world_peer.launch.py']['car_kind'] == 'real'
    assert on['world_peer.launch.py']['virtual_things'] == 'false'


def test_the_level_body_runs_on_the_car_only_when_asked():
    level = ('aav_level_body', 'level_body')
    plain = started(CAR, machine='all')
    assert level not in nodes(plain)
    assert 'status_level_body' not in included(plain)['watchdog.launch.py']['inputs'].split(',')
    on = started(CAR, machine='all', level_body='true')
    assert level in nodes(on)
    assert 'status_level_body' in included(on)['watchdog.launch.py']['inputs'].split(',')


def test_one_stack_on_a_computer_before_any_node():
    # The audit of 23 Dec, 5.3: the boot service, and a launch by hand beside it.
    actions = started(CAR, machine='orin')
    first = next(i for i, a in enumerate(actions) if isinstance(a, CAR.OneStack))
    assert not any(isinstance(a, (Node, IncludeLaunchDescription)) for a in actions[:first])
    assert {'mux', 'ego', 'navigation'} <= set(actions[first].parts)


def test_the_last_minutes_are_always_recorded_beside_the_page():
    def recorder(**args):
        found = [a for a in started(CAR, machine='orin', **args)
                 if isinstance(a, ExecuteProcess) and not isinstance(a, Node)
                 and any('rolling_record.py' in perform_substitutions(LaunchContext(), word)
                         for word in a.cmd)]
        return [[perform_substitutions(LaunchContext(), w) for w in a.cmd] for a in found]
    # TODO A63: with the Places tab, whose KEEP asks for them; light unless asked for more.
    (words,) = recorder(places='true')
    assert words[words.index('--what') + 1] == 'light'
    said = json.loads(words[words.index('--arguments') + 1])
    assert said['machine'] == 'orin' and said['places'] == 'true'
    assert os.path.exists(words[1])
    assert recorder() == [] and recorder(places='true', always_record='off') == []
