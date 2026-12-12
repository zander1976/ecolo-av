"""
The car file (the digital twin, step 2): the default car files start exactly today's nodes.

docs/designs/2026-12-03_digital-twin.md, step 2. Each test opens every included launch
file (launch_tree.expand), as `ros2 launch` would, and compares what would start
(package, executable, name) with and without the default car file: the same nodes, but
for car_announcer, which only a car file starts. Nothing starts: no ROS, no simulator.
The part launch files (part_follower, part_gps, part_localization) are checked to start
their slot's node alone, as the parts keeper (step 3) will.
"""

import importlib.util
import os

from aav_description import car_file
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters
from launch_tree import expand, node_set
import pytest

ANNOUNCER = ('aav_parts', 'car_announcer', 'car_announcer')


def load(package, name):
    path = os.path.join(get_package_share_directory(package), 'launch', name)
    spec = importlib.util.spec_from_file_location(name.replace('.', '_'), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


CAR = load('aav_bringup', 'car.launch.py')
SIM = load('aav_bringup', 'sim.launch.py')
FOLLOWER = load('aav_navigation', 'part_follower.launch.py')
GPS = load('aav_sim_models', 'part_gps.launch.py')
IMU = load('aav_sim_models', 'part_imu.launch.py')
LOCALIZATION = load('aav_localization', 'part_localization.launch.py')


def context_for(launch_file, **args):
    """Return a launch context with the file's defaults, and these arguments on top."""
    context = LaunchContext()
    for declared in launch_file.generate_launch_description().get_launch_arguments():
        if declared.default_value is not None:
            context.launch_configurations[declared.name] = perform_substitutions(
                context, declared.default_value)
    context.launch_configurations.update(args)
    return context


def started(launch_file, **args):
    """Return every (package, executable, name) the launch would start, includes opened."""
    context = context_for(launch_file, **args)
    return node_set(launch_file.launch_setup(context), context)


def part(launch_file, **args):
    """Return the nodes a part launch file starts alone."""
    context = context_for(launch_file, **args)
    return expand(launch_file.generate_launch_description().entities, context)


@pytest.fixture
def nobody_there(monkeypatch):
    """Stand in for the domain check's probe, without ROS: nobody holds the domain."""
    from aav_io_mux import domains
    monkeypatch.setattr(domains, 'car_on', lambda domain: None)


@pytest.mark.parametrize('stack', ['ours', ''])
def test_the_virtual_car_file_starts_the_same_nodes(monkeypatch, nobody_there, stack):
    monkeypatch.setenv('ROS_DOMAIN_ID', '61')
    without = started(SIM, stack=stack)
    with_file = started(SIM, stack=stack, car_file=car_file.default_path('virtual'))
    assert ('aav_mppi_lag', 'mppi_lag', 'mppi_lag') in without
    assert ('aav_sim_models', 'sim_gps', 'sim_gps') in without
    assert ('robot_localization', 'ekf_node', 'ekf_global') in without
    assert with_file - without == {ANNOUNCER}
    assert without - with_file == set()


def test_the_real_car_file_starts_the_same_nodes_on_the_orin(monkeypatch, nobody_there):
    monkeypatch.setenv('ROS_DOMAIN_ID', '42')
    without = started(CAR, machine='orin')
    with_file = started(CAR, machine='orin', car_file=car_file.default_path('real'))
    assert ('aav_mppi_lag', 'mppi_lag', 'mppi_lag') in without
    assert ('robot_localization', 'ekf_node', 'ekf_global') in without
    assert with_file - without == {ANNOUNCER}
    assert without - with_file == set()


def a_car_file(tmp_path, kind, slots):
    path = tmp_path / 'car.yaml'
    path.write_text(f"name: test-1\ncolour: '#e6194b'\nkind: {kind}\nslots:\n{slots}")
    return str(path)


MPC_FOLLOWER = """  follower:
    part: mpc_lag_rs
    allowed: [mppi_lag, mpc_lag_rs]
    switch: tracker
    launch: aav_navigation/part_follower.launch.py
    topics: [/cmd_vel_nav]
"""


def test_a_car_files_part_reaches_the_launch_and_a_typed_switch_wins(
        monkeypatch, tmp_path, nobody_there):
    monkeypatch.setenv('ROS_DOMAIN_ID', '61')
    path = a_car_file(tmp_path, 'virtual', MPC_FOLLOWER)
    nodes = started(SIM, car_file=path)
    assert ('aav_mpc_lag', 'mpc_lag_rs', 'mpc_lag_rs') in nodes
    assert ('aav_mppi_lag', 'mppi_lag', 'mppi_lag') not in nodes
    typed = started(SIM, car_file=path, tracker='mppi_lag')
    assert ('aav_mppi_lag', 'mppi_lag', 'mppi_lag') in typed
    # A level typed by hand counts as typed: it wins over the car file too.
    by_level = started(SIM, car_file=path, steer='mppi_lag')
    assert ('aav_mppi_lag', 'mppi_lag', 'mppi_lag') in by_level


def test_the_gps_slot_can_be_left_empty(monkeypatch, tmp_path, nobody_there):
    monkeypatch.setenv('ROS_DOMAIN_ID', '61')
    path = a_car_file(tmp_path, 'virtual', """  gps:
    part: 'off'
    allowed: [real, world, 'off']
    switch: gps_part
    launch: aav_sim_models/part_gps.launch.py
    topics: [/sensors/gps/fix]
""")
    assert ('aav_sim_models', 'sim_gps', 'sim_gps') not in started(SIM, car_file=path)
    assert ('aav_sim_models', 'sim_gps', 'sim_gps') in started(SIM, car_file=path,
                                                               gps_part='real')


def test_a_car_file_may_set_only_a_switch_left_to_it(monkeypatch, tmp_path, nobody_there):
    monkeypatch.setenv('ROS_DOMAIN_ID', '61')
    path = a_car_file(tmp_path, 'virtual', """  radar:
    part: 'on'
    allowed: ['on']
    switch: radar
    launch: aav_sim_models/part_gps.launch.py
    topics: [/sensors/radar/points]
""")
    with pytest.raises(ValueError, match='radar:=, which sim.launch.py does not take'):
        started(SIM, car_file=path)


def test_the_real_car_keeps_its_one_follower(monkeypatch, tmp_path, nobody_there):
    monkeypatch.setenv('ROS_DOMAIN_ID', '42')
    with pytest.raises(ValueError, match='the car runs mppi_lag only'):
        started(CAR, machine='orin', car_file=a_car_file(tmp_path, 'real', MPC_FOLLOWER))
    with pytest.raises(ValueError, match='the car runs mppi_lag only'):
        started(CAR, machine='orin', tracker='mpc_lag_rs')


def test_imu_false_turns_the_imu_off_on_the_car():
    # The IMU driver runs where the machine file has it (all; the Orin's is elsewhere).
    driver = ('aav_imu_yahboom', 'imu_node')
    assert driver in {n[:2] for n in started(CAR, machine='all')}
    assert driver not in {n[:2] for n in started(CAR, machine='all', imu='false')}


def names(nodes):
    return [a._Node__node_name for a in nodes if isinstance(a, Node)]


def test_each_part_launch_file_starts_its_slot_alone():
    assert names(part(FOLLOWER)) == ['mppi_lag']
    assert names(part(FOLLOWER, tracker='mpc_lag_rs')) == ['mpc_lag_rs']
    assert names(part(GPS)) == ['sim_gps']
    assert names(part(GPS, gps_part='world')) == ['sim_gps']
    assert names(part(GPS, gps_part='off')) == []
    with pytest.raises(ValueError, match='gps_part:=moon'):
        part(GPS, gps_part='moon')
    assert names(part(LOCALIZATION)) == ['ekf_global']
    assert names(part(LOCALIZATION, gps='false')) == []
    assert names(part(IMU)) == ['sim_imu']
    assert names(part(IMU, imu_part='off')) == []
    with pytest.raises(ValueError, match='imu_part:=moon'):
        part(IMU, imu_part='moon')


def part_parameters(launch_file, **args):
    """Return a part launch file's first node's parameters, every dict merged."""
    context = context_for(launch_file, **args)
    nodes = [a for a in part(launch_file, **args) if isinstance(a, Node)]
    merged = {}
    for params in evaluate_parameters(context, nodes[0]._Node__parameters):
        merged.update(params)
    return merged


def test_the_imu_part_has_todays_covariances_without_a_model_file():
    # Physics and sensor parts, step 1 (G9): no model file, sim_imu's own covariances.
    plain = part_parameters(IMU)
    assert set(plain) == {'imu_x', 'use_sim_time'}
    model = car_file.sensor_models.config_path('imu_yahboom')
    measured = part_parameters(IMU, model_file=model, model_rate='200.0',
                               model_noise='{gyro_white: 0.01}')
    assert (measured['model_file'], measured['model_rate']) == (model, 200.0)
    assert measured['model_noise'] == '{gyro_white: 0.01}'


KEEPER = ('aav_parts', 'parts_keeper', 'parts_keeper')


def keeper_parameters(launch_file, **args):
    """Return the parts keeper's parameters, or None when the launch starts none."""
    return node_parameters(launch_file, 'parts_keeper', **args)


def node_parameters(launch_file, executable, **args):
    """Return the first `executable` node's parameters, evaluated; None if none starts."""
    context = context_for(launch_file, **args)
    for action in expand(launch_file.launch_setup(context), context):
        if isinstance(action, Node) and action.node_executable == executable:
            return evaluate_parameters(context, action._Node__parameters)[0]
    return None


def test_with_the_keeper_it_starts_the_gps_and_the_follower_instead():
    # keeper:=true (step 3): the swappable slots are left to the keeper; the rest stays.
    without = started(SIM)
    with_keeper = started(SIM, keeper='true')
    assert without - with_keeper == {('aav_sim_models', 'sim_gps', 'sim_gps'),
                                     ('aav_sim_models', 'sim_imu', 'sim_imu'),
                                     ('aav_mppi_lag', 'mppi_lag', 'mppi_lag')}
    assert with_keeper - without == {KEEPER}
    params = keeper_parameters(SIM, keeper='true')
    assert params['car_file'] == os.path.abspath(car_file.default_path('virtual'))
    entries = list(params['arguments'])
    # The same arguments the launch would have given the part's launch file.
    assert 'gps gps_part:=real' in entries and 'gps use_sim_time:=true' in entries
    assert 'imu imu_part:=sim' in entries and 'imu use_sim_time:=true' in entries
    assert 'follower tracker:=mppi_lag' in entries
    assert 'follower use_sim_time:=true' in entries
    assert not any(e.startswith('localization ') for e in entries)


def test_with_the_keeper_a_typed_part_reaches_it():
    params = keeper_parameters(SIM, keeper='true', gps_part='world', tracker='mpc_lag_rs')
    assert 'gps gps_part:=world' in params['arguments']
    assert 'follower tracker:=mpc_lag_rs' in params['arguments']


def test_no_keeper_without_navigation_holds_only_the_gps():
    params = keeper_parameters(SIM, keeper='true', nav='false')
    assert {e.split(' ')[0] for e in params['arguments']} == {'gps', 'imu'}


def test_one_publisher_on_system_parts(monkeypatch, nobody_there):
    monkeypatch.setenv('ROS_DOMAIN_ID', '61')
    path = car_file.default_path('virtual')
    for keeper, says in (('false', True), ('true', False)):
        params = node_parameters(SIM, 'car_announcer', car_file=path, keeper=keeper)
        assert params['parts'] is says, keeper


def test_the_keeper_refuses_a_real_car_file(tmp_path):
    # The car file's own check refuses it first; the keeper's says so too.
    with pytest.raises(ValueError, match='is real'):
        started(SIM, keeper='true', car_file=a_car_file(tmp_path, 'real', MPC_FOLLOWER))


def test_an_empty_keeper_argument_is_the_part_launchs_own_default():
    # The keeper leaves an empty value out (ros2 launch refuses name:=), so the part's
    # launch file must take empty as its own default for each one.
    parts = {'gps': GPS, 'follower': FOLLOWER, 'imu': IMU}
    params = keeper_parameters(SIM, keeper='true')
    for entry in params['arguments']:
        slot, argument = entry.split(' ', 1)
        name, value = argument.split(':=', 1)
        if value == '':
            defaults = {d.name: perform_substitutions(LaunchContext(), d.default_value)
                        for d in parts[slot].generate_launch_description()
                        .get_launch_arguments()}
            assert defaults[name] == '', f'{slot} {name}: its default is {defaults[name]!r}'


# Physics and sensor parts, step 1: sensor_noise:=plain|measured.
IMU_MODEL = [f'imu_model.{key}' for key in car_file.sensor_models.IMU_KEYS]


def test_plain_gives_the_simulator_and_sim_imu_todays_parameters():
    simulator = node_parameters(SIM, 'simulator')
    assert simulator['sensor_noise'] == 'plain'
    assert not set(IMU_MODEL) & set(simulator)
    assert 'imu_rate' not in simulator
    # The first parameter dict: the launch's own (use_sim_time comes in a second one).
    assert set(node_parameters(SIM, 'sim_imu')) == {'imu_x'}


def test_measured_gives_the_virtual_cars_imu_component(monkeypatch, nobody_there):
    monkeypatch.setenv('ROS_DOMAIN_ID', '61')
    for args in ({}, {'car_file': car_file.default_path('virtual')}):
        simulator = node_parameters(SIM, 'simulator', sensor_noise='measured', **args)
        assert simulator['sensor_noise'] == 'measured'
        assert set(IMU_MODEL) <= set(simulator)
        assert (simulator['imu_rate'], simulator['imu_seed']) == (200.0, 11)
        assert simulator['imu_model.gyro_white'] == 0.0003
        sim_imu = node_parameters(SIM, 'sim_imu', sensor_noise='measured', **args)
        assert sim_imu['model_file'].endswith('imu_yahboom.yaml')
        assert sim_imu['model_rate'] == 200.0


GPS_MODEL = [f'gps_model.{key}' for key in car_file.sensor_models.GPS_KEYS]


def test_plain_gives_the_simulator_no_gps_model_and_keeps_its_noise():
    # Step 2, G9: plain is today's; only gps_part:=world turns Ravensim's GPS noise off.
    simulator = node_parameters(SIM, 'simulator')
    assert not set(GPS_MODEL) & set(simulator)
    assert not {'gps_rate', 'gps_seed', 'gps_noise'} & set(simulator)
    world = node_parameters(SIM, 'simulator', gps_part='world')
    assert world['gps_noise'] is False
    assert world['sensor_noise'] == 'plain'


def test_measured_gives_the_virtual_cars_gps_component(monkeypatch, nobody_there):
    monkeypatch.setenv('ROS_DOMAIN_ID', '61')
    simulator = node_parameters(SIM, 'simulator', sensor_noise='measured',
                                **{'gps_model.white': '0.6'})
    assert set(GPS_MODEL) <= set(simulator)
    assert (simulator['gps_rate'], simulator['gps_seed']) == (10.0, 12)
    assert simulator['gps_model.white'] == 0.6          # typed wins
    assert simulator['gps_model.drift_tau'] == 300.0    # neo_m9n.yaml's
    assert len(simulator['gps_model.sky_elevations']) == 2
    # sim_gps passes the simulator's covariance on: it takes no new parameter.
    assert set(node_parameters(SIM, 'sim_gps', sensor_noise='measured')) == set(
        node_parameters(SIM, 'sim_gps'))


def test_a_typed_imu_model_number_wins(monkeypatch, nobody_there):
    simulator = node_parameters(SIM, 'simulator', sensor_noise='measured',
                                **{'imu_model.gyro_white': '0.01'})
    assert simulator['imu_model.gyro_white'] == 0.01
    sim_imu = node_parameters(SIM, 'sim_imu', sensor_noise='measured',
                              **{'imu_model.gyro_white': '0.01'})
    assert sim_imu['model_noise'] == '{gyro_white: 0.01}'
    with pytest.raises(ValueError, match='sensor_noise:=loud'):
        started(SIM, sensor_noise='loud')


def test_the_imu_slot_can_be_left_empty(monkeypatch, tmp_path, nobody_there):
    monkeypatch.setenv('ROS_DOMAIN_ID', '61')
    path = a_car_file(tmp_path, 'virtual', """  imu:
    part: 'off'
    allowed: [sim, 'off']
    switch: imu_part
    launch: aav_sim_models/part_imu.launch.py
    topics: [/sensors/imu/data_raw]
""")
    assert ('aav_sim_models', 'sim_imu', 'sim_imu') not in started(SIM, car_file=path)
    assert ('aav_sim_models', 'sim_imu', 'sim_imu') in started(SIM, car_file=path,
                                                               imu_part='sim')


def test_the_real_car_file_refuses_a_component(monkeypatch, tmp_path, nobody_there):
    monkeypatch.setenv('ROS_DOMAIN_ID', '42')
    path = a_car_file(tmp_path, 'real', """  imu:
    part: real
    allowed: [real]
    switch: imu
    values: {real: 'true'}
    topics: [/sensors/imu/data_raw]
    component: {model: imu_yahboom, mount: imu_link, rate: 200, seed: 1}
""")
    with pytest.raises(ValueError, match="component: is a virtual sensor's"):
        started(CAR, machine='orin', car_file=path)
