"""The car file: today's defaults, the parts allowed, no lock as a slot, which wins."""

import json
import math
import os

from aav_description import car_file, cars, sensor_models, setups, stacks, vehicle
import pytest

REAL = car_file.load(car_file.default_path(cars.REAL))
VIRTUAL = car_file.load(car_file.default_path(cars.VIRTUAL))
# sim.launch.py's fallbacks (STACK_FALLBACK, PART_FALLBACK) for the switches the files set.
# Every switch a stack may set, empty, as sim.launch.py declares them.
SIM_FALLBACK = {**{switch: '' for level in stacks.load()['levels'].values()
                   for option in level['options'].values() for switch in option},
                'tracker': vehicle.DEFAULT_TRACKER, 'ndt_ekf': vehicle.DEFAULT_NDT_EKF}


def car_file_text():
    with open(car_file.default_path(cars.VIRTUAL)) as f:
        return f.read()


def file_with(slots, kind='virtual'):
    return f"name: test-1\ncolour: '#e6194b'\nkind: {kind}\nslots:\n{slots}"


FOLLOWER = """  follower:
    part: {part}
    allowed: [mpc, other]
    switch: tracker
    launch: aav_navigation/part_follower.launch.py
    topics: [/cmd_vel_nav]
"""


def test_the_default_files_give_todays_defaults():
    # The simulator: what stack:=ours (the default) and the launch's fallback pick.
    league = stacks.load()
    ours = stacks.resolve(league, stacks.DEFAULT, {}, SIM_FALLBACK)
    virtual = car_file.arguments(VIRTUAL)
    assert virtual == {'tracker': ours['tracker'], 'gps_part': 'real', 'imu_part': 'sim',
                       'ndt_ekf': ours['ndt_ekf'],
                       # RavenBody step 4: sim.launch.py's PART_FALLBACK, today's.
                       'lidar': 'true', 'radar': 'true', 'wheels_part': 'sim',
                       'cameras': 'true'}
    # The car: car.launch.py's fallbacks (CAR_FALLBACK).
    assert car_file.arguments(REAL) == {'tracker': vehicle.DEFAULT_TRACKER,
                                        'ndt_ekf': vehicle.DEFAULT_NDT_EKF,
                                        'imu': 'true', 'gps': 'true', 'lidar': 'true'}
    assert (REAL['kind'], VIRTUAL['kind']) == (cars.REAL, cars.VIRTUAL)


def test_with_the_default_file_the_stack_resolves_the_same():
    league = stacks.load()
    for stack in (stacks.DEFAULT, 'best', ''):
        plain = stacks.resolve(league, stack, {}, SIM_FALLBACK)
        filed = stacks.resolve(league, stack, {}, SIM_FALLBACK,
                               car=car_file.arguments(VIRTUAL))
        assert filed == plain


def test_every_slot_has_its_switch_and_topics():
    for car in (REAL, VIRTUAL):
        for slot in car['slots'].values():
            assert slot['switch'] and slot['topics']
            assert car_file.value(slot) is not None
    assert all(s['launch'] for name, s in VIRTUAL['slots'].items()
               if name not in car_file.INSIDE_RAVENSIM)
    assert not any(VIRTUAL['slots'][name]['launch'] for name in car_file.INSIDE_RAVENSIM)
    assert car_file.stands_topics(REAL) == ['/sensors/imu/data_raw', '/sensors/gps/fix',
                                            '/sensors/lidar/points']
    assert car_file.stands_topics(VIRTUAL) == []


def test_a_part_maps_to_its_switch_value():
    localization = VIRTUAL['slots']['localization']
    assert car_file.value(localization, 'auto') == 'auto'
    assert car_file.value(localization, 'gps_ekf') == 'false'
    with pytest.raises(ValueError, match="part 'ndt' is not one of auto, gps_ekf"):
        car_file.value(localization, 'ndt')


def test_a_part_not_allowed_is_refused():
    with pytest.raises(ValueError, match="slot follower: part 'pure_pursuit' is not one of "
                                         'mpc, other'):
        car_file.parse(file_with(FOLLOWER.format(part='pure_pursuit')))
    assert car_file.arguments(car_file.parse(file_with(FOLLOWER.format(
        part='mpc')))) == {'tracker': 'mpc'}


@pytest.mark.parametrize('lock', car_file.LOCKS)
def test_a_safety_lock_as_a_slot_is_refused(lock):
    with pytest.raises(ValueError, match=f'{lock} is a safety lock, never a slot'):
        car_file.parse(file_with(f"""  {lock}:
    part: 'off'
    allowed: ['off']
    switch: something
    launch: aav_safety/watchdog.launch.py
    topics: [/safety/x]
"""))


@pytest.mark.parametrize('switch', ['watchdog', 'geofence', 'stands', 'sensor_lock'])
def test_a_locks_switch_is_refused(switch):
    with pytest.raises(ValueError, match='belongs to a safety lock'):
        car_file.parse(file_with(f"""  quiet:
    part: 'false'
    allowed: ['false']
    switch: {switch}
    launch: aav_safety/watchdog.launch.py
    topics: [/safety/x]
"""))


@pytest.mark.parametrize('broken, why', [
    ('    stands: true\n', 'stands: true only on a real car'),
    ('    colour: red\n', 'unknown colour'),
    ('    ready_topic: /elsewhere\n', 'ready_topic /elsewhere is not one of its topics'),
])
def test_a_wrong_slot_is_refused(broken, why):
    with pytest.raises(ValueError, match=why):
        car_file.parse(file_with(FOLLOWER.format(part='mpc') + broken))


def test_a_virtual_car_names_each_parts_launch_file():
    with pytest.raises(ValueError, match='names its part launch file'):
        car_file.parse(file_with(FOLLOWER.format(part='mpc').replace(
            '    launch: aav_navigation/part_follower.launch.py\n', '')))


def test_two_slots_never_set_one_switch():
    with pytest.raises(ValueError, match='both set tracker:='):
        car_file.parse(file_with(FOLLOWER.format(part='mpc')
                                 + FOLLOWER.format(part='mpc').replace('follower',
                                                                       'second', 1)))


def test_a_file_with_no_slots_sets_nothing():
    car = car_file.parse("name: orin\ncolour: '#e6194b'\nkind: real\n")
    assert car['slots'] == {} and car_file.arguments(car) == {}


def test_typed_beats_car_file_beats_setup_beats_stack():
    # layered(): the first that gives one, highest first.
    assert car_file.layered('x', {'x': 'typed'}, {'x': 'file'}, fallback='f') == 'typed'
    assert car_file.layered('x', {'x': ''}, {'x': 'file'}, fallback='f') == 'file'
    assert car_file.layered('x', {}, {}, fallback='f') == 'f'
    # The car file over the set-up (setups.resolve), the hand over both.
    file = {'world': 'road'}
    assert setups.resolve('car', {}, car=file)['world'] == 'road'
    assert setups.resolve('car', {'world': 'test_lot'}, car=file)['world'] == 'test_lot'
    assert setups.resolve('car', {})['world'] == 'campus'
    # The car file over the stack (stacks.resolve), the hand over both.
    league = stacks.load()
    fallback = SIM_FALLBACK
    best = stacks.resolve(league, 'best', {}, fallback)
    assert best['tracker'] == 'mpc'     # the champion since 13 Dec
    filed = stacks.resolve(league, 'best', {}, fallback, car={'ndt_ekf': 'false'})
    assert filed['ndt_ekf'] == 'false'
    typed = stacks.resolve(league, 'best', {'ndt_ekf': 'true'}, fallback,
                           car={'ndt_ekf': 'false'})
    assert typed['ndt_ekf'] == 'true'
    # A level typed by hand is typed: it beats the car file for every switch it sets.
    level = stacks.resolve(league, 'best', {}, fallback, levels={'pose': 'ndt_ekf'},
                           car={'ndt_ekf': 'false'})
    assert level['ndt_ekf'] == 'true'


def test_a_switch_a_launch_doesnt_leave_to_the_file_is_refused():
    car_file.check_switches({'tracker': 'mpc'}, ('tracker', 'ndt_ekf'), 'x.launch.py')
    with pytest.raises(ValueError, match='radar:=, which x.launch.py does not take'):
        car_file.check_switches({'radar': 'true'}, ('tracker',), 'x.launch.py')


def test_the_log_line_names_each_part():
    assert car_file.describe(VIRTUAL) == ("car 'mpc-1' (virtual): follower mpc, "
                                          'gps real, imu sim, localization auto, lidar sim, '
                                          'radar sim, wheels sim, cameras sim')


# Physics and sensor parts, step 1: sensor components.
IMU_SLOT = """  imu:
    part: sim
    allowed: [sim, 'off']
    switch: imu_part
    launch: aav_sim_models/part_imu.launch.py
    topics: [/sensors/imu/data_raw]
    component: {component}
"""
GOOD = '{model: imu_yahboom, mount: imu_link, rate: 200, seed: 11}'


def imu_car(component=GOOD, kind='virtual'):
    return car_file.parse(file_with(IMU_SLOT.format(component=component), kind))


def test_the_real_car_file_parses_as_before():
    # G9: saved from today's car_file.py before step 1 (test/data/real_parsed.json).
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, 'data', 'real_parsed.json')) as f:
        saved = json.load(f)
    # The world block came later (the peer-to-peer world, 15 Dec): empty, so nothing changes.
    assert REAL['world'] == {'peers': [], 'accept': []}
    assert {k: v for k, v in REAL.items() if k != 'world'} == saved
    assert not any('component' in slot for slot in REAL['slots'].values())


def test_a_real_car_refuses_a_component():
    real = IMU_SLOT.format(component=GOOD).replace('part: sim', 'part: real').replace(
        "allowed: [sim, 'off']", 'allowed: [real]')
    with pytest.raises(ValueError, match="component: is a virtual sensor's"):
        car_file.parse(file_with(real, 'real'))


def test_the_virtual_imu_component_reads():
    component = VIRTUAL['slots']['imu']['component']
    assert component == {'model': 'imu_yahboom', 'mount': 'imu_link',
                         'mount_error': {'xyz': [0.0] * 3, 'rpy': [0.0] * 3},
                         'rate': 200.0, 'seed': 11, 'noise': {}}
    assert car_file.component_summary(component) == 'imu_yahboom, imu_link, 200 Hz, seed 11'
    assert car_file.component_summary(None) == ''
    assert VIRTUAL['slots']['gps']['component']['model'] == 'neo_m9n'
    assert 'imu' in car_file.KEEPER_SLOTS


@pytest.mark.parametrize('component, why', [
    ('[imu_yahboom]', 'component: a map'),
    ('{model: imu_yahboom, mount: imu_link, rate: 200, colour: red}', 'unknown colour'),
    ('{model: Imu-Yahboom, mount: imu_link, rate: 200}', "model 'Imu-Yahboom'"),
    ('{model: imu_yahboom, mount: lidar_link, rate: 200}', "vehicle.yaml's imu_link"),
    ('{model: imu_yahboom, mount: imu_link, rate: 0}', 'rate 0'),
    ('{model: imu_yahboom, mount: imu_link, rate: 200, seed: -1}', 'seed -1'),
    ('{model: imu_yahboom, mount: imu_link, rate: 200, mount_error: {xyz: [0, 0, 1]}}',
     'each at most 0.5'),
    ('{model: imu_yahboom, mount: imu_link, rate: 200, mount_error: {rpy: [0, 0]}}',
     'three numbers'),
    ('{model: imu_yahboom, mount: imu_link, rate: 200, noise: [1]}', 'noise is a map'),
])
def test_a_bad_component_is_refused(component, why):
    with pytest.raises(ValueError, match=why):
        imu_car(component)


def test_plain_ignores_the_components():
    assert car_file.sensor_params(VIRTUAL, 'plain') == {'sensor_noise': 'plain'}
    assert car_file.sensor_params(VIRTUAL, '') == {'sensor_noise': 'plain'}
    assert car_file.imu_relay_params(VIRTUAL, 'plain') == {}
    with pytest.raises(ValueError, match='sensor_noise:=loud'):
        car_file.sensor_params(VIRTUAL, 'loud')


def test_measured_takes_the_model_file_then_the_component_then_typed():
    model = sensor_models.imu_numbers(sensor_models.load('imu_yahboom'))
    params = car_file.sensor_params(VIRTUAL, 'measured')
    assert params['sensor_noise'] == 'measured'
    assert {k: params[f'imu_model.{k}'] for k in sensor_models.IMU_KEYS} == model
    assert (params['imu_rate'], params['imu_seed']) == (200.0, 11)
    assert params['imu_mount_error_xyz'] == [0.0] * 3
    overridden = imu_car('{model: imu_yahboom, mount: imu_link, rate: 100, seed: 3, '
                         'noise: {gyro_white: 0.01, accel_white: 0.02}, '
                         'mount_error: {xyz: [0, 0, -0.05], rpy: [0, 0.02, 0]}}')
    params = car_file.sensor_params(overridden, 'measured', {'gyro_white': 0.5})
    assert params['imu_model.gyro_white'] == 0.5          # typed wins
    assert params['imu_model.accel_white'] == 0.02        # then the component's
    assert params['imu_model.gyro_bias_walk'] == model['gyro_bias_walk']  # then the file's
    assert params['imu_mount_error_xyz'] == [0.0, 0.0, -0.05]
    assert (params['imu_rate'], params['imu_seed']) == (100.0, 3)
    relay = car_file.imu_relay_params(overridden, 'measured', {'gyro_white': 0.5})
    assert relay['model_file'].endswith('imu_yahboom.yaml')
    assert relay['model_rate'] == '100.0'
    assert relay['model_noise'] == '{accel_white: 0.02, gyro_white: 0.5}'


def test_measured_without_an_imu_or_its_component():
    off = car_file.parse(file_with(IMU_SLOT.format(component=GOOD).replace(
        'part: sim', "part: 'off'")))
    assert car_file.sensor_params(off, 'measured') == {'sensor_noise': 'measured'}
    assert car_file.imu_relay_params(off, 'measured') == {}
    bare = car_file.parse(file_with(IMU_SLOT.replace('    component: {component}\n', '')))
    with pytest.raises(ValueError, match='imu slot has no component'):
        car_file.sensor_params(bare, 'measured')
    unknown = imu_car('{model: imu_moon, mount: imu_link, rate: 200}')
    with pytest.raises(ValueError, match='imu_moon'):
        car_file.sensor_params(unknown, 'measured')
    bad_key = imu_car('{model: imu_yahboom, mount: imu_link, rate: 200, noise: {gyro: 1}}')
    with pytest.raises(ValueError, match='unknown gyro'):
        car_file.sensor_params(bad_key, 'measured')


def test_the_measured_record_is_kept_but_not_simulated():
    # T6.5: the file carries each axis's Allan numbers; the simulator takes IMU_KEYS only.
    model = sensor_models.load('imu_yahboom')
    record = model['measured']
    for part in ('noise_density', 'bias_instability', 'bias_walk'):
        assert set(record['intrinsic'][part]) == {'gx', 'gy', 'gz', 'ax', 'ay', 'az'}
    assert set(sensor_models.imu_numbers(model)) == set(sensor_models.IMU_KEYS)
    with pytest.raises(ValueError, match='unknown measured_x'):
        sensor_models.imu_numbers({'kind': 'imu', 'measured_x': 1.0})


def test_typed_imu_model_switches():
    assert car_file.typed_imu_model({'imu_model.gyro_white': '0.01', 'world': 'road',
                                     'imu_model.accel_white': ''}) == {'gyro_white': 0.01}
    with pytest.raises(ValueError, match='imu_model.gyro:= is not one'):
        car_file.typed_imu_model({'imu_model.gyro': '1'})
    with pytest.raises(ValueError, match='a number'):
        car_file.typed_imu_model({'imu_model.gyro_white': 'loud'})


GPS_SLOT = """  gps:
    part: {part}
    allowed: [real, world, 'off']
    switch: gps_part
    launch: aav_sim_models/part_gps.launch.py
    topics: [/sensors/gps/fix]
    component: {component}
"""
GPS_GOOD = '{model: zed_f9r, mount: gps_link, rate: 5, seed: 12}'


def gps_car(component=GPS_GOOD, part='real'):
    return car_file.parse(file_with(GPS_SLOT.format(component=component, part=part)))


def test_measured_gives_the_gps_its_model_then_the_component_then_typed():
    model = sensor_models.gps_numbers(sensor_models.load('neo_m9n'))
    params = car_file.sensor_params(VIRTUAL, 'measured')
    assert {k: params[f'gps_model.{k}'] for k in model} == model
    assert params['gps_model.sky_elevations'] == pytest.approx(
        [math.radians(25), math.radians(50)])
    assert (params['gps_rate'], params['gps_seed']) == (10.0, 12)
    assert params['gps_mount_error_xyz'] == [0.0] * 3
    overridden = gps_car('{model: zed_f9r, mount: gps_link, rate: 10, seed: 4, '
                         'noise: {white: 0.5, multipath: {rate: 0.2, size: [1, 3]}}, '
                         'mount_error: {xyz: [0.1, 0, 0]}}')
    params = car_file.sensor_params(overridden, 'measured', None, {'white': 0.7})
    assert params['gps_model.white'] == 0.7                # typed wins
    assert params['gps_model.multipath_rate'] == 0.2       # then the component's
    assert (params['gps_model.multipath_size_min'],
            params['gps_model.multipath_size_max']) == (1.0, 3.0)
    assert params['gps_model.drift_tau'] == model['drift_tau']   # then the file's
    assert (params['gps_rate'], params['gps_seed']) == (10.0, 4)
    assert params['gps_mount_error_xyz'] == [0.1, 0.0, 0.0]


def test_a_perfect_or_missing_gps_reads_no_component():
    for part in ('world', "'off'"):
        assert car_file.sensor_params(gps_car(part=part), 'measured') == {
            'sensor_noise': 'measured'}
    bare = car_file.parse(file_with(GPS_SLOT.replace('    component: {component}\n', '')
                                    .format(part='real')))
    with pytest.raises(ValueError, match='gps slot has no component'):
        car_file.sensor_params(bare, 'measured')
    with pytest.raises(ValueError, match='unknown colour'):
        car_file.sensor_params(gps_car('{model: zed_f9r, mount: gps_link, rate: 5, '
                                       'noise: {colour: 1}}'), 'measured')
    with pytest.raises(ValueError, match='gps_link'):
        gps_car('{model: zed_f9r, mount: imu_link, rate: 5}')


def test_typed_gps_model_switches():
    assert car_file.typed_gps_model({'gps_model.white': '0.4', 'gps_model.cov_gain': '',
                                     'imu_model.gyro_white': '1'}) == {'white': 0.4}
    with pytest.raises(ValueError, match='gps_model.drift:= is not one'):
        car_file.typed_gps_model({'gps_model.drift': '1'})
    with pytest.raises(ValueError, match='a number'):
        car_file.typed_gps_model({'gps_model.white': 'loud'})


def test_the_gps_model_file_is_marked_guess_and_reads():
    model = sensor_models.load('zed_f9r')
    assert model['kind'] == 'gps' and model['source'] == 'GUESS'
    n = sensor_models.gps_numbers(model)
    assert set(n) == set(sensor_models.GPS_KEYS) | {'sky_elevations'}
    assert (n['drift_sigma'], n['drift_tau']) == (1.0, 300.0)
    assert (n['multipath_enter'], n['multipath_leave']) == (0.5, 0.375)
    assert (n['dropout_enter'], n['dropout_leave']) == (0.75, 0.625)
    assert n['sky_azimuths'] == 8.0 and n['cov_gain'] == 4.0
    # Not given: a perfect GPS (no noise; a fraction of 2: never).
    bare = sensor_models.gps_numbers({'kind': 'gps'})
    assert bare['white'] == 0.0 and bare['dropout_enter'] == 2.0
    assert bare['sky_elevations'] == []
    for bad, why in (({'white': -1}, 'between 0 and'),
                     ({'multipath': {'leave': 0.9}}, 'multipath_leave above'),
                     ({'multipath': {'size': [9, 3]}}, 'size_min above'),
                     ({'multipath': {'size': 3}}, r'\[min, max\]'),
                     ({'sky': {'rays_az': 7.5}}, 'whole number'),
                     ({'sky': {'elevations_deg': [95]}}, 'degrees, 0 to 90'),
                     ({'sky': {'colour': 1}}, 'sky is'),
                     ({'wobble': 1}, 'unknown wobble')):
        with pytest.raises(ValueError, match=why):
            sensor_models.gps_numbers(model, bad)
    with pytest.raises(ValueError, match='not gps'):
        sensor_models.gps_numbers({'kind': 'imu'})


def test_the_imu_model_file_names_its_recording_and_reads():
    model = sensor_models.load('imu_yahboom')
    assert model['kind'] == 'imu' and 'nofilter-2h' in model['source']   # T6.5, 17 Dec
    numbers = sensor_models.imu_numbers(model)
    assert set(numbers) == set(sensor_models.IMU_KEYS)
    assert all(0.0 <= v <= sensor_models.MOST_IMU_NOISE for v in numbers.values())
    v = sensor_models.imu_variances(numbers, 200.0)
    assert v['gyro'] == pytest.approx(6.6e-05 ** 2 * 200 + 0.002 ** 2)
    with pytest.raises(ValueError, match='between 0 and'):
        sensor_models.imu_numbers(model, {'gyro_white': -1})
    with pytest.raises(ValueError, match='not imu'):
        sensor_models.imu_numbers({'kind': 'gps'})
    assert sensor_models.per_reading(0.01, 100.0) == pytest.approx(0.1)


def test_the_lidar_radar_and_wheels_are_slots_with_components():
    # RavenBody step 4: each a slot; none of them a keeper's.
    for name, model in (('lidar', 'vlp16'), ('radar', 'ti_iwr6843'),
                        ('wheels', 'wheel_encoder')):
        assert VIRTUAL['slots'][name]['component']['model'] == model
        assert name not in car_file.KEEPER_SLOTS
    assert car_file.value(VIRTUAL['slots']['lidar'], 'off') == 'false'
    # plain ignores them: the same one parameter as before.
    assert car_file.sensor_params(VIRTUAL, 'plain', counts_per_rev=8) == {
        'sensor_noise': 'plain'}


def test_measured_gives_the_lidar_radar_and_wheels_their_models():
    params = car_file.sensor_params(VIRTUAL, 'measured', counts_per_rev=8)
    assert params['lidar_component'] and params['radar_component']
    assert params['lidar_model.range_white'] == 0.03
    assert params['lidar_model.dropout_glancing_angle'] == pytest.approx(math.radians(75))
    assert params['radar_model.range_white'] == 0.05
    assert params['radar_model.dropout_base'] == 0.0
    assert (params['lidar_seed'], params['radar_seed'], params['wheels_seed']) == (13, 15, 14)
    assert params['wheels_model.counts_per_rev'] == 8.0
    assert params['wheels_model.window'] == 0.5
    # Without the count (a caller from before step 4): no body sensors at all.
    assert not any(k.startswith(('lidar_', 'radar_', 'wheels_'))
                   for k in car_file.sensor_params(VIRTUAL, 'measured'))


def test_a_noisier_lidar_and_ideal_wheels():
    # CUJ 2: a copy of virtual.yaml with the lidar's noise: {range_white: 0.06}.
    with open(car_file.default_path(cars.VIRTUAL)) as f:
        text = f.read()
    noisy = text.replace('noise: {}                    # e.g. {range_white: 0.06}',
                         'noise: {range_white: 0.06}   # e.g.')
    assert noisy != text
    car = car_file.parse(noisy)
    params = car_file.sensor_params(car, 'measured', counts_per_rev=8)
    assert params['lidar_model.range_white'] == 0.06
    ideal = car_file.parse(text.replace('part: sim                      # encoder steps',
                                        'part: ideal                    # encoder steps'))
    ideal_params = car_file.sensor_params(ideal, 'measured', counts_per_rev=8)
    assert 'wheels_component' not in ideal_params
    off = car_file.parse(text.replace("part: sim                      # Ravensim's roof",
                                      "part: 'off'                    # Ravensim's roof"))
    assert 'lidar_component' not in car_file.sensor_params(off, 'measured', counts_per_rev=8)


@pytest.mark.parametrize('broken, why', [
    ({'range_white': 2.0}, 'range_white'),
    ({'dropout': {'base': -0.1}}, 'dropout_base'),
    ({'dropout': {'colour': 1}}, 'dropout is'),
    ({'beams': 32}, 'unknown beams'),
])
def test_a_bad_lidar_model_is_refused(broken, why):
    model = sensor_models.load('vlp16')
    with pytest.raises(ValueError, match=why):
        sensor_models.ray_numbers(model, broken)


def test_the_new_model_files_are_marked_guess():
    for name in ('vlp16', 'ti_iwr6843', 'wheel_encoder'):
        assert sensor_models.load(name)['source'] == 'GUESS'
    with pytest.raises(ValueError, match='window'):
        sensor_models.wheels_numbers(sensor_models.load('wheel_encoder'), {'window': 0})
    with pytest.raises(ValueError, match='not wheels'):
        sensor_models.wheels_numbers(sensor_models.load('vlp16'))


def test_the_wheels_have_no_mount_error():
    with pytest.raises(ValueError, match='no mount_error'):
        car_file.check_component('wheels', {'model': 'wheel_encoder', 'mount': 'base_link',
                                            'rate': 50,
                                            'mount_error': {'xyz': [0.1, 0, 0]}})


def test_our_virtual_car_starts_from_its_vehicle_file():
    # RavenBody step 5: body and physics, the defaults when not given.
    assert VIRTUAL['body'] == {'vehicle': 'vehicle.yaml'}
    assert VIRTUAL['physics'] == 'car_model'
    bare = car_file.parse(file_with(''))
    assert (bare['body'], bare['physics']) == (VIRTUAL['body'], 'car_model')
    assert car_file.body_path(VIRTUAL, '/cars/virtual.yaml') is None


def test_the_real_car_refuses_a_body_and_physics():
    with open(car_file.default_path(cars.REAL)) as f:
        text = f.read()
    for extra in ('body: {vehicle: vehicle.yaml}\n', 'physics: car_model\n'):
        with pytest.raises(ValueError, match="a virtual vehicle's"):
            car_file.parse(text + extra)
    assert 'body' not in REAL and 'physics' not in REAL


@pytest.mark.parametrize('extra, why', [
    ('physics: rocket\n', 'physics'),
    ('physics: drone\n', 'body {urdf'),
    ('body: {urdf: robot.urdf}\n', 'car_model is our'),
    ('body: {urdf: robot.sdf}\nphysics: diff_drive\n', 'not a .urdf'),
    ('body: {vehicle: other.yaml}\n', 'only place'),
    ('body: {vehicle: vehicle.yaml, urdf: a.urdf}\n', 'body is'),
])
def test_a_wrong_body_or_physics_is_refused(extra, why):
    with pytest.raises(ValueError, match=why):
        car_file.parse(file_with('').replace('slots:\n', extra + 'slots:\n'))


def test_a_robot_names_its_urdf_from_its_own_folder():
    robot = car_file.parse(file_with('').replace(
        'slots:\n', 'body: {urdf: robots/rover.urdf}\nphysics: diff_drive\nslots:\n'))
    assert robot['physics'] == 'diff_drive'
    assert car_file.body_path(robot, '/home/me/cars/rover.yaml') == \
        '/home/me/cars/robots/rover.urdf'


def test_the_cameras_slot_gives_sim_cameras_their_rates_and_mount_errors():
    # RavenBody step 9: mount and rate only. Today's file: every camera at 10 Hz, none moved.
    car = car_file.parse(car_file_text())
    assert car_file.camera_args(car) == ['--camera-rate', 'front_left=10',
                                         '--camera-rate', 'front_right=10',
                                         '--camera-rate', 'rear=10']
    moved = car_file_text().replace(
        'mount_error: {}              # e.g.',
        'mount_error: {front_left: {rpy: [0, 0, 0.05]}}   # e.g.')
    car = car_file.parse(moved)
    assert car_file.camera_args(car)[-2:] == ['--camera-mount-error',
                                              'front_left=0,0,0,0,0,0.05']
    assert car_file.component_summary(car['slots']['cameras']['component']) == \
        'cameras, 10 Hz, mount error front_left'
    off = car_file.parse(car_file_text().replace(
        "    part: sim\n    allowed: [sim, real, 'off']     # real:",
        "    part: 'off'\n    allowed: [sim, real, 'off']     # real:"))
    assert car_file.camera_args(off) == []
    for bad in ({'rate': 500}, {'noise': {}}, {'mount_error': {'roof': {}}},
                {'mount_error': {'rear': {'xyz': [0, 0, 2]}}}):
        with pytest.raises(ValueError):
            car_file.check_camera_component(bad)
