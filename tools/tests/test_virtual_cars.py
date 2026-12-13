"""tools/virtual_cars.py (the digital twin, step 5): domains, ports, car files, the command."""

import math
from pathlib import Path
import re
import signal
import sys

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import virtual_cars as vc  # noqa: E402, I100

ALLOWED = ['mppi_lag', 'mpc_lag_rs']


def test_domains_are_61_to_80_only_lowest_free_first():
    assert vc.pick_domains(2, lambda d: True) == [61, 62]
    assert vc.pick_domains(2, lambda d: d != 61) == [62, 63]
    assert vc.pick_domains(1, lambda d: True, taken={61, 62}) == [63]
    with pytest.raises(RuntimeError, match='61-80'):
        vc.pick_domains(2, lambda d: d == 80)
    with pytest.raises(ValueError, match='61-80'):
        vc.plan(['mppi_lag'], [42], ALLOWED)
    with pytest.raises(ValueError, match='61-80'):
        vc.plan(['mppi_lag'], [140], ALLOWED)


def test_each_car_its_own_name_colour_and_ports():
    cars = vc.plan(['mppi_lag', 'mpc_lag_rs', 'mppi_lag'], [61, 62, 63], ALLOWED)
    assert [c.name for c in cars] == ['mppi_lag-1', 'mpc_lag_rs-2', 'mppi_lag-3']
    assert [c.web_port for c in cars] == [8781, 8782, 8783]
    ports = [p for c in cars for p in (c.web_port, c.esp32_port)]
    assert len(set(ports)) == len(ports), 'every port unique'
    assert len({c.colour for c in cars}) == 3
    assert len({c.domain for c in cars}) == 3


def test_a_follower_the_car_file_does_not_allow_is_refused():
    with pytest.raises(ValueError, match='allows'):
        vc.plan(['stanley'], [61], ALLOWED)
    with pytest.raises(ValueError, match='at most'):
        vc.plan(['mppi_lag'] * 5, [61, 62, 63, 64, 65], ALLOWED)


def test_the_cars_start_side_by_side():
    cars = vc.plan(['mppi_lag', 'mpc_lag_rs'], [61, 62], ALLOWED, base=(10.0, 0.0, 0.0))
    assert cars[0].start is None, "the first keeps the world's own start"
    assert cars[1].start == pytest.approx((10.0, 5.0, 0.0))
    turned = vc.start_of((0.0, 0.0, math.pi / 2), 3, 5.0)
    assert turned == pytest.approx((-10.0, 0.0, math.pi / 2))


def test_each_car_gets_its_own_spot_along_the_goal():
    # 4 Dec: one goal for two cars, the second planned to the first's spot until it gave up.
    assert vc.goal_of((87.7, -72.6, 0.0), 1) == (87.7, -72.6, 0.0)
    assert vc.goal_of((87.7, -72.6, 0.0), 2) == pytest.approx((97.7, -72.6, 0.0))
    assert vc.goal_of((0.0, 0.0, math.pi / 2), 3) == pytest.approx((0.0, 20.0, math.pi / 2))


def test_every_car_runs_local_at_real_time_with_its_own_car_file():
    car = vc.plan(['mpc_lag_rs', 'mppi_lag'], [61, 62], ALLOWED, base=(0.0, 0.0, 0.0))[1]
    cmd = vc.command(car, '/tmp/x.yaml', 'campus', cameras=False, extra=['spot:=p4'])
    assert cmd[:2] == ['tools/ros.sh', '--local']
    for arg in ('setup:=car', 'car_file:=/tmp/x.yaml', 'world:=campus', 'web_port:=8782',
                'esp32_status_port:=8768', 'camera_lockstep:=false', 'real_time_factor:=1.0',
                'cameras:=false', 'spot:=p4', 'clock_hz:=200'):
        assert arg in cmd, arg
    assert 'cameras:=false' not in vc.command(car, 'x', 'campus', cameras=True, extra=[])
    text = vc.car_file_text(vc.CAR_FILE.read_text(), car)
    data = yaml.safe_load(text)
    assert (data['name'], data['colour'], data['kind']) == ('mppi_lag-2', car.colour, 'virtual')
    assert data['slots']['follower']['part'] == 'mppi_lag'
    assert data['slots']['follower']['allowed'] == ALLOWED


def test_the_task_runs_local():
    tasks = dict(re.findall(r'^([\w-]+) = \{ cmd = "([^"]*)"',
                            (vc.ROOT / 'pixi.toml').read_text(), re.M))
    assert tasks['virtualcars'].startswith('tools/ros.sh --local ')
    assert 'tools/virtual_cars.py' in tasks['virtualcars']


def test_a_goal_goes_to_each_car_once_through_its_sender():
    assert vc.parse_goal('87.7,-72.6') == (87.7, -72.6, 0.0)
    assert vc.parse_goal('1,2,0.5') == (1.0, 2.0, 0.5)
    with pytest.raises(ValueError):
        vc.parse_goal('1')
    cmd = vc.goal_command((87.7, -72.6, 0.0), others=1)
    assert cmd[1].endswith('tools/virtual_goal.py')
    assert cmd[2:] == ['87.7', '-72.6', '0.0', '--others', '1']
    # One goal is sent once and never again: no retry in once() (a route's goals are
    # sent again by its Tour, tests/test_campus_routes.py).
    text = (vc.ROOT / 'tools/virtual_goal.py').read_text()
    once = text[text.index('def once('):text.index('def drive_leg(')]
    assert once.count('send_goal_async') == 1
    assert 'while' not in once and 'for ' not in once


def test_loop_gives_each_car_a_route_and_its_own_start():
    import campus_routes
    routes = campus_routes.load()
    tours = vc.tours_for(4, routes)
    cars = vc.plan(['mppi_lag', 'mpc_lag_rs'] * 2, [61, 62, 63, 64], ALLOWED, base=None,
                   tours=tours)
    names = list(routes)
    assert [c.route for c in cars] == [names[n % len(names)] for n in range(4)]
    starts = [c.start for c in cars]
    assert all(s is not None for s in starts)
    for a in range(4):
        for b in range(a + 1, 4):
            gap = math.hypot(starts[a][0] - starts[b][0], starts[a][1] - starts[b][1])
            assert gap > 50.0, 'spread out over the campus'
    cmd = vc.command(cars[2], 'x.yaml', 'campus', cameras=False, extra=[])
    x, y, yaw = cars[2].start
    assert f'start_x:={x:.3f}' in cmd and f'start_yaw:={yaw:.4f}' in cmd
    sender = vc.route_command(cars[3], others=3)
    assert sender[1].endswith('tools/virtual_goal.py')
    assert sender[2:] == ['--route', cars[3].route, '--start-at', str(cars[3].start_at),
                          '--others', '3']


def test_loop_is_refused_with_a_goal_or_off_the_campus(capsys):
    for argv in (['mppi_lag', '--loop', '--goal', '1,2'],
                 ['mppi_lag', '--loop', '--world', 'road'],
                 ['mppi_lag', '--route', 'nowhere']):
        with pytest.raises(SystemExit) as e:
            vc.main(argv)
        assert 'virtualcars:' in str(e.value), argv


def test_each_cars_numbers_at_the_end(tmp_path):
    car = vc.plan(['mppi_lag'], [61], ALLOWED, tours=vc.tours_for(1, __import__(
        'campus_routes').load()))[0]
    (tmp_path / f'{car.name}-goal.log').write_text(
        'virtual_goal (domain 61): REACHED goal 2/9 (x) in 60 s\n'
        'virtual_goal (domain 61): LAP 1 of ring in 700 s: 9 reached, 0 skipped\n')
    (tmp_path / f'{car.name}.log').write_text('[behaviour-9] [INFO] [1] [behaviour]: '
                                              'WAIT: moving (cap 0.30 m/s, left 4.0 m)\n')
    line, = vc.report([car], tmp_path)
    assert f'{car.name} ({car.route}): 1 laps, 1 goals reached' in line
    assert 'waited 1 times' in line
    # The sender's lines of note, each once, as they come.
    offset = vc.say_new(car, tmp_path, 0)
    with (tmp_path / f'{car.name}-goal.log').open('a') as f:
        f.write('virtual_goal (domain 61): STUCK: moved under 1 m in 60 s\nvirtual_goal (dom')
    assert vc.say_new(car, tmp_path, offset) > offset


def test_a_goal_sender_waits_for_its_cars_nodes():
    # The domain check refuses a domain with any other node on it (4 Dec).
    assert not vc.launched('[INFO] [launch]: All log files can be found below /tmp\n')
    assert vc.launched('[INFO] [simulator-1]: process started with pid [123]\n')


def test_stop_waits_for_a_node_its_launch_left_behind():
    # A launch can end before its nodes (a DDS teardown that lingers): the car's whole
    # process group must be gone, or the node keeps the car's domain (4 Dec).
    import os
    import signal
    import subprocess
    import time
    leader = subprocess.Popen(
        [sys.executable, '-c',
         'import subprocess; print(subprocess.Popen(["sleep", "60"]).pid, flush=True)'],
        start_new_session=True, stdout=subprocess.PIPE, text=True)
    left = int(leader.stdout.readline())
    leader.wait()
    assert vc.group_alive(leader)
    handlers = signal.getsignal(signal.SIGINT), signal.getsignal(signal.SIGTERM)
    try:
        start = time.monotonic()
        vc.stop([leader])
        assert time.monotonic() - start < 5.0
    finally:
        signal.signal(signal.SIGINT, handlers[0])
        signal.signal(signal.SIGTERM, handlers[1])
        try:
            os.kill(left, signal.SIGKILL)
        except ProcessLookupError:
            pass
    assert not vc.group_alive(leader)


def test_each_car_starts_once_the_one_before_is_ready():
    # 5 Dec: four cars started at once were too slow to hear each other's announcements;
    # every output mux latched STOP and no car moved.
    assert not vc.ready('[boot_self_test-43] [INFO] [1.5] [boot_self_test]: READY\n'
                        '[output_mux-14] [INFO] [2.0] [output_mux]: WAIT - sim: unsure\n')
    assert vc.ready('[output_mux-14] [INFO] [9.0] [output_mux]: OPEN - sim: every source SIM\n')
    assert 60.0 <= vc.STAGGER <= 300.0


def test_each_car_its_own_gps_noise():
    # G4: car n's GPS seed is 12 + n, so two cars' own GPS noise differs.
    template = vc.CAR_FILE.read_text()
    cars = vc.plan(['mppi_lag', 'mpc_lag_rs'], [61, 62], ALLOWED)
    seeds = [yaml.safe_load(vc.car_file_text(template, car))['slots']['gps']['component']['seed']
             for car in cars]
    assert seeds == [13, 14]
    # Nothing else in the GPS component changes.
    gps = yaml.safe_load(template)['slots']['gps']['component']
    made = yaml.safe_load(vc.car_file_text(template, cars[0]))['slots']['gps']['component']
    assert {k: v for k, v in made.items() if k != 'seed'} == \
        {k: v for k, v in gps.items() if k != 'seed'}


def test_a_second_ctrl_c_cannot_cut_the_stop_short():
    before = signal.getsignal(signal.SIGINT), signal.getsignal(signal.SIGTERM)
    try:
        with pytest.raises(KeyboardInterrupt):
            vc.interrupted(signal.SIGINT, None)
        assert signal.getsignal(signal.SIGINT) == signal.SIG_IGN
        assert signal.getsignal(signal.SIGTERM) == signal.SIG_IGN
    finally:
        signal.signal(signal.SIGINT, before[0])
        signal.signal(signal.SIGTERM, before[1])
