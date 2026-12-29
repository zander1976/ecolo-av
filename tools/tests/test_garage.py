"""tools/garage.py (the Garage, step 2): the dropdowns, who may ask, start, change and stop."""

import http.client
import json
import os
import socket
import sys
import threading
import time

import garage as g
import pytest
import shared_sensors
import virtualcar as v


def test_a_car_with_nothing_given_shows_the_defaults():
    assert g.chosen([]) == {'world': 'campus', 'lidar': 'true', 'cameras': 'true',
                            'gps': 'real', 'imu': 'sim', 'radar': 'true',
                            'share': 'LOCALHOST'}


def test_a_change_keeps_what_else_was_given():
    args = g.arguments(['stack:=best', 'world:=road', 'cameras:=real', 'real_camera:=1'],
                       {'cameras': 'false', 'gps': 'world'})
    assert args == ['stack:=best', 'real_camera:=1', 'world:=road', 'cameras:=false',
                    'gps_part:=world']
    # And back: nothing but the world is left.
    assert g.arguments(args, {'cameras': 'true', 'gps': 'real'}) == [
        'stack:=best', 'real_camera:=1', 'world:=road']


def test_a_car_is_shared_with_the_network_only_when_picked():
    args = g.arguments([], {'share': 'SUBNET'})
    assert args == ['world:=campus', 'world_range:=SUBNET']
    assert v.first_command(args).count('world_range:=SUBNET') == 1
    assert 'world_range:=LOCALHOST' not in v.first_command(args)
    assert g.arguments(args, {'share': 'LOCALHOST'}) == ['world:=campus']


def test_what_is_shared_is_said_to_the_shared_world_only():
    for what in ('pad', 'camera', 'lidar', 'look'):
        assert '--local' in g.command(what, 'here')
        assert '--local' not in g.command(what, 'network')
    assert g.computer_name().isidentifier()
    assert f'__ns:=/world/controllers/{g.computer_name()}' in g.command('pad', 'here')
    assert f'computer:={g.computer_name()}' in g.command('camera', 'here')


def test_a_sensor_another_computer_shares():
    found = [('camera', 'lab_mac'), ('lidar', g.computer_name())]
    with pytest.raises(ValueError, match='not one of'):
        g.arguments([], {'cameras': 'from/lab_mac'})            # not there
    with pytest.raises(ValueError, match='not one of'):
        g.arguments([], {'lidar': 'from/lab_mac'}, found)       # there, but a camera
    with pytest.raises(ValueError, match='another computer'):
        g.arguments([], {'cameras': 'from/lab_mac'}, found)     # it would never arrive
    assert g.arguments([], {'cameras': 'from/lab_mac', 'share': 'SUBNET'}, found) == [
        'world:=campus', 'cameras:=from/lab_mac', 'world_range:=SUBNET']
    # This computer's own needs no network.
    mine = f'from/{g.computer_name()}'
    assert f'lidar:={mine}' in g.arguments([], {'lidar': mine}, found)


def test_only_a_sensors_own_topic_is_one():
    assert shared_sensors.shared([
        '/world/sensors/lab_mac/lidar/points', '/world/sensors/den/camera/image_raw/compressed',
        '/world/sensors/den/camera/image_raw', '/world/sensors/den/lidar/packets',
        '/world/bodies']) == [('camera', 'den'), ('lidar', 'lab_mac')]


def test_what_is_found_is_a_choice(tmp_path):
    garage = g.Garage(tmp_path)
    garage.shared['look'] = g.Shared('look', lambda what, how: [
        sys.executable, '-c', 'import time; print("[[\\"camera\\", \\"lab_mac\\"]]", '
        'flush=True); time.sleep(60)'])

    def cameras():
        return [v for c in garage.choices() if c['key'] == 'cameras' for v, _ in c['options']]
    assert 'from/lab_mac' not in cameras()
    garage.share('look', 'here')
    until(lambda: 'from/lab_mac' in cameras())
    garage.share('look', 'off')
    assert 'from/lab_mac' not in cameras()
    with pytest.raises(ValueError, match='no such thing'):
        garage.share('gps', 'here')


def test_one_program_at_a_time_and_none_after(tmp_path):
    seen = tmp_path / 'seen'

    def stand_in(what, how):
        return [sys.executable, '-c', 'import os, sys, time; '
                'open(sys.argv[1], "a").write(os.environ["ROS_DOMAIN_ID"] + "\\n"); '
                'time.sleep(60)',
                str(seen)]
    pad = g.Shared('pad', stand_in)
    assert pad.state()['how'] == 'off'
    pad.share('here')
    until(lambda: seen.exists() and seen.read_text() == '101\n')
    first = pad.process
    pad.share('network')
    assert first.poll() is not None and pad.state()['how'] == 'network'
    second = pad.process
    pad.share('off')
    assert second.poll() is not None and pad.state() == {'how': 'off', 'why': ''}
    with pytest.raises(ValueError, match='off, here or network'):
        pad.share('everywhere')
    # What it started goes too, even when it ignores the first asking: a camera is off.
    child = tmp_path / 'child'
    pad = g.Shared('camera', lambda what, how: [
        sys.executable, '-c', 'import signal, subprocess, sys; '
        'signal.signal(signal.SIGINT, signal.SIG_IGN); p = subprocess.Popen([sys.executable, '
        '"-c", "import time; time.sleep(60)"]); open(sys.argv[1], "w").write(str(p.pid)); '
        'signal.signal(signal.SIGINT, signal.SIG_DFL); p.wait()', str(child)])
    pad.share('here')
    until(lambda: child.exists() and child.read_text())
    time.sleep(0.3)
    pad.share('off')

    def alive(pid):
        try:
            os.kill(pid, 0)
        except ProcessLookupError:
            return False
        return True
    until(lambda: not alive(int(child.read_text())))
    # One that ends by itself says so.
    pad = g.Shared('pad', lambda what, how: [sys.executable, '-c', ''])
    pad.share('here')
    until(lambda: pad.state()['why'] != '')
    assert pad.state()['how'] == 'off'


def test_only_the_dropdowns_own_choices_are_taken():
    with pytest.raises(ValueError, match='not one of'):
        g.arguments([], {'cameras': 'true; rm -rf /'})
    with pytest.raises(ValueError, match='no such dropdown'):
        g.arguments([], {'launch-prefix': 'x'})
    # A world given by hand, a map's own file, stays when something else changes.
    kept = g.arguments(['world:=/maps/lot/a.sdf'], {'world': '/maps/lot/a.sdf', 'imu': 'off'})
    assert kept == ['world:=/maps/lot/a.sdf', 'imu_part:=off']


def test_the_choices_are_what_a_car_file_allows():
    """A dropdown can't offer a part the launch refuses."""
    slots = v.vc.yaml.safe_load(v.vc.CAR_FILE.read_text())['slots']
    for key in ('lidar', 'cameras', 'gps', 'imu', 'radar'):
        _, switch, options = g.CHOICES[key]
        slot = slots[key]
        values = slot.get('values', {})
        assert switch == slot['switch']
        assert {str(o) for o, _ in options} == {str(values.get(a, a)) for a in slot['allowed']}


JSON = {'Content-Type': 'application/json'}


def test_no_other_website_may_change_a_car():
    ours = {'Host': '127.0.0.1:8770', **JSON}
    assert g.allowed(ours, 8770) == ''
    assert g.allowed({**ours, 'Origin': 'http://localhost:8770'}, 8770) == ''
    assert g.allowed({**ours, 'Origin': 'https://example.com'}, 8770)
    assert g.allowed({**ours, 'Origin': 'null'}, 8770)
    assert g.allowed({**ours, 'Host': 'evil.example:8770'}, 8770)
    assert g.allowed({'Host': '127.0.0.1:8770', 'Content-Type': 'text/plain'}, 8770)


# A stand-in for virtualcar.py: holds its number and answers on its page, with no ROS.
PRETEND = """
import http.server, os, sys
sys.path.insert(0, {tools!r})
import virtualcar as v
from pathlib import Path
n, args = int(sys.argv[2]), sys.argv[3:]
if 'imu_part:=off' in args:
    sys.exit('virtualcar: pretend trouble')
held = v.claim(Path({folder!r}), n)
v.note(held, number=n, name=v.NAMES[n - 1], pid=os.getpid(), page={port} + n, args=args,
       domain=60 + n)
try:
    http.server.HTTPServer(('127.0.0.1', {port} + n),
                           http.server.SimpleHTTPRequestHandler).serve_forever()
except KeyboardInterrupt:
    pass
"""


@pytest.fixture
def cars(tmp_path, monkeypatch):
    """Return a Garage whose cars are stand-ins; every one is stopped after."""
    root = tmp_path / 'root'
    (root / 'tools').mkdir(parents=True)
    (root / 'tools/virtualcar.py').write_text(PRETEND.format(
        tools=str(g.ROOT / 'tools'), folder=str(tmp_path / 'cars'),
        port=20000 + os.getpid() % 20000))
    monkeypatch.setattr(g, 'ROOT', root)
    (tmp_path / 'cars').mkdir()
    garage = g.Garage(tmp_path / 'cars')
    yield garage
    for car in garage.cars():
        garage._stop(car['number'])


def until(true, within=15.0):
    end = time.monotonic() + within
    while time.monotonic() < end:
        if true():
            return
        time.sleep(0.05)
    raise AssertionError('not in time')


def states(garage):
    return {c['number']: c['state'] for c in garage.cars()}


def test_add_change_and_stop(cars):
    assert cars.cars() == []
    cars.add()
    until(lambda: states(cars) == {1: 'running'})
    cars.change(1, {'world': 'road', 'cameras': 'false'})
    with pytest.raises(ValueError, match='wait'):
        cars.stop(1)                       # one thing at a time
    until(lambda: states(cars) == {1: 'running'} and
          cars.cars()[0]['picks']['cameras'] == 'false')
    cars.add()                             # joins the first one's world
    until(lambda: states(cars) == {1: 'running', 2: 'running'})
    assert cars.cars()[1]['picks']['world'] == 'road'
    cars.stop(1)
    until(lambda: states(cars) == {2: 'running'})      # the other drives on


def test_a_car_that_will_not_start_says_why(cars):
    cars.add()
    until(lambda: states(cars) == {1: 'running'})
    cars.change(1, {'imu': 'off'})
    until(lambda: states(cars) == {1: 'stopped'})
    assert 'pretend trouble' in cars.cars()[0]['why']


def test_the_map_editor_starts_once_and_says_why_not(tmp_path):
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        port = s.getsockname()[1]
    starts = tmp_path / 'starts'
    serve = [sys.executable, '-c', 'import http.server, sys; open(sys.argv[2], "a").write("x"); '
             'http.server.HTTPServer(("127.0.0.1", int(sys.argv[1])), None).serve_forever()',
             str(port), str(starts)]
    editor = g.MapEditor(tmp_path / 'log', lambda: serve, port)
    assert editor.state() == {'state': 'off', 'why': '', 'port': port}
    try:
        editor.start()
        editor.start()
        end = time.monotonic() + 20.0
        while editor.state()['state'] == 'starting' and time.monotonic() < end:
            time.sleep(0.05)
        editor.start()
        assert editor.state()['state'] == 'on' and starts.read_text() == 'x'
    finally:
        editor.process.kill()
        editor.process.wait()
    broken = g.MapEditor(tmp_path / 'log', lambda: [sys.executable, '-c', 'exit("no cargo")'],
                         port)
    broken.start()
    broken.process.wait()
    assert broken.state() == {'state': 'off', 'why': 'no cargo', 'port': port}


def test_the_page_over_http(cars):
    server = g.Server(('127.0.0.1', 0), None)
    port = server.server_address[1]
    server.RequestHandlerClass, server.seen = g.handler(cars, port), 0.0
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def ask(method, path, body=None, headers=None):
        c = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
        c.request(method, path, body, headers or {})
        r = c.getresponse()
        return r.status, r.read()
    try:
        g_root, g.ROOT = g.ROOT, v.vc.ROOT      # the real page
        status, text = ask('GET', '/')
        g.ROOT = g_root
        assert status == 200 and b'The Garage' in text and b'/*AAV_CSS*/' not in text
        assert json.loads(ask('GET', '/api/cars')[1])['cars'] == []
        assert ask('POST', '/api/add', '{}', {**JSON, 'Origin': 'https://example.com'})[0] == 403
        assert ask('POST', '/api/stop', '{"car": 1}', JSON)[0] == 200     # none: nothing to do
        assert ask('POST', '/api/change', '{"car": 3, "picks": {}}', JSON)[0] == 409
        assert ask('POST', '/api/change', '{', JSON)[0] == 409
        assert json.loads(ask('GET', '/api/cars')[1])['shared']['camera']['how'] == 'off'
        assert ask('POST', '/api/share', '{"what": "pad", "how": "loud"}', JSON)[0] == 409
    finally:
        server.shutdown()
        server.server_close()


def test_the_drones_dropdowns_make_its_program():
    said = g.drone_command({})
    assert said[1:3] == ['--local', 'python3'] and said[4:] == ['drone', '--watch']
    assert g.drone_command({'driver': 'land', 'air': 'wind', 'watch': 'no'})[4:] == [
        'drone', '--land', '--wind', '4,0,0', '--gusts', '1']
    for wrong in ({'driver': 'car'}, {'colour': 'red'}):
        with pytest.raises(ValueError):
            g.drone_command(wrong)


def test_the_drone_flies_once_says_how_it_went_and_stops(tmp_path):
    program = ('import time\nprint("PASS: down" if {!r} else "up", flush=True)\n'
               'time.sleep(0 if {!r} else 60)')

    def pretend(picks):
        short = 'short' in picks
        return [sys.executable, '-c', program.format(short, short)]

    def until(state, said=''):
        end = time.monotonic() + 10
        while time.monotonic() < end:
            now = drone.state()
            if now['state'] == state and said in now['said']:
                return True
            time.sleep(0.05)
        return False

    drone = g.Drone(tmp_path / 'drone.log', pretend)
    assert drone.state()['state'] == 'down'
    drone.fly({'short': 'yes'})
    assert until('down', 'PASS: down')
    drone.fly({})
    assert until('flying', 'up')
    with pytest.raises(ValueError):
        drone.fly({})
    drone.stop()
    assert until('down')
    assert drone.state()['said'] == ''
