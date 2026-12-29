"""tools/garage.py (the Garage, step 2): the dropdowns, who may ask, start, change and stop."""

import http.client
import json
import os
import threading
import time

import garage as g
import pytest
import virtualcar as v


def test_a_car_with_nothing_given_shows_the_defaults():
    assert g.chosen([]) == {'world': 'campus', 'lidar': 'true', 'cameras': 'true',
                            'gps': 'real', 'imu': 'sim', 'radar': 'true'}


def test_a_change_keeps_what_else_was_given():
    args = g.arguments(['stack:=best', 'world:=road', 'cameras:=real', 'real_camera:=1'],
                       {'cameras': 'false', 'gps': 'world'})
    assert args == ['stack:=best', 'real_camera:=1', 'world:=road', 'cameras:=false',
                    'gps_part:=world']
    # And back: nothing but the world is left.
    assert g.arguments(args, {'cameras': 'true', 'gps': 'real'}) == [
        'stack:=best', 'real_camera:=1', 'world:=road']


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
    finally:
        server.shutdown()
        server.server_close()
