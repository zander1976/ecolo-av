#!/usr/bin/env python3
"""
The Garage: every virtual car on this computer on one page, with dropdowns to change them.

`pixi run virtualcar` starts it and opens it; nobody types this one's name. The design:
docs/designs/2026-12-28_the-garage.md (step 2). It serves http://127.0.0.1:8770, to this
computer only, and:

| | |
|---|---|
| lists | the cars `tools/virtualcar.py` holds a number for (its locked files) |
| starts | another car, as `pixi run virtualcar` does |
| changes | a car's world and sensors: it stops the car and starts it again with them |
| stops | a car, by its own launch, never by name |
| shares | this computer's controller, camera or lidar, for virtual cars to pick (step 6) |
| flies | the virtual drone: its mission, or a landing on a marker (29 Dec) |
| finds | the cameras and lidars other computers share |
| opens | the map editor's page (map-edit-web, on port 8771), on this computer's own maps |

It is not part of any car: closing it stops none, and a car that it restarts keeps its
number, name and page. It quits by itself after 10 minutes with no car and nobody looking.
Virtual cars only: every car starts through tools/ros.sh --local. It has no ROS in it.
"""

import atexit
import http.server
import json
import os
from pathlib import Path
import re
import signal
import socket
import subprocess
import sys
import threading
import time

import virtualcar as vcar

PORT = 8770
EDITOR = 8771         # the map editor's page (map-edit-web's PORT)
ROOT = Path(__file__).resolve().parents[1]
LOOK = ROOT / 'firmware/spine/boards/esp32-umod/web'    # the AAV pages' one look
QUIT_AFTER = 600.0   # s with no car and no page open
STOP_WITHIN = 40.0   # s for a car's launch to end: SIGINT, then SIGTERM to its group

# Each dropdown: the switch of sim.launch.py it sets, and its choices as (value, words). The
# first is the default. `real` here is a real sensor plugged into this computer.
CHOICES = {
    'world': ('The world', 'world', (
        ('campus', 'the campus'), ('road', 'a road'), ('test_lot', 'a parking lot'))),
    'lidar': ('Lidar', 'lidar', (
        ('true', 'virtual'), ('real', 'REAL, plugged into this computer'), ('false', 'off'))),
    'cameras': ('Cameras', 'cameras', (
        ('true', 'virtual'), ('real', "REAL, this computer's camera"), ('false', 'off'))),
    'gps': ('GPS', 'gps_part', (
        ('real', 'virtual, as a real one'), ('world', 'virtual, perfect'),
        ('off', 'off'))),
    'imu': ('IMU', 'imu_part', (('sim', 'virtual'), ('off', 'off'))),
    'radar': ('Radar', 'radar', (('true', 'virtual'), ('false', 'off'))),
    'share': ('Who may see it, and join its world', 'world_range', (
        ('LOCALHOST', 'this computer only'), ('SUBNET', 'everyone on this network'))),
}

# How far something of this computer's is said on the shared world (domain 101), as
# tools/ros.sh's arguments: off, to this computer's cars, or to the whole network.
HOW = {'off': None, 'here': ['--local'], 'network': []}
# The dropdowns that may take a sensor another computer shares, as `from/<computer>`.
SHARED = {'cameras': 'camera', 'lidar': 'lidar'}
WORLD_DOMAIN = '101'

# The drone's dropdowns: what each choice adds to `tools/body_run.py drone`. The first is
# the default. It is virtual only: it runs on a domain of its own, and never moves a car.
DRONE = {
    'driver': ('Driver', (
        ('mission', 'its mission: up, 15 m ahead, down', []),
        ('land', 'land on the marker', ['--land']))),
    'air': ('The air', (
        ('still', 'still', []),
        ('wind', 'a wind of 4 m/s, with gusts', ['--wind', '4,0,0', '--gusts', '1']))),
    'watch': ('Watch it', (
        ('window', 'in the world window', ['--watch']),
        ('no', 'no window', []))),
}


def chosen(args):
    """Return each dropdown's value for a car started with `args`; the default if not given."""
    have = vcar.given(args)
    return {key: have.get(switch, options[0][0])
            for key, (_, switch, options) in CHOICES.items()}


def arguments(args, picks, found=()):
    """
    Return `args` with the dropdowns' `picks` in: the rest of what was given stays.

    A default is left out, so a car with nothing changed starts exactly as it always did.
    `found`: the shared sensors there are, as (sensor, computer).
    """
    switches = {switch for _, switch, _ in CHOICES.values()}
    out = [a for a in args if a.split(':=')[0] not in switches]
    now = chosen(args)
    for key, value in picks.items():
        if key not in CHOICES:
            raise ValueError(f'{key}: no such dropdown')
        _, switch, options = CHOICES[key]
        # A value given by hand that is no choice here (a map's own file) may stay as it is.
        known = [v for v, _ in options] + [
            f'from/{computer}' for sensor, computer in found if sensor == SHARED.get(key)]
        if value not in known and value != now[key]:
            raise ValueError(f'{key}: {value} is not one of its choices')
        now[key] = value
    for key in SHARED:
        away = now[key].startswith('from/') and now[key] != f'from/{computer_name()}'
        if away and now['share'] != 'SUBNET':
            raise ValueError(f'{now[key][5:]} is another computer: first let everyone on this '
                             'network see this car, or its sensor cannot reach it')
    for key, (_, switch, options) in CHOICES.items():
        # The world is always said: a next car else takes the first one's.
        if now[key] != options[0][0] or key == 'world':
            out.append(f'{switch}:={now[key]}')
    return out


def computer_name():
    """Return this computer's name as a part of a ROS name: letters, digits and _."""
    name = re.sub(r'\W', '_', socket.gethostname().split('.')[0], flags=re.ASCII)
    return name if name[:1].isalpha() else f'pc_{name}'


def command(what, how):
    """Return the program that says this computer's `what` to the shared world."""
    ros = [str(ROOT / 'tools/ros.sh'), *HOW[how]]
    if what == 'pad':
        return [*ros, 'ros2', 'run', 'joy', 'joy_node', '--ros-args',
                '-r', f'__ns:=/world/controllers/{computer_name()}',
                '--params-file', str(ROOT / 'ros/inputs/aav_teleop/config/joy.yaml')]
    if what == 'look':
        return [*ros, 'python3', str(ROOT / 'tools/shared_sensors.py')]
    return [*ros, 'ros2', 'launch', 'aav_sim_models', 'share_sensor.launch.py',
            f'computer:={computer_name()}', f'sensor:={what}']


class Shared:
    """One thing of this computer's on the shared world: how far, and its one program."""

    def __init__(self, what, command=command):
        self.what, self.how, self.process, self.command = what, 'off', None, command
        self.found = []     # `look` only: the last line it said
        self.lock = threading.Lock()
        atexit.register(self.share, 'off')

    def share(self, how):
        """Share it as `how` says (HOW), instead of how it was."""
        if how not in HOW:
            raise ValueError(f'{how}: off, here or network')
        with self.lock:
            if self.process and self.process.poll() is None:
                self._end()
            self.how, self.process, self.found = 'off', None, []
            if how == 'off':
                return
            looks = self.what == 'look'
            self.process = subprocess.Popen(
                self.command(self.what, how), cwd=ROOT, start_new_session=True,
                env={**os.environ, 'ROS_DOMAIN_ID': WORLD_DOMAIN}, stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE if looks else subprocess.DEVNULL,
                stderr=subprocess.DEVNULL, text=True)
            self.how = how
            if looks:
                threading.Thread(target=self._read, args=(self.process,), daemon=True).start()

    def _end(self):
        """
        Stop the program and all it started, a camera's driver too: SIGINT, then a kill.

        Its launch may end before what it started, so the kill goes to the whole group.
        """
        os.killpg(self.process.pid, signal.SIGINT)
        try:
            self.process.wait(8.0)
        except subprocess.TimeoutExpired:
            pass
        try:
            os.killpg(self.process.pid, signal.SIGKILL)
        except (ProcessLookupError, PermissionError):   # all gone (a Mac says the second)
            pass
        self.process.wait()

    def _read(self, process):
        for line in process.stdout:
            try:
                found = [(str(sensor), str(computer)) for sensor, computer in json.loads(line)]
            except ValueError:
                continue
            if process is self.process:
                self.found = found

    def state(self):
        """Return how it is shared now, and why not if its program ended by itself."""
        ended = self.process is not None and self.process.poll() is not None
        return {'how': 'off' if ended else self.how,
                'why': 'its program ended. Is it plugged in, and the workspace built?'
                if ended else ''}


def editor_command():
    """Return the program that serves the map editor; cargo builds it the first time."""
    return ['cargo', 'run', '--release', '-q', '--locked', '--manifest-path',
            str(ROOT / 'ros/bringup/aav_description/map-edit-web/Cargo.toml'), '--',
            '--repo', str(ROOT), '--port', str(EDITOR)]


class MapEditor:
    """
    The map editor's own program: started once, then left alone.

    It outlives the Garage, as somebody's unsaved edits are in it, and goes home by itself
    after two hours with nobody looking and nothing unsaved.
    """

    def __init__(self, log, command=editor_command, port=EDITOR):
        self.log, self.command, self.port, self.process = log, command, port, None
        self.lock = threading.Lock()

    def start(self):
        """Start it, unless it is there or on its way."""
        with self.lock:
            if self.state()['state'] in ('on', 'starting'):
                return
            with self.log.open('w') as out:
                self.process = subprocess.Popen(
                    self.command(), cwd=ROOT, start_new_session=True,
                    stdin=subprocess.DEVNULL, stdout=out, stderr=subprocess.STDOUT)

    def state(self):
        """Return whether it is off, starting or on, its port, and why it did not start."""
        why = ''
        if not vcar.port_free(self.port):
            state = 'on'
        elif self.process is None:
            state = 'off'
        elif self.process.poll() is None:
            state = 'starting'
        else:
            state = 'off'
            lines = [x for x in self.log.read_text(errors='replace').splitlines() if x.strip()]
            if self.process.returncode and lines:
                why = lines[-1][:300]
        return {'state': state, 'why': why, 'port': self.port}


def drone_command(picks):
    """Return the program that flies the drone as `picks` says; the defaults if not given."""
    for key in picks:
        if key not in DRONE:
            raise ValueError(f'{key}: no such dropdown')
    out = [str(ROOT / 'tools/ros.sh'), '--local', 'python3', str(ROOT / 'tools/body_run.py'),
           'drone']
    for key, (_, options) in DRONE.items():
        adds = {value: words for value, _, words in options}
        value = picks.get(key, options[0][0])
        if value not in adds:
            raise ValueError(f'{key}: {value} is not one of its choices')
        out += adds[value]
    return out


class Drone:
    """The one virtual drone: a flight at a time, and what it said last."""

    def __init__(self, log, command=drone_command):
        self.log, self.command = log, command
        self.process, self.picks = None, {}
        self.stopped = False
        self.lock = threading.Lock()
        atexit.register(self.stop)

    def flying(self):
        return self.process is not None and self.process.poll() is None

    def fly(self, picks):
        """Start a flight."""
        command = self.command(picks)
        with self.lock:
            if self.flying():
                raise ValueError('it is flying: stop it first')
            with self.log.open('w') as out:
                self.process = subprocess.Popen(
                    command, cwd=ROOT, start_new_session=True, stdin=subprocess.DEVNULL,
                    stdout=out, stderr=subprocess.STDOUT,
                    env={**os.environ, 'PYTHONUNBUFFERED': '1'})
            self.picks, self.stopped = dict(picks), False

    def stop(self):
        """Ask the flight to end, as Ctrl-C: it stops its own simulator, within a minute."""
        with self.lock:
            if self.flying() and not self.stopped:
                self.stopped = True
                os.killpg(self.process.pid, signal.SIGINT)

    def state(self):
        """Return what it does now, and its last words: PASS or FAIL, and why."""
        lines = []
        if self.process is not None:
            lines = [line.strip() for line in self.log.read_text(errors='replace').splitlines()
                     if line.strip()]
        flying = self.flying()
        said = '' if not lines or (self.stopped and not flying) else lines[-1][:300]
        return {'state': ('stopping' if self.stopped else 'flying') if flying else 'down',
                'said': said, 'picks': self.picks}


def allowed(headers, port):
    """
    Return why a request that changes something is refused, or '' when it is our own page's.

    Another website open in the same browser can send requests here too: its Origin is its
    own, and a name of its own that points at this computer shows in Host.
    """
    ours = {f'127.0.0.1:{port}', f'localhost:{port}'}
    if headers.get('Host') not in ours:
        return 'only from this computer'
    origin = headers.get('Origin')
    if origin is not None and origin.removeprefix('http://') not in ours:
        return "only from the Garage's own page"
    if not headers.get('Content-Type', '').startswith('application/json'):
        return 'JSON only'
    return ''


class Garage:
    """The cars on this computer, read from virtualcar's files, and what is done to them."""

    def __init__(self, folder):
        self.folder = folder
        self.shared = {what: Shared(what) for what in ('pad', 'camera', 'lidar', 'look')}
        self.editor = MapEditor(folder / 'map-editor.log')
        self.drone = Drone(folder / 'drone.log')
        self.busy = {}      # number: 'stopping', 'starting'
        self.said = {}      # number: why a car did not start
        self.lock = threading.Lock()

    def cars(self):
        """Return every car with a number, running or on its way."""
        out = []
        for number in range(1, vcar.vc.MOST + 1):
            state = vcar.state_of(self.folder, number)
            busy = self.busy.get(number, '')
            if state is None and not busy and number not in self.said:
                continue
            state = state or {'number': number, 'name': vcar.NAMES[number - 1]}
            args = state.get('args', [])
            word = busy or ('running' if state.get('pid') else 'stopped')
            if word == 'running' and vcar.port_free(state['page']):
                word = 'starting'     # its page answers once its programs run
            out.append({'number': number, 'name': state['name'], 'state': word,
                        'why': self.said.get(number, ''), 'domain': state.get('domain'),
                        'page': state.get('page'), 'picks': chosen(args),
                        'colour': vcar.vc.COLOURS[number - 1]})
        return out

    def _start(self, number, args):
        """Start car `number`, as its own session: it outlives the Garage."""
        log = self.folder / f'car-{number}.log'
        with log.open('w') as out:
            process = subprocess.Popen(
                [sys.executable, str(ROOT / 'tools/virtualcar.py'), '--number', str(number),
                 *args], cwd=ROOT, start_new_session=True, stdin=subprocess.DEVNULL,
                stdout=out, stderr=subprocess.STDOUT)
        end = time.monotonic() + 60.0
        while time.monotonic() < end:
            state = vcar.state_of(self.folder, number)
            if process.poll() is not None:
                lines = [line for line in log.read_text(errors='replace').splitlines()
                         if line.strip()]
                errors = [line for line in lines if 'Error' in line or 'virtualcar:' in line]
                self.said[number] = (errors or lines or ['it ended at once'])[-1][:300]
                return
            if state and state.get('pid') == process.pid and \
                    not vcar.port_free(state['page']):
                return
            time.sleep(0.5)

    def _stop(self, number):
        """Stop car `number` by its launch: SIGINT, as Ctrl-C; return True once it is gone."""
        state = vcar.state_of(self.folder, number)
        if state is None:
            return True
        pid = state['pid']
        end = time.monotonic() + STOP_WITHIN
        for sig in (signal.SIGINT, signal.SIGTERM):
            try:
                os.kill(pid, sig)
            except ProcessLookupError:
                return True
            until = min(end, time.monotonic() + STOP_WITHIN / 2)
            while time.monotonic() < until:
                if vcar.state_of(self.folder, number) is None:
                    return True
                time.sleep(0.2)
        return False

    def _do(self, number, word, work):
        """Run `work` beside the page, one thing at a time per car."""
        with self.lock:
            if number in self.busy:
                raise ValueError('it is changing already: wait a moment')
            self.busy[number] = word
            self.said.pop(number, None)

        def run():
            try:
                work()
            except Exception as e:   # said on the page, or the car would hang there
                self.said[number] = f'{type(e).__name__}: {e}'
            finally:
                self.busy.pop(number, None)
        threading.Thread(target=run, daemon=True).start()

    def add(self):
        """Start another car, in the first one's world."""
        free = [n for n in range(1, vcar.vc.MOST + 1)
                if vcar.state_of(self.folder, n) is None and n not in self.busy]
        if not free:
            raise ValueError(f'{vcar.vc.MOST} cars at most on one computer')
        running = [c for c in self.cars() if c['state'] in ('running', 'starting')]
        args = [f"world:={running[0]['picks']['world']}"] if running else []
        self._do(free[0], 'starting', lambda: self._start(free[0], args))

    def stop(self, number):
        def work():
            if not self._stop(number):
                raise RuntimeError('it did not stop: press Ctrl-C in its terminal')
        self._do(number, 'stopping', work)

    def share(self, what, how):
        """Share this computer's `what` (pad, camera, lidar), or look for others' (look)."""
        if what not in self.shared:
            raise ValueError(f'{what}: no such thing to share')
        self.shared[what].share(how)

    def choices(self):
        """Return the page's dropdowns, the shared sensors found among them."""
        found = self.shared['look'].found
        return [{'key': key, 'label': label, 'options': [*options, *(
                    (f'from/{computer}', f'REAL, on {computer}')
                    for sensor, computer in found if sensor == SHARED.get(key))]}
                for key, (label, _, options) in CHOICES.items()]

    def change(self, number, picks):
        """Start car `number` again with `picks`; it keeps everything else it was given."""
        state = vcar.state_of(self.folder, number)
        if state is None:
            raise ValueError('that car is not running')
        args = arguments(state['args'], picks, self.shared['look'].found)

        def work():
            if not self._stop(number):
                raise RuntimeError('it did not stop: press Ctrl-C in its terminal')
            self.busy[number] = 'starting'
            self._start(number, args)
        self._do(number, 'stopping', work)


def handler(garage, port):
    """Return the page's request handler."""
    class Page(http.server.BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, *args):
            pass

        def send(self, code, body, kind='application/json'):
            data = body if isinstance(body, bytes) else body.encode()
            self.send_response(code)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            self.server.seen = time.monotonic()
            if self.headers.get('Host') not in (f'127.0.0.1:{port}', f'localhost:{port}'):
                self.send(403, '{}')
            elif self.path == '/':
                self.send(200, page(), 'text/html; charset=utf-8')
            elif self.path == '/api/cars':
                self.send(200, json.dumps({
                    'most': vcar.vc.MOST, 'cars': garage.cars(), 'name': computer_name(),
                    'shared': {what: one.state() for what, one in garage.shared.items()},
                    'choices': garage.choices(), 'editor': garage.editor.state(),
                    'drone': {**garage.drone.state(), 'choices': [
                        {'key': key, 'label': label,
                         'options': [[value, words] for value, words, _ in options]}
                        for key, (label, options) in DRONE.items()]}}))
            else:
                self.send(404, '{}')

        def do_POST(self):
            self.server.seen = time.monotonic()
            why = allowed(self.headers, port)
            size = int(self.headers.get('Content-Length', 0))
            if why or size > 10_000:
                self.close_connection = True
                self.send(403, json.dumps({'why': why or 'too long'}))
                return
            try:
                asked = json.loads(self.rfile.read(size) or b'{}')
                if self.path == '/api/add':
                    garage.add()
                elif self.path == '/api/stop':
                    garage.stop(int(asked['car']))
                elif self.path == '/api/drone/fly':
                    garage.drone.fly(dict(asked['picks']))
                elif self.path == '/api/drone/stop':
                    garage.drone.stop()
                elif self.path == '/api/share':
                    garage.share(str(asked['what']), str(asked['how']))
                elif self.path == '/api/editor':
                    garage.editor.start()
                elif self.path == '/api/change':
                    garage.change(int(asked['car']), dict(asked['picks']))
                else:
                    self.send(404, '{}')
                    return
            except (ValueError, KeyError, TypeError) as e:
                self.send(409, json.dumps({'why': str(e)}))
                return
            self.send(200, '{}')
    return Page


def page():
    """Return the page: tools/garage.html with the AAV look put in."""
    text = (ROOT / 'tools/garage.html').read_text()
    return (text.replace('/*AAV_CSS*/', (LOOK / 'aav.css').read_text())
            .replace('<!--RAVEN-->', (LOOK / 'raven.svg').read_text()))


def running():
    """Return True when a Garage answers on this computer."""
    return not vcar.port_free(PORT)


class Server(http.server.ThreadingHTTPServer):
    """One Garage a computer: a second one can't take the port and ends."""

    daemon_threads = True
    allow_reuse_address = sys.platform != 'win32'
    address_family = socket.AF_INET


def main():
    # Told to end, it ends in order: the controller it shares stops with it.
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    folder = vcar.cars_folder()
    try:
        garage = Garage(folder)
        server = Server(('127.0.0.1', PORT), handler(garage, PORT))
    except OSError:
        return 0      # one runs already
    server.seen = time.monotonic()
    threading.Thread(target=server.serve_forever, daemon=True).start()
    while True:
        time.sleep(5.0)
        cars = [c for c in garage.cars() if c['state'] != 'stopped']
        shares = any(one.state()['how'] != 'off' for one in garage.shared.values())
        if cars or shares or garage.drone.flying():
            server.seen = max(server.seen, time.monotonic() - QUIT_AFTER / 2)
        elif time.monotonic() - server.seen > QUIT_AFTER:
            return 0


if __name__ == '__main__':
    sys.exit(main())
