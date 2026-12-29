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

It is not part of any car: closing it stops none, and a car that it restarts keeps its
number, name and page. It quits by itself after 10 minutes with no car and nobody looking.
Virtual cars only: every car starts through tools/ros.sh --local. It has no ROS in it.
"""

import http.server
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import threading
import time

import virtualcar as vcar

PORT = 8770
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
}


def chosen(args):
    """Return each dropdown's value for a car started with `args`; the default if not given."""
    have = vcar.given(args)
    return {key: have.get(switch, options[0][0])
            for key, (_, switch, options) in CHOICES.items()}


def arguments(args, picks):
    """
    Return `args` with the dropdowns' `picks` in: the rest of what was given stays.

    A default is left out, so a car with nothing changed starts exactly as it always did.
    """
    switches = {switch for _, switch, _ in CHOICES.values()}
    out = [a for a in args if a.split(':=')[0] not in switches]
    now = chosen(args)
    for key, value in picks.items():
        if key not in CHOICES:
            raise ValueError(f'{key}: no such dropdown')
        _, switch, options = CHOICES[key]
        # A value given by hand that is no choice here (a map's own file) may stay as it is.
        if value not in [v for v, _ in options] and value != now[key]:
            raise ValueError(f'{key}: {value} is not one of its choices')
        now[key] = value
    for key, (_, switch, options) in CHOICES.items():
        # The world is always said: a next car else takes the first one's.
        if now[key] != options[0][0] or key == 'world':
            out.append(f'{switch}:={now[key]}')
    return out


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

    def change(self, number, picks):
        """Start car `number` again with `picks`; it keeps everything else it was given."""
        state = vcar.state_of(self.folder, number)
        if state is None:
            raise ValueError('that car is not running')
        args = arguments(state['args'], picks)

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
                    'most': vcar.vc.MOST, 'cars': garage.cars(),
                    'choices': [{'key': key, 'label': label, 'options': options}
                                for key, (label, _, options) in CHOICES.items()]}))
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
        if garage.cars() and any(c['state'] != 'stopped' for c in garage.cars()):
            server.seen = max(server.seen, time.monotonic() - QUIT_AFTER / 2)
        elif time.monotonic() - server.seen > QUIT_AFTER:
            return 0


if __name__ == '__main__':
    sys.exit(main())
