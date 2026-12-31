#!/usr/bin/env python3
"""
Hide a person from a car: how much sooner does it know of them by another's eyes.

Demo 1 of docs/designs/2026-12-28_hints-between-vehicles.md. Two whole virtual cars on the
road world. A truck stands half on the sidewalk. Once the car drives towards it, somebody
appears behind the truck: the van, standing up the road, sees them; the car can't.

    pixi run -e ml hidden-person              # PASS or FAIL, and the seconds
    pixi run -e ml hidden-person --no-hints   # the same drive, the cars telling each other nothing
    pixi run -e ml hidden-person --watch      # and see it in a browser (the car's 3D view)
    pixi run -e ml hidden-person --hold       # leave both cars standing afterwards, to look

    y   3.5            ◁ van (30, 3.5) looks this way
        0    car ─────────────────────────────▶ goal (21, 0)
       -3.4            ▓▓▓ truck ▓▓▓  ☺ person (18, -3.6)

| It passes when | |
|---|---|
| the car is warned | at least 1 s before its own sensors find them |
| the warning is in the right place | within 1 m |
| its own eyes win | the warning goes within 2 s of the car seeing them itself |

A hint is shown only: it never moves or stops the car, so the two drives (with and without)
differ only as any two drives do. Needs the ml environment (the van's camera names them).
This computer only: private domains in 61-80, the world domain on LOCALHOST.

Subscribes  each car: /world/things, /localization/odom/global and /local, /vehicle/sim/truth
            the car: /world/warnings
Calls       /vehicle/sim/spawn_entity on both (simulation_interfaces/SpawnEntity)
"""

import argparse
from dataclasses import dataclass, field
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time

from _source_tree import ROOT
import virtual_cars as vc

MODELS = ROOT / 'ros/sim/aav_sim_models/models'
VIEWS = ROOT / 'ros/view/aav_web_views/dist'
TRUCK = (13.0, -3.4)            # its middle
TRUCK_SIZE = (6.0, 2.2, 2.5)
PERSON = (18.0, -3.6)
START, GOAL = (-12.0, 0.0, 0.0), (21.0, 0.0, 0.0)
VAN = (30.0, 3.5, math.atan2(PERSON[1] - 3.5, PERSON[0] - 30.0))
APPEARS_AT = -8.0               # the person appears once the car's x is past this
SOONER = 1.0                    # s
RIGHT_PLACE = 1.0               # m
EYES_WIN = 2.0                  # s
NEAR = 4.0                      # m: what is written in the log
SAME = 1.5                      # m: a thing this near the person is the person
EYES_CLOSED = 0.4               # s without its own sight of them: it can't see them
EYES_OPEN = 1.0                 # s its sight must have been back before a warning is a fault
FRESH = 0.3                     # s: seen now, not remembered
TRUCK_SDF = """<sdf version="1.9"><model name="truck"><static>true</static><link name="link">
<visual name="v"><pose>0 0 {half} 0 0 0</pose><geometry><box><size>{l} {w} {h}</size></box>
</geometry><material><diffuse>0.75 0.76 0.78 1</diffuse><ambient>0.75 0.76 0.78 1</ambient>
</material></visual><collision name="c"><pose>0 0 {half} 0 0 0</pose><geometry><box><size>{l} {w}
 {h}</size></box></geometry></collision></link></model></sdf>
"""


@dataclass
class Drive:
    """What happened, each time in s since the person appeared."""

    warned: float = None        # the car's first warning of them
    off_by: list = field(default_factory=list)   # m: each warning's distance from them
    warned_at: tuple = None     # where the car was
    van_saw: float = None
    saw: float = None           # the car's own sensors first found them
    saw_at: tuple = None
    last_sight: float = None    # the car's own newest sight of them
    seen_since: float = None    # when that sight began, or came back after a gap
    last_warned: float = None   # the last warning while the car could see them
    words: dict = None          # the first warning
    arrived: float = None
    log: list = field(default_factory=list)      # every warning and thing near them, as rows

    def sight(self, now):
        """Take the car's own sight of them, now."""
        if self.last_sight is None or now - self.last_sight > EYES_CLOSED:
            self.seen_since = now
        self.last_sight = now

    def eyes_closed(self, now):
        """Return whether its own sight had a gap just now: being told is then right."""
        return self.last_sight is not None and (
            now - self.last_sight > EYES_CLOSED or now - self.seen_since < EYES_OPEN)


def on_map(thing, own, on_the_map):
    """Return an odom thing's (x, y) on the map; own, on_the_map: the car's (x, y, yaw)."""
    turn = on_the_map[2] - own[2]
    dx, dy = thing[0] - own[0], thing[1] - own[1]
    return (on_the_map[0] + dx * math.cos(turn) - dy * math.sin(turn),
            on_the_map[1] + dx * math.sin(turn) + dy * math.cos(turn))


def hidden(car, truck=TRUCK, size=TRUCK_SIZE, person=PERSON):
    """Return whether the truck stands on the line from the car (x, y) to the person."""
    (x0, y0), (x1, y1) = car, person
    low, high = 0.0, 1.0
    for a, b, middle, half in ((x0, x1, truck[0], size[0] / 2), (y0, y1, truck[1], size[1] / 2)):
        if abs(b - a) < 1e-9:
            if abs(a - middle) > half:
                return False
            continue
        t = sorted(((middle - half - a) / (b - a), (middle + half - a) / (b - a)))
        low, high = max(low, t[0]), min(high, t[1])
    return low < high


def judge(drive, hints=True):
    """Return (passed, lines) for a drive."""
    lines = []

    def check(good, words):
        lines.append(('PASS  ' if good else 'FAIL  ') + words)
        return good

    if drive.saw is None:
        return check(False, "the car's own sensors never found the person: nothing to compare"), \
            lines
    if not hints:
        good = check(drive.warned is None, 'no hints asked for, no warning')
        lines.append(f'INFO  the car found them itself after {drive.saw:.1f} s')
        return good, lines
    if drive.warned is None:
        return check(False, 'the car was never warned'), lines
    sooner = drive.saw - drive.warned
    good = check(sooner >= SOONER, f'warned {sooner:.1f} s before its own sensors found them '
                                   f'(at least {SOONER:.0f})')
    middle = sorted(drive.off_by)[len(drive.off_by) // 2]
    good &= check(max(drive.off_by) <= RIGHT_PLACE,
                  f'the warning was {middle:.2f} m off, {max(drive.off_by):.2f} m at most '
                  f'(at most {RIGHT_PLACE:.0f})')
    after = drive.last_warned - drive.saw
    good &= check(after <= EYES_WIN, f'the last warning came {after:+.1f} s from the car seeing '
                                     f'them itself (at most {EYES_WIN:.0f})')
    return good, lines


def planar(msg):
    """Return an Odometry's (x, y, yaw)."""
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))


class Ear:
    """This program's node on one car's domain."""

    def __init__(self, car, drive):
        from aav_interfaces.msg import Body, Things, Warnings
        from nav_msgs.msg import Odometry
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data as best
        from simulation_interfaces.srv import SpawnEntity
        self.context, self.person_kind = Context(), Body.PERSON
        rclpy.init(context=self.context, domain_id=car.domain)
        self.node = rclpy.create_node('hidden_person_check', context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.first, self.drive, self.appeared = car.number == 1, drive, None
        self.own = self.map = self.truth = None
        sub = self.node.create_subscription
        sub(Odometry, '/localization/odom/local', lambda m: setattr(self, 'own', planar(m)), best)
        sub(Odometry, '/localization/odom/global', lambda m: setattr(self, 'map', planar(m)), best)
        sub(Odometry, '/vehicle/sim/truth', lambda m: setattr(self, 'truth', planar(m)), best)
        sub(Things, '/world/things', self.on_things, best)
        if self.first:
            sub(Warnings, '/world/warnings', self.on_warnings, 10)
        self.spawn = self.node.create_client(SpawnEntity, '/vehicle/sim/spawn_entity')
        self.request = SpawnEntity.Request

    def since(self):
        return None if self.appeared is None else time.monotonic() - self.appeared

    def note(self, what, number, kind, at, age, sigma, size):
        self.drive.log.append({
            't': round(self.since(), 2), 'what': what, 'number': number, 'kind': kind,
            'x': round(at[0], 2), 'y': round(at[1], 2), 'age': round(age, 2),
            'sigma': round(sigma, 2), 'size': [round(v, 2) for v in size],
            'car_x': None if self.truth is None else round(self.truth[0], 1)})

    def on_things(self, msg):
        if None in (self.own, self.map, self.appeared):
            return
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        for t in msg.things:
            seen = t.last_seen.sec + t.last_seen.nanosec * 1e-9
            at = on_map((t.x, t.y), self.own, self.map)
            off = math.dist(at, PERSON)
            if off < NEAR:
                self.note('car sees' if self.first else 'van sees', t.id, t.kind, at,
                          now - seen, sigma=t.position_sigma, size=(t.length, t.width))
            if now - seen > FRESH or off > SAME:
                continue
            if not self.first:
                if self.drive.van_saw is None:
                    self.drive.van_saw = self.since()
                continue
            self.drive.sight(self.since())
            if self.drive.saw is None:
                self.drive.saw, self.drive.saw_at = self.since(), self.truth[:2]

    def on_warnings(self, msg):
        if self.appeared is None:
            return
        for w in msg.warnings:
            at = (w.pose.position.x, w.pose.position.y)
            off = math.dist(at, PERSON)
            if off < NEAR:
                self.note('warned', w.number, w.kind, at, w.age, sigma=w.position_sigma,
                          size=(w.size.x, w.size.y))
            if w.kind != self.person_kind or off > 2 * SAME:
                continue
            d = self.drive
            d.off_by.append(off)
            # Its own list stalled (a busy computer): then it can't see them, and is told, and
            # for a moment after.
            if not d.eyes_closed(self.since()):
                d.last_warned = self.since()
            if d.warned is None:
                d.warned, d.warned_at = self.since(), self.truth[:2]
                d.words = {'kind': w.kind, 'trust': round(w.trust, 2), 'degree': w.degree,
                           'observers': list(w.observers)}

    def place(self, name, model, x, y, yaw=0.0):
        """Ask this car's Ravensim for a model; return the future."""
        r = self.request(name=name, uri=str(model))
        r.initial_pose.pose.position.x, r.initial_pose.pose.position.y = float(x), float(y)
        r.initial_pose.pose.orientation.z = math.sin(yaw / 2)
        r.initial_pose.pose.orientation.w = math.cos(yaw / 2)
        return self.spawn.call_async(r)


def spin(ears, seconds, done=lambda: False):
    end = time.monotonic() + seconds
    while time.monotonic() < end and not done():
        for ear in ears:
            ear.executor.spin_once(timeout_sec=0.01)
    return done()


def place_all(ears, *what):
    """Put the same model in every car's world; exit if one refuses."""
    for ear in ears:
        # A request can get lost while a busy computer's programs still find each other: ask
        # again. The first may have been heard after all: then the name is taken (101).
        for good in ((1,), (1, 101)):
            future = ear.place(*what)
            if spin(ears, 15.0, future.done):
                break
        if not future.done() or future.result().result.result not in good:
            raise RuntimeError(f'{what[0]}: a simulator did not take it')


def start(car, folder, extra):
    car_file = folder / f'{car.name}.yaml'
    car_file.write_text(vc.car_file_text(vc.CAR_FILE.read_text(), car))
    return subprocess.Popen(
        vc.command(car, car_file, 'road', True, extra), cwd=ROOT,
        env=dict(os.environ, ROS_DOMAIN_ID=str(car.domain)), start_new_session=True,
        stdout=(folder / f'{car.name}.log').open('w'), stderr=subprocess.STDOUT)


def wait_ready(car, folder, process):
    end = time.monotonic() + vc.STAGGER
    while time.monotonic() < end:
        if process.poll() is not None:
            raise RuntimeError(f'{car.name} stopped ({folder / f"{car.name}.log"})')
        if vc.ready((folder / f'{car.name}.log').read_text(errors='replace')):
            return
        time.sleep(1.0)
    raise RuntimeError(f'{car.name} not ready after {vc.STAGGER:.0f} s')


def free_port():
    """Return a port nobody listens on."""
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


def watch(car, folder):
    """Serve the car's 3D view (built by pixi run web-views), its own page beside the car's."""
    out, port = (folder / 'views.log').open('w'), free_port()
    print(f'hidden-person: watch it: http://127.0.0.1:{port}/views/')
    return subprocess.Popen(
        ['tools/ros.sh', '--local', 'ros2', 'run', 'aav_hud', 'aav_web', '--bind', '127.0.0.1',
         '--port', str(port), '--profile', 'virtual', '--views', str(VIEWS)], cwd=ROOT,
        env=dict(os.environ, ROS_DOMAIN_ID=str(car.domain)), start_new_session=True,
        stdout=out, stderr=subprocess.STDOUT)


def run(args, folder, processes):
    from aav_io_mux.domains import free_domain

    def free(domain):
        try:
            free_domain(domain, domain)
            return True
        except RuntimeError:
            return False

    # things_names: a thing that never moved is told only once a camera has named it.
    extra = [f'hints:={str(not args.no_hints).lower()}', 'things_names:=true', *args.launch]
    domains = vc.pick_domains(2, free)
    cars = [vc.Car(number=n, follower='mpc', domain=d, name=name, colour=vc.COLOURS[n - 1],
                   web_port=vc.WEB_PORT + n, esp32_port=vc.ESP32_PORT + n, start=at)
            for n, d, name, at in zip((1, 2), domains, ('car', 'van'), (START, VAN),
                                      strict=True)]
    for car in cars:
        print(f'hidden-person: the {car.name}: domain {car.domain}, '
              f'http://127.0.0.1:{car.web_port}, {folder / f"{car.name}.log"}')
        processes.append(start(car, folder, extra))
        wait_ready(car, folder, processes[-1])
    if args.watch:
        processes.append(watch(cars[0], folder))
    drive = Drive()
    ears = [Ear(car, drive) for car in cars]
    truck = folder / 'truck.sdf'
    truck.write_text(TRUCK_SDF.format(l=TRUCK_SIZE[0], w=TRUCK_SIZE[1], h=TRUCK_SIZE[2],
                                      half=TRUCK_SIZE[2] / 2))
    if not all(ear.spawn.wait_for_service(timeout_sec=20.0) for ear in ears):
        raise RuntimeError('no spawn service')
    place_all(ears, 'truck', truck, *TRUCK)
    goal = vc.start_sender(cars[0], GOAL, folder, 1)
    processes.append(goal)
    car = ears[0]
    if not spin(ears, 120.0, lambda: car.truth is not None and car.truth[0] > APPEARS_AT):
        raise RuntimeError(f'the car never set off ({folder / "car-goal.log"})')
    if not hidden(car.truth[:2]):
        raise RuntimeError(f'the car at {car.truth[:2]} could see them already')
    place_all(ears, 'person', MODELS / 'person/model.sdf', *PERSON, math.pi / 2)
    now = time.monotonic()
    for ear in ears:
        ear.appeared = now
    print(f'hidden-person: somebody stands behind the truck; the car is at x '
          f'{car.truth[0]:.1f}, {math.dist(car.truth[:2], PERSON):.0f} m away')
    spin(ears, 120.0, lambda: goal.poll() is not None)
    drive.arrived = car.since()
    spin(ears, 3.0)
    return drive


def main(argv=None):
    sys.stdout.reconfigure(line_buffering=True)
    parser = argparse.ArgumentParser(description=__doc__.strip().split('\n\n')[0])
    parser.add_argument('--no-hints', action='store_true', help='the cars tell each other nothing')
    parser.add_argument('--watch', action='store_true', help="the car's 3D view in a browser")
    parser.add_argument('--hold', action='store_true', help='leave both cars running (Ctrl-C)')
    parser.add_argument('--launch', action='append', default=[], metavar='NAME:=VALUE',
                        help='for both cars')
    args = parser.parse_args(argv)
    if args.watch and not (VIEWS / 'index.html').is_file():
        parser.error('--watch: build the views first: pixi run web-views')
    signal.signal(signal.SIGINT, vc.interrupted)
    signal.signal(signal.SIGTERM, vc.interrupted)
    folder = Path(tempfile.mkdtemp(prefix='aav-hidden-person-'))
    processes = []
    try:
        drive = run(args, folder, processes)
        (folder / 'near-them.jsonl').write_text(
            ''.join(json.dumps(row) + '\n' for row in drive.log))
        good, lines = judge(drive, not args.no_hints)
        if drive.van_saw is not None:
            print(f'INFO  the van saw them {drive.van_saw:.1f} s after they appeared')
        if drive.warned is not None:
            print(f'INFO  warned {drive.warned:.1f} s after they appeared, '
                  f'{math.dist(drive.warned_at, PERSON):.1f} m away: {json.dumps(drive.words)}')
        if drive.saw is not None:
            print(f'INFO  its own sensors found them {math.dist(drive.saw_at, PERSON):.1f} m away')
        print('\n'.join(lines))
        print(f'INFO  the drive took {drive.arrived:.1f} s from there '
              f'({(folder / "car-goal.log").read_text().strip().splitlines()[-1]})')
        print(f'{"PASS" if good else "FAIL"}  hidden-person (logs in {folder})')
        while args.hold:
            time.sleep(1.0)
        return 0 if good else 1
    except KeyboardInterrupt:
        print('hidden-person: stopping both cars')
        return 130
    except RuntimeError as e:
        print(f'FAIL  hidden-person: {e} (logs in {folder})')
        return 1
    finally:
        vc.stop(processes)


if __name__ == '__main__':
    sys.exit(main())
