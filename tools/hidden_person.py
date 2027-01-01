#!/usr/bin/env python3
"""
Hide a person from a car: how much sooner does it know of them by another's eyes.

Demo 1 of docs/designs/2026-12-28_hints-between-vehicles.md. Two whole virtual cars on the
road world. A truck stands half on the sidewalk. Once the car drives towards it, somebody
appears behind the truck: the van, standing up the road, sees them; the car can't.

    pixi run -e ml hidden-person              # PASS or FAIL, and the seconds
    pixi run -e ml hidden-person --no-hints   # the same drive, the cars telling each other nothing
    pixi run -e ml hidden-person --watch      # and see it in a browser (the car's 3D view)
    pixi run -e ml hidden-person --van-off 2  # the van is 2 m wrong about where it is
    pixi run -e ml hidden-person --late 1     # what it tells comes 1 s late
    pixi run -e ml hidden-person --false-one  # only the van sees them: nobody is there
    pixi run -e ml hidden-person --false-one --launch truth_pose:=true  # both know where they are
    pixi run -e ml hidden-person --hold       # leave both cars standing afterwards, to look

    y   3.5            ◁ van (30, 3.5) looks this way
        0    car ─────────────────────────────▶ goal (21, 0)
       -3.4            ▓▓▓ truck ▓▓▓  ☺ person (18, -3.6)

| It passes when | |
|---|---|
| the car is warned | at least 1 s before its own sensors find them |
| the warning is in the right place | within 1 m |
| its own eyes win | the warning goes within 2 s of the car seeing them itself |
| it doesn't fade | while the truck hides them: the car can't see that place |

With --van-off, --late and --false-one it measures and never judges. The van then talks on a
world domain of its own, and this program carries its words to the car: all of them moved
that far along the road, as if its GPS were wrong and it didn't know, or that much later. Or
the person stands in the van's world only. How long is the driver shown somebody who isn't there?
A warning fades where the car's lidar sees past its place, but only if both know well where
they are: with a plain GPS's 5 m of doubt they may stand where it didn't look.

A hint is shown only: it never moves or stops the car, so the two drives (with and without)
differ only as any two drives do. Needs the ml environment (the van's camera names them).
This computer only: private domains in 61-80, the world domain on LOCALHOST.

Subscribes  each car: /world/things, /localization/odom/global and /local, /vehicle/sim/truth
            the car: /world/warnings
Calls       /vehicle/sim/spawn_entity on both (simulation_interfaces/SpawnEntity)
"""

import argparse
from collections import deque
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
import threading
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
LOOKS = 15.0                    # m: past this x the truck hides the person's place no more
FAINT = 0.5                     # the car's lidar calls the place empty: this sure, or more
EYES_WIN = 2.0                  # s
NEAR = 4.0                      # m: what is written in the log
SAME = 1.5                      # m: a thing this near the person is the person
WORLD, VANS_WORLD = 101, 102    # the world domain, and the van's own when it is wrong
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
    shown_in_vain: list = field(default_factory=list)    # when, while the car could look there
    faded: list = field(default_factory=list)    # when it called the place empty
    faded_hidden: int = 0       # of those, while the truck hid the place
    faded_early: list = field(default_factory=list)   # while the real person was hidden
    faintest: float = None      # the least trust it was shown with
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
    good &= check(not drive.faded, 'it never faded: somebody was there' if not drive.faded else
                  f'the car called their place empty {len(drive.faded)} times')
    return good, lines


def measure(drive, off, false_one, late=0.0):
    """Return the lines for a drive with a van that is wrong."""
    if drive.warned is None:
        return ['INFO  the car was never warned']
    lines = [f'INFO  warned of somebody {min(drive.off_by):.1f} to {max(drive.off_by):.1f} m '
             'from the right place']
    vain = drive.shown_in_vain
    lasted = f'{vain[-1] - vain[0]:.1f} s' if vain else 'no time'
    if false_one:
        lines.append(f'INFO  nobody was there: shown for {lasted} with that place in plain view')
    else:
        lines.append(f'INFO  the van was {off:.1f} m off and {late:.1f} s late: shown for '
                     f'{lasted} with the real person in plain view')
        if drive.saw is not None:
            lines.append(f'INFO  still {drive.saw - drive.warned:.1f} s before its own sensors')
    if drive.faded and vain:
        lines.append(f'INFO  faded {drive.faded[0] - vain[0]:+.1f} s from the place coming into '
                     f'plain view; still shown, its trust {drive.faintest:.2f} at the least')
    else:
        lines.append('INFO  it never faded')
    if drive.faded_early and not false_one:
        lines.append(f'INFO  faded {drive.faded_early[-1] - drive.faded_early[0]:.1f} s too soon: '
                     'the real person was still hidden, and the van wrong about where')
    if drive.faded_hidden:
        lines.append(f'INFO  WRONG: faded {drive.faded_hidden} times while the truck hid '
                     'the place')
    return lines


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
        from vision_msgs.msg import Detection2DArray
        self.context, self.person_kind = Context(), Body.PERSON
        rclpy.init(context=self.context, domain_id=car.domain)
        self.node = rclpy.create_node('hidden_person_check', context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.van_off = 0.0
        self.first, self.drive, self.appeared = car.number == 1, drive, None
        self.own = self.map = self.truth = None
        self.pictures = 0       # its detector has answered this many: boxes, or none
        sub = self.node.create_subscription
        sub(Odometry, '/localization/odom/local', lambda m: setattr(self, 'own', planar(m)), best)
        sub(Odometry, '/localization/odom/global', lambda m: setattr(self, 'map', planar(m)), best)
        sub(Odometry, '/vehicle/sim/truth', lambda m: setattr(self, 'truth', planar(m)), best)
        sub(Things, '/world/things', self.on_things, best)
        sub(Detection2DArray, '/perception/detections', self.on_detections, best)
        if self.first:
            sub(Warnings, '/world/warnings', self.on_warnings, 10)
        self.spawn = self.node.create_client(SpawnEntity, '/vehicle/sim/spawn_entity')
        self.request = SpawnEntity.Request

    def on_detections(self, _):
        self.pictures += 1

    def since(self):
        return None if self.appeared is None else time.monotonic() - self.appeared

    def note(self, what, number, kind, at, age, sigma, size, **more):
        self.drive.log.append({
            't': round(self.since(), 2), 'what': what, 'number': number, 'kind': kind,
            'x': round(at[0], 2), 'y': round(at[1], 2), 'age': round(age, 2),
            'sigma': round(sigma, 2), 'size': [round(v, 2) for v in size],
            'car_x': None if self.truth is None else round(self.truth[0], 1),
            **{k: round(v, 2) for k, v in more.items()}})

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
            if off < NEAR + self.van_off:
                self.note('warned', w.number, w.kind, at, w.age, sigma=w.position_sigma,
                          size=(w.size.x, w.size.y), empty=w.empty, trust=w.trust)
            if w.kind != self.person_kind or off > 2 * SAME + self.van_off:
                continue
            d = self.drive
            d.off_by.append(off)
            d.faintest = min(w.trust, d.faintest or 1.0)
            if w.empty >= FAINT:
                d.faded.append(self.since())
                d.faded_hidden += hidden(self.truth[:2], person=at)
                if hidden(self.truth[:2]):
                    d.faded_early.append(self.since())
            if self.truth[0] > LOOKS and not d.eyes_closed(self.since()):
                d.shown_in_vain.append(self.since())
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


class Between:
    """Carries the van's words to the car's world domain, wrong or late; the car's unchanged."""

    def __init__(self, off, late):
        from aav_interfaces.msg import Hints, PeerInfo, WorldBodies
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        fast = QoSProfile(depth=64, reliability=ReliabilityPolicy.BEST_EFFORT)
        kept = QoSProfile(depth=64, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.off, self.late, self.waiting = off, late, deque()
        nodes = []
        for domain in (WORLD, VANS_WORLD):
            context = Context()
            rclpy.init(context=context, domain_id=domain)
            nodes.append(rclpy.create_node('hidden_person_between', context=context))
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(nodes[-1])
            threading.Thread(target=self.turn, args=(executor,), daemon=True).start()
        cars, vans = nodes
        for kind, topic, qos in ((Hints, '/world/hints', fast),
                                 (WorldBodies, '/world/bodies', fast),
                                 (PeerInfo, '/world/peers', kept)):
            to_car = cars.create_publisher(kind, topic, qos)
            to_van = vans.create_publisher(kind, topic, qos)
            vans.create_subscription(kind, topic, self.carry(to_car, self.wrong), qos)
            cars.create_subscription(kind, topic, self.carry(to_van, lambda m: m), qos)
        cars.create_timer(0.02, self.send)

    @staticmethod
    def turn(executor):
        while executor.context.ok():
            executor.spin_once(timeout_sec=0.1)

    def carry(self, out, change):
        def take(m):
            # Each domain hears what this program says there itself: not back again.
            if m.peer.endswith('/van') != (change == self.wrong):
                return
            if hasattr(m, 'hints') and change == self.wrong:
                self.waiting.append((time.monotonic(), out, change(m)))
            else:       # who is there, and the clock check's pings: never late
                out.publish(change(m))
        return take

    def wrong(self, m):
        for thing in [*getattr(m, 'hints', []), *getattr(m, 'bodies', [])]:
            thing.pose.position.x += self.off
        return m

    def send(self):
        while self.waiting and time.monotonic() - self.waiting[0][0] >= self.late:
            _, out, m = self.waiting.popleft()
            out.publish(m)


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

    wrong = bool(args.van_off or args.late)
    # things_names: a thing that never moved is told only once a camera has named it.
    extra = [f'hints:={str(not args.no_hints).lower()}', 'things_names:=true', *args.launch]
    domains = vc.pick_domains(2, free)
    cars = [vc.Car(number=n, follower='mpc', domain=d, name=name, colour=vc.COLOURS[n - 1],
                   web_port=vc.WEB_PORT + n, esp32_port=vc.ESP32_PORT + n, start=at)
            for n, d, name, at in zip((1, 2), domains, ('car', 'van'),
                                      (START, VAN),
                                      strict=True)]
    for car in cars:
        print(f'hidden-person: the {car.name}: domain {car.domain}, '
              f'http://127.0.0.1:{car.web_port}, {folder / f"{car.name}.log"}')
        own = [f'world_domain:={VANS_WORLD}'] if car.name == 'van' and wrong else []
        processes.append(start(car, folder, extra + own))
        wait_ready(car, folder, processes[-1])
    if wrong:
        Between(args.van_off, args.late)
    if args.watch:
        processes.append(watch(cars[0], folder))
    drive = Drive()
    ears = [Ear(car, drive) for car in cars]
    ears[0].van_off = abs(args.van_off)
    truck = folder / 'truck.sdf'
    truck.write_text(TRUCK_SDF.format(l=TRUCK_SIZE[0], w=TRUCK_SIZE[1], h=TRUCK_SIZE[2],
                                      half=TRUCK_SIZE[2] / 2))
    if not all(ear.spawn.wait_for_service(timeout_sec=20.0) for ear in ears):
        raise RuntimeError('no spawn service')
    place_all(ears, 'truck', truck, *TRUCK)
    # A van that names nobody tells nothing: that is its camera's fault, not the warning's.
    if not spin(ears, 30.0, lambda: ears[1].pictures > 0):
        raise RuntimeError("the van's detector answered no picture in 30 s, so it can name "
                           f'nobody ({folder / "van.log"})')
    goal = vc.start_sender(cars[0], GOAL, folder, 1)
    processes.append(goal)
    car = ears[0]
    if not spin(ears, 120.0, lambda: car.truth is not None and car.truth[0] > APPEARS_AT):
        raise RuntimeError(f'the car never set off ({folder / "car-goal.log"})')
    if not hidden(car.truth[:2]):
        raise RuntimeError(f'the car at {car.truth[:2]} could see them already')
    place_all(ears[1:] if args.false_one else ears, 'person', MODELS / 'person/model.sdf', *PERSON,
              math.pi / 2)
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
    parser.add_argument('--van-off', type=float, default=0.0, metavar='M',
                        help='the van is wrong about its place by M m (-5 to 5); only measures')
    parser.add_argument('--late', type=float, default=0.0, metavar='S',
                        help='what the van tells comes S s late (0 to 5); only measures')
    parser.add_argument('--false-one', action='store_true',
                        help='only the van sees the person: nobody is there; it only measures')
    parser.add_argument('--watch', action='store_true', help="the car's 3D view in a browser")
    parser.add_argument('--hold', action='store_true', help='leave both cars running (Ctrl-C)')
    parser.add_argument('--launch', action='append', default=[], metavar='NAME:=VALUE',
                        help='for both cars')
    args = parser.parse_args(argv)
    if not -5.0 <= args.van_off <= 5.0:
        parser.error('--van-off: -5 to 5 m')
    if not 0.0 <= args.late <= 5.0:
        parser.error('--late: 0 to 5 s')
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
        measured = args.van_off or args.late or args.false_one
        if measured:
            good, lines = True, measure(drive, args.van_off, args.false_one, args.late)
        else:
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
        word = 'DONE' if measured else 'PASS' if good else 'FAIL'
        print(f'{word}  hidden-person (logs in {folder})')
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
