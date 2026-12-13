#!/usr/bin/env python3
"""
Start virtual cars side by side: one whole car per follower (the digital twin, step 5).

Each car runs in its own ROS domain on this computer, all on one campus.

    pixi run virtualcars mppi_lag mpc_lag_rs              # two cars, the campus
    pixi run virtualcars mppi_lag mpc_lag_rs --no-cameras # no cameras: lighter
    pixi run virtualcars mppi_lag mpc_lag_rs spot:=p4     # name:=value goes to every car
    pixi run virtualcars mppi_lag mpc_lag_rs --goal 87.7,-72.6,-1.18  # a spot each, once
    pixi run virtualcars mppi_lag mpc_lag_rs --loop       # round the campus's routes
    pixi run virtualcars mppi_lag mpc_lag_rs --route north,ring  # these routes, in turn

Each car is `sim.launch.py setup:=car` with:

| | car 1 | car 2 | car n |
|---|---|---|---|
| ROS domain | the first free of 61-80 (`free_domain`) | the next free | ... |
| car file | `<follower>-1`, its own colour, its follower | `<follower>-2` | ... |
| GPS seed (its own noise) | 13 | 14 | 12 + n |
| web page | 127.0.0.1:8781 | 8782 | 8780 + n |
| ESP32 stand-in's page | 8767 | 8768 | 8766 + n |
| start | the world's start | `--gap` m (5) to the left of it | n - 1 gaps |
| goal (`--goal`) | the goal | 10 m on along its heading | n - 1 spots on |
| route (`--loop`) | the first route, its first start | the second route | the routes in turn |

Every car runs at real time with camera lockstep off (`real_time_factor:=1.0`,
`camera_lockstep:=false`: docs/designs/2026-12-03_digital-twin.md, section 2) and a 200 Hz
clock (`clock_hz:=200`; the single car keeps 1000), through
`tools/ros.sh --local`, so it never reaches a real car. Watch them with `pixi run world`:
it puts each car's body into the others' Ravensim. Ctrl-C stops every car (by its own
process group). Each car's log is in the folder it prints.

`--goal X,Y[,YAW]` (map frame) gives every car its own spot there once: the first the goal,
each next one 10 m on along YAW (one goal can't hold two cars), each when it is ready
(`tools/virtual_goal.py`: its frames, the sensor watchdog, the navigator, and the other cars'
bodies placed by `pixi run world`, for 5 s); each car's answer is printed and kept in
`<car>-goal.log`. Start the world sim once the cars print "started": a node on a car's
domain before its launch's check makes it refuse the domain.

`--loop` drives every car round a route of `tools/campus_routes.yaml` (`campus_routes.py`),
again and again until stopped: the routes in turn, each car starting on its route at
one of its goals (spread out, so they meet on the way), each next goal sent when the
last is reached, a failed one sent once more and then skipped (`virtual_goal.py
--route`). `--route A,B` picks the routes. Each sender's lines are printed as they come
(REACHED, FAIL, SKIP, LAP, STUCK); at the end, each car's laps, goals and waits.

Measured on an M4 Max (one car, standing): 6.3 cores with cameras and 3.8-4.0 without
on the 1 kHz clock (3 Dec); 2.8 cores and 3.5 GB with cameras, 1.5 cores and 2.3 GB with
--no-cameras on the 200 Hz one (4 Dec). Two cars with cameras and the world sim fit.
Four cars driving round the campus with --no-cameras (5 Dec, 15 min): 1.6 cores and 2.6 GB
each; with the world sim and the views 8.7 cores and 11.1 GB in all.
"""

import argparse
from dataclasses import dataclass
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import tempfile
import time

import campus_routes
import yaml

ROOT = Path(__file__).resolve().parents[1]
CAR_FILE = ROOT / 'ros/bringup/aav_description/config/cars/virtual.yaml'
FIRST, LAST = 61, 80          # the virtual cars' domains (design section 2)
WEB_PORT = 8780               # the single virtual car's page; car n gets 8780 + n
ESP32_PORT = 8766             # the ESP32 stand-in's page; car n gets 8766 + n
# /clock a second: every node on sim time wakes for each one, so 1000 (the single car's)
# cost a virtual car most of its CPU; 200 steps its timers (100 Hz at most) in 5 ms.
CLOCK_HZ = 200
MOST = 4                      # the design's limit: the laptop's CPU (Risks)
# Distinct colours (Sasha Trubetskoy's list), one per car, in order.
# Car n's GPS seed (its component's `seed`): 12 + n, so each car's own GPS noise is its own
# (the world-systems design, G4).
GPS_SEED = 12
COLOURS = ['#3cb44b', '#e6194b', '#4363d8', '#f58231', '#911eb4', '#42d4f4', '#f032e6',
           '#bfef45', '#469990', '#9a6324']


@dataclass(frozen=True)
class Car:
    """One virtual car to start."""

    number: int
    follower: str
    domain: int
    name: str
    colour: str
    web_port: int
    esp32_port: int
    start: tuple    # (x, y, yaw) or None: the world's own start
    route: str = ''  # with --loop: the route it drives round
    start_at: int = 0  # ... standing at this goal of it first


def pick_domains(count, free, taken=()):
    """Return `count` domains from 61-80, lowest first, each one `free(domain)` says is."""
    domains = []
    for domain in range(FIRST, LAST + 1):
        if len(domains) == count:
            break
        if domain not in taken and free(domain):
            domains.append(domain)
    if len(domains) < count:
        raise RuntimeError(f'only {len(domains)} free domains in {FIRST}-{LAST}, '
                           f'{count} cars asked for')
    return domains


GAP = 5.0    # m between the cars' starts, side by side
SPOT = 10.0  # m between the cars' goals, one behind the other along the goal's heading


def start_of(base, number, gap):
    """Return car `number`'s start: `base` for the first, then `gap` m to its left each."""
    if number == 1 or base is None:
        return None
    x, y, yaw = base
    side = gap * (number - 1)
    return (x - side * math.sin(yaw), y + side * math.cos(yaw), yaw)


def plan(followers, domains, allowed, base=None, gap=GAP, tours=None):
    """
    Return the cars: one per follower, each refused unless the car file allows it.

    `tours`: with --loop, (route, start) per car (`campus_routes.assign`); each car
    then starts standing at that goal of its route.
    """
    if not followers:
        raise ValueError('give at least one follower, such as mppi_lag mpc_lag_rs')
    if len(followers) > MOST:
        raise ValueError(f"at most {MOST} virtual cars on one laptop (the design's limit)")
    for follower in followers:
        if follower not in allowed:
            raise ValueError(f'{follower}: the car file allows {", ".join(allowed)}')
    cars = []
    for number, (follower, domain) in enumerate(zip(followers, domains, strict=True), 1):
        if not FIRST <= domain <= LAST:
            raise ValueError(f'domain {domain}: a virtual car only uses {FIRST}-{LAST}')
        start, route, start_at = start_of(base, number, gap), '', 0
        if tours:
            (route, start_at), start = tours[number - 1]
        cars.append(Car(number=number, follower=follower, domain=domain,
                        name=f'{follower}-{number}', colour=COLOURS[number - 1],
                        web_port=WEB_PORT + number, esp32_port=ESP32_PORT + number,
                        start=start, route=route, start_at=start_at))
    return cars


def tours_for(count, routes, names=None):
    """Return (route, start, its pose) for each of `count` cars (`campus_routes.assign`)."""
    return [((name, k), campus_routes.start_pose(routes[name], k))
            for name, k in campus_routes.assign(count, routes, names)]


def car_file_text(template, car):
    """
    Return the car's own car file: the virtual one with its name, colour and follower.

    Its GPS component's seed is GPS_SEED + its number, so no two cars' GPS noise is the
    same (the same run seed and slot would give every car the same stream).
    """
    data = yaml.safe_load(template)
    data['name'] = car.name
    data['colour'] = car.colour
    data['slots']['follower']['part'] = car.follower
    data['slots']['gps']['component']['seed'] = GPS_SEED + car.number
    head = (f'# {car.name}: made by tools/virtual_cars.py from {CAR_FILE.name} '
            f'(domain {car.domain}).\n')
    return head + yaml.safe_dump(data, sort_keys=False)


def command(car, car_file, world, cameras, extra):
    """Return the command that starts one car, through tools/ros.sh --local."""
    cmd = ['tools/ros.sh', '--local', 'ros2', 'launch', 'aav_bringup', 'sim.launch.py',
           'setup:=car', f'car_file:={car_file}', f'world:={world}',
           f'web_port:={car.web_port}', f'esp32_status_port:={car.esp32_port}',
           'camera_lockstep:=false', 'real_time_factor:=1.0', f'clock_hz:={CLOCK_HZ}']
    if not cameras:
        cmd += ['cameras:=false', 'perception:=false']
    if car.start is not None:
        x, y, yaw = car.start
        cmd += [f'start_x:={x:.3f}', f'start_y:={y:.3f}', f'start_yaw:={yaw:.4f}']
    return cmd + list(extra)


def parse_goal(text):
    """Return the goal (x, y, yaw) from 'X,Y' or 'X,Y,YAW' (m, m, rad; map frame)."""
    parts = [float(p) for p in text.split(',')]
    if len(parts) not in (2, 3):
        raise ValueError(f'--goal {text}: give X,Y or X,Y,YAW')
    return (parts[0], parts[1], parts[2] if len(parts) == 3 else 0.0)


def goal_of(goal, number, spot=SPOT):
    """
    Return car `number`'s own goal: `goal` for the first, then `spot` m on along its heading.

    One goal for every car can't be reached by all: the first parks on it, and the next
    planned to it until it gave up (4 Dec: MPPI, "no path (207)" for a minute). So each
    car gets its own spot, one behind the other on the same road.
    """
    x, y, yaw = goal
    on = spot * (number - 1)
    return (x + on * math.cos(yaw), y + on * math.sin(yaw), yaw)


def goal_command(goal, others=0):
    """
    Return the command that gives one car (its domain in the environment) the goal once.

    `others`: the other cars' bodies it waits to see placed (the world sim's) first.
    """
    x, y, yaw = goal
    return [sys.executable, str(ROOT / 'tools/virtual_goal.py'), f'{x}', f'{y}', f'{yaw}',
            '--others', str(others)]


def route_command(car, others=0):
    """Return the command that drives one car round its route until stopped."""
    return [sys.executable, str(ROOT / 'tools/virtual_goal.py'), '--route', car.route,
            '--start-at', str(car.start_at), '--others', str(others)]


# virtual_goal.py's exit code: the car's output mux latched STOP before its first goal.
LATCHED = 3

# s: the most a car waits for the one before it to be ready. Four cars started at once
# (5 Dec): discovery on this computer lagged, each output mux latched STOP ("its
# announcement not heard yet") and no car moved. One at a time, each is ready first; the
# goals (and twin-demo's world sim) only once the last is.
STAGGER = 150.0


def ready(log_text):
    """
    Return True once a car's output mux has opened: every source SIM, settled.

    Not the boot self test's READY: it said so 8 s after a launch, before the sensors.
    """
    return re.search(r'\[output_mux\]: OPEN - ', log_text) is not None


def launched(log_text):
    """
    Return True once a car's launch has passed its domain check and started its nodes.

    The check (car_on) refuses a domain where any other node runs: a goal sender started
    beside the launch made both cars refuse their domains (4 Dec). So is the world sim.
    """
    return 'process started with pid' in log_text


def start_sender(car, goal, folder, others):
    """
    Start the car's goal sender (virtual_goal.py) on its domain; return the process.

    `goal`: the one goal (x, y, yaw), or None: round the car's route.
    """
    out = (folder / f'{car.name}-goal.log').open('w')
    env = dict(os.environ, ROS_DOMAIN_ID=str(car.domain))
    if goal is None:
        what, cmd = f'round {car.route}', route_command(car, others)
    else:
        what, cmd = f'the goal {goal[:2]}', goal_command(goal, others)
    print(f'virtualcars: {car.name} started; it drives {what} once it is ready ({out.name})')
    return subprocess.Popen(cmd, cwd=ROOT, env=env, start_new_session=True,
                            stdout=out, stderr=subprocess.STDOUT)


def report(cars, folder):
    """Each car's numbers from its logs (`campus_routes.summary`), one line each."""
    lines = []
    for car in cars:
        goal_log, car_log = folder / f'{car.name}-goal.log', folder / f'{car.name}.log'
        n = campus_routes.summary(
            goal_log.read_text(errors='replace') if goal_log.exists() else '',
            car_log.read_text(errors='replace') if car_log.exists() else '')
        lines.append(f'virtualcars: {car.name} ({car.route or "one goal"}): {n["laps"]} laps, '
                     f'{n["reached"]} goals reached, {n["failed"]} failed, {n["skipped"]} '
                     f'skipped, stuck {n["stuck"]} times, waited {n["waits"]} times')
    return lines


def world_start(world, extra):
    """Return the world's own start (x, y, yaw), as sim.launch.py picks it; None if unknown."""
    sys.path.insert(0, str(ROOT / 'ros/sim/aav_sim_models'))
    from aav_sim_models import worlds
    given = dict(a.split(':=', 1) for a in extra)
    if 'start_x' in given or 'start_y' in given:
        return (float(given.get('start_x', 0.0)), float(given.get('start_y', 0.0)),
                float(given.get('start_yaw', 0.0)))
    if world != worlds.CAMPUS:
        return (0.0, 0.0, 0.0)
    place = ROOT / worlds.CAMPUS_PLACE
    if not place.exists():
        return None
    # The car's set-up's spot (setups.py), unless one is given.
    spot = given.get('spot', 'edc')
    return worlds.campus_spot(spot, place.read_text())


def interrupted(signum, frame):
    """
    Start the stop once: ignore every later Ctrl-C or SIGTERM, then raise KeyboardInterrupt.

    One Ctrl-C often arrives twice: from the terminal and again from pixi, which passes it
    on. Ignored only inside stop(), the second one could land first and kill this program
    while its cars, each in its own session, kept running (13 Dec).
    """
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    raise KeyboardInterrupt


def stop(processes):
    """
    Stop every car by its own process group: SIGINT, then SIGTERM, then SIGKILL.

    A second Ctrl-C or a SIGTERM while it stops is ignored: each car is in its own session,
    so this program dying first would leave the cars running.
    """
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    for sig, wait in ((signal.SIGINT, 20.0), (signal.SIGTERM, 5.0), (signal.SIGKILL, 2.0)):
        alive = [p for p in processes if group_alive(p)]
        if not alive:
            return
        for p in alive:
            try:
                os.killpg(p.pid, sig)
            except (ProcessLookupError, PermissionError):
                pass
        end = time.monotonic() + wait
        while time.monotonic() < end and any(group_alive(p) for p in alive):
            time.sleep(0.2)


def group_alive(process):
    """
    Whether anything in the process's group still runs: the launch, or a node it started.

    A launch can end before its nodes do; a node left behind holds the car's domain.
    """
    process.poll()  # reap the leader, so a finished launch doesn't count
    try:
        os.killpg(process.pid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def main(argv=None):
    # A line at a time, also into a pipe or a file: its progress is read as it runs.
    sys.stdout.reconfigure(line_buffering=True)
    parser = argparse.ArgumentParser(description=__doc__.strip().split('\n\n')[0],
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('followers', nargs='+',
                        help='one per car: a follower the car file allows (mppi_lag, mpc_lag_rs)'
                             '; name:=value goes to every car')
    parser.add_argument('--world', default='campus', help='the world (campus)')
    parser.add_argument('--no-cameras', action='store_true',
                        help='no cameras (and no detector): about a third less CPU')
    parser.add_argument('--gap', type=float, default=GAP,
                        help="m between the cars' starts, to the left (5)")
    parser.add_argument('--goal', type=parse_goal, metavar='X,Y[,YAW]',
                        help='the goal (map frame): the first car to it, each next 10 m on '
                             'along YAW; each once, when it is ready')
    parser.add_argument('--loop', action='store_true',
                        help='each car round a route of tools/campus_routes.yaml, again and '
                             'again until stopped, the routes in turn')
    parser.add_argument('--route', metavar='NAME[,NAME]',
                        help='with --loop (or alone): these routes, in turn')
    # Followers, options and name:=value in any order.
    args = parser.parse_intermixed_args(argv)

    # Ctrl-C and SIGTERM (a terminal closing, a test's runner) stop the cars the same way.
    signal.signal(signal.SIGINT, interrupted)
    signal.signal(signal.SIGTERM, interrupted)
    extra = [f for f in args.followers if ':=' in f]
    followers = [f for f in args.followers if ':=' not in f]
    template = CAR_FILE.read_text()
    allowed = yaml.safe_load(template)['slots']['follower']['allowed']

    loop = args.loop or bool(args.route)
    tours = None
    try:
        # Refused before any domain is looked at.
        plan(followers, list(range(FIRST, FIRST + len(followers))), allowed)
        if loop:
            if args.goal:
                raise ValueError('--goal or --loop, not both')
            if args.world != 'campus':
                raise ValueError('--loop: the routes are on the campus (--world campus)')
            names = args.route.split(',') if args.route else None
            tours = tours_for(len(followers), campus_routes.load(), names)
    except ValueError as e:
        sys.exit(f'virtualcars: {e}')
    from aav_io_mux.domains import free_domain

    def free(domain):
        try:
            free_domain(domain, domain)
            return True
        except RuntimeError:
            return False

    try:
        print(f'virtualcars: looking for {len(followers)} free domains in {FIRST}-{LAST}...')
        domains = pick_domains(len(followers), free)
        cars = plan(followers, domains, allowed, world_start(args.world, extra), args.gap,
                    tours)
    except (ValueError, RuntimeError) as e:
        sys.exit(f'virtualcars: {e}')

    folder = Path(tempfile.mkdtemp(prefix='aav-virtualcars-'))
    processes, senders = [], {}
    try:
        for car in cars:
            where = 'the start' if car.start is None else \
                f'x {car.start[0]:.1f} y {car.start[1]:.1f}'
            if car.route:
                where += f', route {car.route} from its goal {car.start_at + 1}'
            print(f'virtualcars: {car.name} on domain {car.domain}, {car.colour}, '
                  f'http://127.0.0.1:{car.web_port}, at {where}; '
                  f'log {folder / f"{car.name}.log"}')
        print('virtualcars: each car starts once the one before is ready (at most '
              f'{STAGGER:.0f} s); watch them with pixi run world once each has started; '
              'Ctrl-C stops them all')

        def start(car):
            car_file = folder / f'{car.name}.yaml'
            car_file.write_text(car_file_text(template, car))
            env = dict(os.environ, ROS_DOMAIN_ID=str(car.domain))
            cmd = command(car, car_file, args.world, not args.no_cameras, extra)
            processes.append(subprocess.Popen(
                cmd, cwd=ROOT, env=env, start_new_session=True,
                stdout=(folder / f'{car.name}.log').open('w'), stderr=subprocess.STDOUT))
            return time.monotonic()

        waiting = list(cars)
        began, told_ready = start(waiting.pop(0)), 0
        senders, told, read = {}, set(), {}
        while all(p.poll() is None for p in processes):
            time.sleep(1.0)
            if told_ready < len(cars):
                last = cars[len(processes) - 1]
                text = (folder / f'{last.name}.log').read_text(errors='replace')
                took = time.monotonic() - began
                if ready(text) or took > STAGGER:
                    told_ready += 1
                    then = f'; starting {waiting[0].name}' if waiting else ': all started'
                    print(f'virtualcars: {last.name} '
                          f'{"ready" if ready(text) else "not ready yet"} after {took:.0f} s'
                          f'{then}')
                    if waiting:
                        began = start(waiting.pop(0))
                continue    # the goals once every car is ready
            for car in cars if (args.goal or loop) else ():
                log = (folder / f'{car.name}.log')
                if car.name not in senders and launched(log.read_text(errors='replace')):
                    goal = None if loop else goal_of(args.goal, car.number)
                    senders[car.name] = start_sender(car, goal, folder, len(cars) - 1)
                sender = senders.get(car.name)
                if sender is None:
                    continue
                if sender.poll() == LATCHED and car.name not in told:
                    told.add(car.name)
                    print(f'virtualcars: {car.name}: its output mux latched STOP before its '
                          'first goal: it will not drive (the others go on). Only a person '
                          'clears a latch (/safety/output_mux/clear); or restart the demo')
                if loop:
                    read[car.name] = say_new(car, folder, read.get(car.name, 0))
                elif sender.poll() is not None and car.name not in told:
                    told.add(car.name)
                    last = (folder / f'{car.name}-goal.log').read_text().strip().splitlines()
                    print(f'virtualcars: {car.name}: {last[-1] if last else "no answer"}')
        gone = [c.name for c, p in zip(cars, processes) if p.poll() is not None]
        print(f'virtualcars: {", ".join(gone)} stopped: stopping the rest (logs in {folder})')
    except KeyboardInterrupt:
        print('virtualcars: Ctrl-C: stopping every car')
    finally:
        stop(list(senders.values()) + processes)
        if loop:
            for line in report(cars, folder):
                print(line)
    return 0


SAID = ('REACHED', 'FAIL', 'SKIP', 'LAP', 'STUCK', 'MOVING', 'ready')


def say_new(car, folder, offset):
    """Print the car's goal sender's new lines of note; return how far it has been read."""
    path = folder / f'{car.name}-goal.log'
    try:
        with path.open('rb') as f:
            f.seek(offset)
            new = f.read()
    except FileNotFoundError:
        return offset
    whole = new[:new.rfind(b'\n') + 1]    # a line half written waits for the next look
    for line in whole.decode(errors='replace').splitlines():
        said = line.split('): ', 1)[-1]
        if said.startswith(SAID):
            print(f'virtualcars: {car.name}: {said}')
    return offset + len(whole)


if __name__ == '__main__':
    sys.exit(main())
