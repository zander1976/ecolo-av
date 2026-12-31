#!/usr/bin/env python3
"""
Start a virtual car; run it again for another one (the Garage, step 1).

    pixi run virtualcar                 # the first car
    pixi run virtualcar                 # again, in another terminal: a second one
    pixi run virtualcar world:=road     # name:=value goes to sim.launch.py, as always

Ben, 28 Dec: "we should just have pixi run virtualcar and if you want a second one then run
it again" (docs/designs/2026-12-28_the-garage.md).

| | The first car | Each next one |
|---|---|---|
| ROS domain (its room) | this terminal's, as always | the first free of 61-80 |
| name | `sim` | its colour: `red`, `blue`, `orange` |
| web page | 127.0.0.1:8780 | 8782, 8783, 8784 |
| world | `world:=`, else the campus | the first car's |
| clock | 200 a second (`clock_hz:=`; the launch's own is 1000) | the same |
| start | the world's | beside the first (behind it, on the road) |

Every car shares where it is on the world domain (`world_peer:=true`), on this computer only,
so each one sees the others. Four at most: the laptop's CPU. The Garage (tools/garage.py: every
car on one page, its sensors in dropdowns) opens by itself when this runs in a terminal;
`AAV_NO_BROWSER=1` stops that.

Each car's number is a locked file, held while its launch lives: a car that crashes frees
its number by itself. A `car_file:=` given by hand is started exactly as given. `--number N`
is the Garage's: the same car again, after a change.
"""

import fcntl
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
import urllib.request
import webbrowser

import virtual_cars as vc

# The cars' names: the words for virtual_cars.COLOURS, in order. The first car has no car
# file, so world_link calls it 'sim'.
NAMES = ('sim', 'red', 'blue', 'orange')
BEHIND = 8.0   # m between cars on the road: beside each other is the oncoming lane
# clock_hz: with the launch's 1000 a second on the first car, two cars and a third starved
# each other: sensors came in bursts, the watchdogs held both, no goal reached. With 200
# both arrived (29 Dec).
# pads: a controller shared from any Garage may be picked on its page.
# hints: it tells the others what it sees, and its 3D view shows what they see. Shown only.
# places: its page records, processes and copies recordings (what a person at the bench needs).
HERE = {'world_peer': 'true', 'world_range': 'LOCALHOST', 'clock_hz': str(vc.CLOCK_HZ),
        'places': 'true', 'pads': 'true', 'hints': 'true'}
OPEN_WITHIN = 60.0    # s: the Garage answers long before this
GARAGE = 8770         # its page's port (tools/garage.py)
# This terminal's own room: the Garage's first car belongs there, whoever starts it.
HOME = {'ROS_DOMAIN_ID': os.environ.get('ROS_DOMAIN_ID', '')}


def given(extra):
    """Return the name:=value arguments as a dict; the last of a name wins, as in launch."""
    return dict(a.split(':=', 1) for a in extra if ':=' in a)


def shares(extra):
    """Return what lets cars live side by side (HERE), less what is given by hand."""
    have = given(extra)
    return [f'{name}:={value}' for name, value in HERE.items() if name not in have]


def first_command(extra):
    """Return the first car's launch: as it always was, and ready for others beside it."""
    return ['ros2', 'launch', 'aav_bringup', 'sim.launch.py', 'setup:=car',
            *shares(extra), *extra]


def start_of(base, number, world):
    """Return car `number`'s start (x, y, yaw): clear of the cars before it."""
    if base is None or world != 'road':
        return vc.start_of(base, number, vc.GAP)
    x, y, yaw = base    # the road runs along the start's heading
    return vc.start_of((x, y, yaw - vc.math.pi / 2), number, -BEHIND)[:2] + (yaw,)


def next_car(number, domain, world, base):
    """Return car `number` (2 to 4), ready for virtual_cars' car file and command."""
    return vc.Car(number=number, follower='mpc', domain=domain, name=NAMES[number - 1],
                  colour=vc.COLOURS[number - 1], web_port=vc.WEB_PORT + number,
                  esp32_port=vc.ESP32_PORT + number, start=start_of(base, number, world))


def next_command(car, car_file, world, extra):
    """Return the launch of a next car; what was given by hand wins."""
    have = given(extra)
    # tools/ros.sh --local runs this program already.
    cmd = vc.command(car, car_file, world, True, [])[2:]
    has = given(cmd)
    cmd += [a for a in shares(extra) if a.split(':=')[0] not in has]
    return [a for a in cmd if a.split(':=')[0] not in have] + list(extra)


def port_free(port):
    """Return True when nothing on this computer listens on `port`."""
    with socket.socket() as s:
        s.settimeout(0.3)
        return s.connect_ex(('127.0.0.1', port)) != 0


def claim(folder, number, tries=5):
    """
    Return the open, locked file of car `number`, or None when a car holds it.

    The lock lives as long as the file is open: this program's launch takes it over, so it
    goes with the car, however the car ends. Tried a few times: the Garage takes each free one
    for an instant, once a second, to see that it is free (state_of).
    """
    folder.mkdir(mode=0o700, parents=True, exist_ok=True)
    held = (folder / f'car-{number}').open('a+')
    for _ in range(tries):
        try:
            fcntl.flock(held, fcntl.LOCK_EX | fcntl.LOCK_NB)
            return held
        except BlockingIOError:
            time.sleep(0.05)
    held.close()
    return None


def cars_folder():
    """Return the folder of this person's cars on this computer."""
    return Path(tempfile.gettempdir()) / f'aav-virtualcars-{os.getuid()}'


def note(held, **state):
    """Write who holds a number into its file: the Garage reads it (state_of)."""
    held.seek(0)
    held.truncate()
    held.write(json.dumps(state) + '\n')
    held.flush()


def state_of(folder, number):
    """Return what car `number` wrote (note), or None when no car holds that number."""
    held = claim(folder, number, tries=1)
    if held is not None:
        held.close()
        return None
    try:
        return json.loads((folder / f'car-{number}').read_text())
    except (OSError, ValueError):
        return None     # it is writing it now


def pick(folder, first_runs, free=port_free):
    """
    Return (number, its locked file): 1 when no first car runs, else the first free of 2-4.

    `first_runs`: a simulator answers in this terminal's room, whoever started it.
    """
    for number in range(1, vc.MOST + 1):
        if number == 1 and first_runs:
            continue
        held = claim(folder, number)
        if held is None:
            continue
        if number == 1 or free(vc.WEB_PORT + number):
            return number, held
        held.close()
    raise RuntimeError(f'{vc.MOST} virtual cars run on this computer already: the most it '
                       'can keep up with. Stop one with Ctrl-C in its terminal')


def running_world(look=1.5):
    """
    Return the world the simulator in this terminal's room runs; None when there is none.

    Only /simulator counts: a viewer left open from the last car is not a car.
    """
    from rcl_interfaces.srv import GetParameters
    import rclpy
    context = rclpy.Context()
    rclpy.init(context=context)
    try:
        node = rclpy.create_node('virtualcar_look', context=context)
        executor = rclpy.executors.SingleThreadedExecutor(context=context)
        executor.add_node(node)
        end = time.monotonic() + look
        while time.monotonic() < end and 'simulator' not in node.get_node_names():
            executor.spin_once(timeout_sec=0.1)
        if 'simulator' not in node.get_node_names():
            return None
        client = node.create_client(GetParameters, '/simulator/get_parameters')
        if not client.wait_for_service(timeout_sec=5.0):
            return ''
        asked = client.call_async(GetParameters.Request(names=['world']))
        executor.spin_until_future_complete(asked, timeout_sec=5.0)
        return asked.result().values[0].string_value if asked.done() else ''
    finally:
        rclpy.shutdown(context=context)


def world_named(path):
    """Return `world:=`'s value for the world file at `path`: a world of ours by its name."""
    if not path:
        return 'campus'
    file = Path(path)
    ours = 'aav_sim_models' in file.parts or file.stem == 'campus'
    return file.stem if ours else path


def open_garage(port):
    """Start the Garage, unless one runs, and open its page once it answers."""
    subprocess.Popen([sys.executable, str(Path(__file__).with_name('garage.py'))],
                     start_new_session=True, stdin=subprocess.DEVNULL,
                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    open_page(port, os.getppid())


def open_page(port, launch):
    """Open a page once it answers; give up when the launch (its pid) has ended."""
    url = f'http://127.0.0.1:{port}'
    end = time.monotonic() + OPEN_WITHIN
    while time.monotonic() < end:
        try:
            os.kill(launch, 0)
            urllib.request.urlopen(url, timeout=1.0).close()
        except ProcessLookupError:
            return
        except OSError:
            time.sleep(1.0)
            continue
        webbrowser.open(url)
        return


def run(command, held):
    """Become the launch: Ctrl-C reaches it as always, and it keeps the car's number."""
    sys.stdout.flush()
    if sys.stdout.isatty() and not os.environ.get('AAV_NO_BROWSER'):
        # In this terminal's own room, not a next car's: the Garage starts first cars too.
        subprocess.Popen([sys.executable, __file__, '--open-garage'], start_new_session=True,
                         stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                         stderr=subprocess.DEVNULL, env=dict(os.environ, **HOME))
    if held is not None:
        os.set_inheritable(held.fileno(), True)
    os.execvp(command[0], command)


def main(argv=None):
    extra = list(sys.argv[1:] if argv is None else argv)
    if extra[:1] == ['--open-garage']:
        open_garage(GARAGE)
        return 0
    asked = int(extra[1]) if extra[:1] == ['--number'] else None
    if asked is not None:
        extra = extra[2:]
    have = given(extra)
    port = int(have.get('web_port', vc.WEB_PORT))
    # Only a car with a number can be started again by the Garage (its page's maps, T4).
    os.environ.pop('AAV_GARAGE_CAR', None)
    if 'car_file' in have or any(a.startswith('-') for a in extra):
        run(['ros2', 'launch', 'aav_bringup', 'sim.launch.py', 'setup:=car', *extra],
            None)

    folder = cars_folder()
    world = running_world()
    try:
        number, held = ((asked, claim(folder, asked)) if asked is not None
                        else pick(folder, world is not None))
        if held is None:
            raise RuntimeError(f'car {number} runs already')
        os.environ['AAV_GARAGE_CAR'] = f'garage:{GARAGE}:{number}'
        if number == 1 and world is not None:
            raise RuntimeError('a car started some other way holds this room: stop it first')
        if number == 1:
            note(held, number=1, name=NAMES[0], pid=os.getpid(), page=port, args=extra,
                 domain=int(os.environ.get('ROS_DOMAIN_ID') or 0))
            print(f'virtualcar: the first car; its page: http://127.0.0.1:{port}. '
                  'Another one: run this again in another terminal')
            run(first_command(extra), held)
        from aav_io_mux.domains import in_use
        domain = vc.pick_domains(1, lambda d: not in_use(d, 1.0))[0]
    except RuntimeError as e:
        sys.exit(f'virtualcar: {e}')
    world = have.get('world', world_named(world))
    car = next_car(number, domain, world, vc.world_start(world, extra))
    port = int(have.get('web_port', car.web_port))
    file = folder / f'{car.name}.yaml'
    file.write_text(vc.car_file_text(vc.CAR_FILE.read_text(), car))
    note(held, number=number, name=car.name, pid=os.getpid(), page=port, domain=domain,
         args=[a for a in extra if not a.startswith('world:=')] + [f'world:={world}'])
    print(f'virtualcar: a car runs here already, so this one is {car.name.upper()}: '
          f'its page: http://127.0.0.1:{port}, room (ROS_DOMAIN_ID) {domain}, '
          f'in the same world ({world})')
    os.environ['ROS_DOMAIN_ID'] = str(domain)
    run(next_command(car, file, world, extra), held)


if __name__ == '__main__':
    sys.exit(main())
