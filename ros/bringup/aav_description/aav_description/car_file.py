"""
The car file: a car's name, colour, kind, and its slots, each with the part in it.

No ROS (only config_path() asks ament_index where the installed files are). The design:
docs/designs/2026-12-03_digital-twin.md, section 4 and step 2.

    config/cars/virtual.yaml ──▶ load ──▶ arguments() ──▶ {'tracker': 'mpc',
                                                            'gps_part': 'real', ...}
                                                              │
    typed by hand ───────────────────────────────────────────┤ which wins, highest first:
    setup:= (setups.py) ─────────────────────────────────────┤ typed > car file > setup
    stack:= (stacks.py) ─────────────────────────────────────┘ > stack

A slot is one job with one part at a time (follower, gps, localization...). Each slot
names the launch switch it sets (`switch:`), the part in it (`part:`), the parts it may
take (`allowed:`), and, where a part's switch value is not its own name, the value
(`values:`, such as localization's gps_ekf: ndt_ekf:=false). `launch:` is the part's own
launch file (`<package>/<file>.launch.py`), which today's launches include, so the
parts keeper (step 3) can start a slot alone. `stands: true` marks a slot that may carry
STANDS data (step 6), on a real car only.

A car file may only set a switch the launch declares empty ("not given"), so one typed by
hand is never mistaken for one not given: sim.launch.py's stack and set-up switches and
its gps_part; car.launch.py's CAR_FALLBACK. The defaults stay in those launches and in
stacks.yaml: the default car files only name them (test_car_file.py checks they agree).

A slot may never be a safety lock (the sensor mux, the output mux, the watchdog, the
e-stop, the spine), nor set a lock's switch: such a file is refused.

A virtual car's sensor slot may carry a `component:` (physics and sensor parts, step 1;
docs/designs/2026-12-06_physics-and-sensor-parts.md, section 5): the virtual sensor's
model (config/sensors/<model>.yaml), its mount (vehicle.yaml's link, always: PQ3), a
mount error the stack doesn't know, its rate, its seed and noise overrides. A real car's
file may not carry one: the real sensor has its own noise. sensor_params() turns the
car file and its model files into simulator's parameters for sensor_noise:=measured
(the IMU's since step 1, the GPS's since step 2); under plain (the default) they give
today's.
"""

from __future__ import annotations

import os
import re
from typing import Dict, List, Mapping, Optional

from aav_description import cars, sensor_models
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
SOURCE_DIR = os.path.join(HERE, '..', 'config', 'cars')
CHOSEN = ''        # a switch's declared default: "not given by hand"
# The default car file of each kind: the car files that give exactly today's defaults.
DEFAULT_FILES = {cars.REAL: 'real.yaml', cars.VIRTUAL: 'virtual.yaml'}
# The safety locks (the design's Glossary): never a slot.
LOCKS = ('sensor_mux', 'output_mux', 'watchdog', 'estop', 'spine_bridge')
# The switches that turn a lock off or change it: never a slot's switch.
LOCK_SWITCHES = LOCKS + ('geofence', 'stands', 'sensor_lock', 'geofence_lock', 'watch_hud',
                         'watch_joy', 'io_mux_impl', 'watchdog_impl', 'geofence_impl')
SLOT_KEYS = ('part', 'allowed', 'switch', 'values', 'launch', 'topics', 'ready_topic',
             'stands', 'component')
# A sensor component's keys (a virtual car's sensor slot only).
COMPONENT_KEYS = ('model', 'mount', 'mount_error', 'rate', 'seed', 'noise')
# Each sensor slot's mount: vehicle.yaml's link, always (PQ3).
SENSOR_LINKS = {'imu': 'imu_link', 'gps': 'gps_link', 'lidar': 'lidar_link',
                'radar': 'radar_link', 'wheels': 'base_link'}
# Slots whose part runs inside Ravensim itself (RavenBody step 4): their switch turns a
# piece of simulator on or off, so they have no part launch file of their own, and the
# parts keeper never swaps them while the car drives.
INSIDE_RAVENSIM = ('lidar', 'radar', 'wheels', 'cameras')
# The cameras' slot (RavenBody step 9): mount and rate only, no noise; each camera by its
# name in aav_sim_cameras' config/cameras.yaml, its mount vehicle.yaml's.
CAMERAS = ('front_left', 'front_right', 'rear')
CAMERA_KEYS = ('rate', 'mount_error')
# Hz: the cameras' rates a car file may ask for (the real ones send 10 to 30).
CAMERA_RATES = (1.0, 60.0)
# The most a mount error may be, each axis: m and rad (sim-core node.rs MOST_MOUNT_ERROR).
MOST_MOUNT_ERROR = 0.5
# sensor_noise:= (sim-core sensors/mod.rs NoiseProfile).
NOISE_PROFILES = ('plain', 'measured')
LAUNCH = re.compile(r'[a-z][a-z0-9_]*/[a-z][a-z0-9_]*\.launch\.py')


def config_path(name: str) -> str:
    """Return where config/cars/<name> is: installed (ament_index), else the source tree's."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('aav_description'), 'config',
                            'cars', name)
    except (ImportError, LookupError):
        return os.path.normpath(os.path.join(SOURCE_DIR, name))


def default_path(kind: str) -> str:
    """Return the default car file of `kind` (real or virtual)."""
    return config_path(DEFAULT_FILES[kind])


def _text_list(value, what: str) -> List[str]:
    if not isinstance(value, list) or not value or not all(
            isinstance(v, str) and v.strip() for v in value):
        raise ValueError(f"{what}: a list of names (quote 'on', 'off', 'true', 'false')")
    return [v.strip() for v in value]


def check_slot(name: str, spec, kind: str, where: str = 'the car file') -> Dict:
    """Return the slot `name` checked and filled in; ValueError says what is wrong."""
    what = f'{where}: slot {name}'
    if name in LOCKS:
        raise ValueError(f'{what}: {name} is a safety lock, never a slot')
    if not isinstance(spec, dict):
        raise ValueError(f'{what}: not a map (part, allowed, switch, topics...)')
    unknown = sorted(set(spec) - set(SLOT_KEYS))
    if unknown:
        raise ValueError(f'{what}: unknown {", ".join(unknown)} (use {", ".join(SLOT_KEYS)})')
    switch = spec.get('switch')
    if not isinstance(switch, str) or not switch.strip():
        raise ValueError(f'{what}: no switch (the launch switch it sets)')
    switch = switch.strip()
    if switch in LOCK_SWITCHES:
        raise ValueError(f'{what}: switch {switch} belongs to a safety lock, never a slot')
    allowed = _text_list(spec.get('allowed'), f'{what}: allowed')
    part = spec.get('part')
    if not isinstance(part, str) or part.strip() not in allowed:
        raise ValueError(f"{what}: part '{part}' is not one of {', '.join(allowed)}")
    values = spec.get('values') or {}
    if not isinstance(values, dict) or any(str(p) not in allowed for p in values):
        raise ValueError(f'{what}: values maps only allowed parts to their switch value')
    launch = spec.get('launch')
    if launch is not None and not (isinstance(launch, str) and LAUNCH.fullmatch(launch)):
        raise ValueError(f"{what}: launch '{launch}' is not <package>/<file>.launch.py")
    if launch is None and kind == cars.VIRTUAL and name not in INSIDE_RAVENSIM:
        raise ValueError(f'{what}: a virtual car names its part launch file (launch:)')
    topics = _text_list(spec.get('topics'), f'{what}: topics')
    if not all(t.startswith('/') for t in topics):
        raise ValueError(f'{what}: topics are full names (/sensors/gps/fix)')
    ready = spec.get('ready_topic')
    if ready is not None and ready not in topics:
        raise ValueError(f'{what}: ready_topic {ready} is not one of its topics')
    stands = spec.get('stands', False)
    if not isinstance(stands, bool):
        raise ValueError(f'{what}: stands is true or false')
    if stands and kind != cars.REAL:
        raise ValueError(f'{what}: stands: true only on a real car')
    checked = {'part': part.strip(), 'allowed': allowed, 'switch': switch,
               'values': {str(p): str(v) for p, v in values.items()},
               'launch': launch or '', 'topics': topics, 'ready_topic': ready or '',
               'stands': stands}
    # Only when given: a file without components parses exactly as before.
    if 'component' in spec:
        if kind == cars.REAL:
            raise ValueError(f"{what}: component: is a virtual sensor's; a real car's "
                             'part has its own noise')
        checked['component'] = (check_camera_component(spec['component'], what)
                                if name == 'cameras'
                                else check_component(name, spec['component'], what))
    return checked


def _three(value, what: str, most: float) -> List[float]:
    if (not isinstance(value, list) or len(value) != 3
            or not all(isinstance(v, (int, float)) and not isinstance(v, bool)
                       for v in value)):
        raise ValueError(f'{what}: three numbers')
    if any(not abs(float(v)) <= most for v in value):
        raise ValueError(f'{what}: each at most {most}')
    return [float(v) for v in value]


def check_component(slot: str, spec, what: str = 'a slot') -> Dict:
    """Return a sensor slot's component checked and filled in; ValueError says what's wrong."""
    what = f'{what}: component'
    if not isinstance(spec, dict):
        raise ValueError(f'{what}: a map ({", ".join(COMPONENT_KEYS)})')
    unknown = sorted(set(spec) - set(COMPONENT_KEYS))
    if unknown:
        raise ValueError(f'{what}: unknown {", ".join(unknown)} '
                         f'(use {", ".join(COMPONENT_KEYS)})')
    model = sensor_models.check_name(spec.get('model'))
    mount = spec.get('mount')
    link = SENSOR_LINKS.get(slot)
    if link is None:
        raise ValueError(f'{what}: slot {slot} is not a sensor '
                         f'({", ".join(SENSOR_LINKS)})')
    if mount != link:
        raise ValueError(f"{what}: mount {mount!r}: vehicle.yaml's {link}, always (a "
                         'virtual car may add a mount_error)')
    if slot == 'wheels' and spec.get('mount_error'):
        raise ValueError(f'{what}: the wheels have no mount_error (they are the car)')
    error = spec.get('mount_error') or {}
    if not isinstance(error, dict) or set(error) - {'xyz', 'rpy'}:
        raise ValueError(f'{what}: mount_error is {{xyz: [m, m, m], rpy: [rad, rad, rad]}}')
    xyz = _three(error.get('xyz', [0.0] * 3), f'{what}: mount_error xyz', MOST_MOUNT_ERROR)
    rpy = _three(error.get('rpy', [0.0] * 3), f'{what}: mount_error rpy', MOST_MOUNT_ERROR)
    rate = spec.get('rate')
    if (isinstance(rate, bool) or not isinstance(rate, (int, float))
            or not 1.0 <= float(rate) <= 1000.0):
        raise ValueError(f'{what}: rate {rate!r}: between 1 and 1000 Hz')
    seed = spec.get('seed', 0)
    if isinstance(seed, bool) or not isinstance(seed, int) or seed < 0:
        raise ValueError(f'{what}: seed {seed!r}: a whole number, 0 or more')
    noise = spec.get('noise') or {}
    if not isinstance(noise, dict):
        raise ValueError(f"{what}: noise is a map of the model's keys ({{gyro_white: 0.01}})")
    return {'model': model, 'mount': mount, 'mount_error': {'xyz': xyz, 'rpy': rpy},
            'rate': float(rate), 'seed': seed, 'noise': dict(noise)}


def _mount_error(error, what: str) -> Dict[str, List[float]]:
    if not isinstance(error, dict) or set(error) - {'xyz', 'rpy'}:
        raise ValueError(f'{what}: mount_error is {{xyz: [m, m, m], rpy: [rad, rad, rad]}}')
    return {'xyz': _three(error.get('xyz', [0.0] * 3), f'{what}: mount_error xyz',
                          MOST_MOUNT_ERROR),
            'rpy': _three(error.get('rpy', [0.0] * 3), f'{what}: mount_error rpy',
                          MOST_MOUNT_ERROR)}


def check_camera_component(spec, what: str = 'slot cameras') -> Dict:
    """
    Return the cameras' component checked (RavenBody step 9); ValueError says what's wrong.

    `rate` (Hz, every camera; none: cameras.yaml's), and `mount_error`, by camera
    (`front_left: {xyz: [...], rpy: [...]}`): where each really sits, unknown to the stack.
    """
    what = f'{what}: component'
    if not isinstance(spec, dict):
        raise ValueError(f'{what}: a map ({", ".join(CAMERA_KEYS)})')
    unknown = sorted(set(spec) - set(CAMERA_KEYS))
    if unknown:
        raise ValueError(f'{what}: unknown {", ".join(unknown)} (the cameras\' slot has '
                         f'{", ".join(CAMERA_KEYS)}: mount and rate, no noise)')
    rate = spec.get('rate')
    low, high = CAMERA_RATES
    if rate is not None and (isinstance(rate, bool) or not isinstance(rate, (int, float))
                             or not low <= float(rate) <= high):
        raise ValueError(f'{what}: rate {rate!r}: between {low:g} and {high:g} Hz')
    errors = spec.get('mount_error') or {}
    if not isinstance(errors, dict):
        raise ValueError(f'{what}: mount_error is a map by camera ({", ".join(CAMERAS)})')
    wrong = sorted(set(errors) - set(CAMERAS))
    if wrong:
        raise ValueError(f'{what}: mount_error: no camera called {", ".join(wrong)} '
                         f'(use {", ".join(CAMERAS)})')
    return {'rate': None if rate is None else float(rate),
            'mount_error': {name: _mount_error(error, f'{what}: {name}')
                            for name, error in errors.items()}}


def camera_args(car: Mapping) -> List[str]:
    """
    Return sim_cameras' arguments for the car file's camera slot (RavenBody step 9).

    `--camera-rate <camera>=<Hz>` for each camera with a rate, and `--camera-mount-error
    <camera>=x,y,z,roll,pitch,yaw` for each that is off its mount; [] for none, or with
    the cameras off.
    """
    spec = car.get('slots', {}).get('cameras')
    if not spec or spec['part'] == 'off' or not spec.get('component'):
        return []
    component = spec['component']
    args = []
    if component['rate'] is not None:
        for name in CAMERAS:
            args += ['--camera-rate', f"{name}={component['rate']:g}"]
    for name, error in component['mount_error'].items():
        six = error['xyz'] + error['rpy']
        if any(six):
            args += ['--camera-mount-error', f"{name}={','.join(f'{v:g}' for v in six)}"]
    return args


def component_summary(component: Optional[Mapping]) -> str:
    """Return a component in one line ('imu_yahboom, imu_link, 200 Hz, seed 11'); '' for none."""
    if not component:
        return ''
    if 'model' not in component:
        # The cameras' (step 9): mount and rate only.
        line = 'cameras' + (f", {component['rate']:g} Hz" if component['rate'] else '')
        moved = [n for n, e in component['mount_error'].items() if any(e['xyz'] + e['rpy'])]
        return line + (f", mount error {', '.join(moved)}" if moved else '')
    line = (f"{component['model']}, {component['mount']}, {component['rate']:g} Hz, "
            f"seed {component['seed']}")
    if any(component['mount_error']['xyz'] + component['mount_error']['rpy']):
        line += ', mount error'
    if component['noise']:
        line += ', noise ' + ', '.join(f'{k} {v}' for k, v in component['noise'].items())
    return line


# A world peer's name or address: no spaces, no ';' (ROS_STATIC_PEERS's separator).
PEER_ADDRESS = re.compile(r'[A-Za-z0-9._:-]+')
# A peer's name in the world (PeerInfo.peer): '<computer>/<name>'.
PEER_NAME = re.compile(r'[A-Za-z0-9._-]+/[A-Za-z0-9._/-]+')
WORLD_KEYS = ('peers', 'accept')


def check_world(spec, kind: str, where: str = 'the car file') -> Dict[str, List[str]]:
    """
    Return the car file's `world:` block, checked (docs/designs/2026-12-14_p2p-world.md).

    peers: the static peers for the world domain 101 (computer names or addresses), set for
    the world link's own context alone (DQ1). accept: who may add virtual things to the real
    car (DQ3); empty, or no block, is nobody. A virtual car accepts every peer, so its file
    may not carry `accept:`.
    """
    spec = spec or {}
    if not isinstance(spec, dict):
        raise ValueError(f'{where}: world is a map (peers, accept)')
    unknown = sorted(set(map(str, spec)) - set(WORLD_KEYS))
    if unknown:
        raise ValueError(f"{where}: world: unknown {', '.join(unknown)} "
                         f"(only {', '.join(WORLD_KEYS)})")
    peers = _text_list(spec['peers'], 'world.peers') if spec.get('peers') else []
    for peer in peers:
        if not PEER_ADDRESS.fullmatch(peer):
            raise ValueError(f'{where}: world.peers: {peer!r} is not a computer name or address')
    if 'accept' in spec and kind != cars.REAL:
        raise ValueError(f"{where}: world.accept is the real car's: a virtual car accepts "
                         'every peer')
    accept = _text_list(spec['accept'], 'world.accept') if spec.get('accept') else []
    for peer in accept:
        if not PEER_NAME.fullmatch(peer):
            raise ValueError(f"{where}: world.accept: {peer!r} is not a peer ('computer/name')")
    return {'peers': peers, 'accept': accept}


# RavenBody step 5 (docs/designs/2026-12-15_raven-body.md, section 5): a virtual vehicle's
# body and physics. Ours: body {vehicle: vehicle.yaml} (the only place our car's
# measurements live), physics car_model. A robot from a URDF: body {urdf: <file>}, physics
# diff_drive or drone. The real car's body is the car: real.yaml may carry neither.
PHYSICS = ('car_model', 'diff_drive', 'drone')
OUR_BODY = {'vehicle': 'vehicle.yaml'}
BODY_KEYS = ('vehicle', 'urdf')


def check_body(spec, physics: str, where: str = 'the car file') -> Dict[str, str]:
    """Return a virtual car file's `body:` checked against its `physics:`."""
    if spec is None:
        spec = dict(OUR_BODY)
    if not isinstance(spec, dict) or len(spec) != 1 or set(spec) - set(BODY_KEYS):
        raise ValueError(f'{where}: body is {{vehicle: vehicle.yaml}} (our car) or '
                         '{urdf: <file>} (a robot)')
    (key, value), = spec.items()
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f'{where}: body {key}: a file name')
    value = value.strip()
    if key == 'vehicle':
        if value != OUR_BODY['vehicle']:
            raise ValueError(f'{where}: body vehicle: {value!r}: vehicle.yaml, the only place '
                             "our car's measurements live")
        if physics != 'car_model':
            raise ValueError(f'{where}: physics {physics} moves a robot from a URDF, not our '
                             'car: body {urdf: <file>}')
    elif physics == 'car_model':
        raise ValueError(f"{where}: physics car_model is our measured car's: a URDF robot "
                         'takes diff_drive or drone')
    elif not value.endswith('.urdf'):
        raise ValueError(f'{where}: body urdf: {value!r} is not a .urdf file')
    return {key: value}


def check_physics(name, where: str = 'the car file') -> str:
    """Return a virtual car file's `physics:` checked (car_model when not given)."""
    name = PHYSICS[0] if name is None else name
    if not isinstance(name, str) or name.strip() not in PHYSICS:
        raise ValueError(f"{where}: physics {name!r}: one of {', '.join(PHYSICS)}")
    return name.strip()


def body_path(car: Mapping, car_path: str) -> Optional[str]:
    """Return the URDF a car file's body names, from its own folder; None for our car."""
    urdf = car.get('body', {}).get('urdf')
    if urdf is None:
        return None
    return os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(car_path)),
                                         os.path.expanduser(urdf)))


def parse(text: str, where: str = 'the car file') -> Dict:
    """
    Return the car file: who the car is (cars.parse), its checked slots and its world block.

    A file with no slots (step 1's) is a car with none: it sets no switch.
    """
    car = dict(cars.parse(text, where))
    data = yaml.safe_load(text) or {}
    car['world'] = check_world(data.get('world'), car['kind'], where)
    if car['kind'] == cars.REAL:
        given = [key for key in ('body', 'physics') if key in data]
        if given:
            raise ValueError(f"{where}: {' and '.join(given)}: a virtual vehicle's; the real "
                             "car's body is the car, its physics the world")
    else:
        car['physics'] = check_physics(data.get('physics'), where)
        car['body'] = check_body(data.get('body'), car['physics'], where)
    slots = data.get('slots') or {}
    if not isinstance(slots, dict):
        raise ValueError(f'{where}: slots is a map of slot names')
    car['slots'] = {str(name): check_slot(str(name), spec, car['kind'], where)
                    for name, spec in slots.items()}
    owners: Dict[str, str] = {}
    for name, slot in car['slots'].items():
        if slot['switch'] in owners:
            raise ValueError(f"{where}: slots {owners[slot['switch']]} and {name} both set "
                             f"{slot['switch']}:=")
        owners[slot['switch']] = name
    return car


def load(path: str) -> Dict:
    """Return the car file at `path` (parse())."""
    with open(path) as f:
        return parse(f.read(), path)


def value(slot: Mapping, part: Optional[str] = None) -> str:
    """Return the switch's value for `part` (the slot's own part when not given)."""
    part = slot['part'] if part is None else part
    if part not in slot['allowed']:
        raise ValueError(f"part '{part}' is not one of {', '.join(slot['allowed'])}")
    return slot['values'].get(part, part)


def arguments(car: Mapping) -> Dict[str, str]:
    """Return the launch switches the car file's slots set: {switch: value}."""
    return {slot['switch']: value(slot) for slot in car['slots'].values()}


def stands_topics(car: Mapping) -> List[str]:
    """Return the topics of the slots marked stands: true (the output mux's, step 6)."""
    return [t for slot in car['slots'].values() if slot['stands'] for t in slot['topics']]


def check_switches(args: Mapping[str, str], settable, launch_file: str) -> None:
    """Raise ValueError if a car file sets a switch `launch_file` doesn't leave to it."""
    stray = sorted(set(args) - set(settable))
    if stray:
        raise ValueError(f'the car file sets {", ".join(s + ":=" for s in stray)}, which '
                         f'{launch_file} does not take from a car file (it takes '
                         f'{", ".join(sorted(settable))})')


def layered(name: str, *layers: Mapping[str, str], fallback: str = CHOSEN) -> str:
    """
    Return `name`'s value from the first layer that gives one, else `fallback`.

    Each layer maps a switch to its value; an empty one (CHOSEN) or a missing one is
    "not given". Highest first: typed, car file, set-up, stack.
    """
    for layer in layers:
        given = str(layer.get(name, CHOSEN)).strip()
        if given != CHOSEN:
            return given
    return fallback


def resolve(typed: Mapping[str, str], car: Mapping[str, str],
            fallback: Mapping[str, str]) -> Dict[str, str]:
    """Return each of `fallback`'s switches: typed, else the car file's, else its fallback."""
    return {name: layered(name, typed, car, fallback=str(default))
            for name, default in fallback.items()}


def describe(car: Mapping) -> str:
    """Return one line for the log: "car 'mpc-1': follower mpc, gps real..."."""
    slots = ', '.join(f"{name} {slot['part']}" for name, slot in car['slots'].items())
    return f"car '{car['name']}' ({car['kind']}): {slots or 'no slots'}"


# The parts keeper (step 3, sim.launch.py keeper:=true). The launches that include a part's
# launch file take keeper_slots:=<slot>,<slot>: a slot named there is left out, and its
# arguments are kept for the keeper, which starts the part itself (its own process group,
# so it can swap it). The slots a virtual car's keeper may hold: those whose part launch
# reads the switch as the car file gives it. Localization is not one: sim.launch.py
# resolves its auto against the world's map, and NDT runs beside it.
KEEPER_SLOTS = ('gps', 'follower', 'imu')
KEEPER_SWITCH = 'keeper_slots'


def keeper_slots(text: str) -> List[str]:
    """Return keeper_slots:='s slot names (comma separated)."""
    return [s.strip() for s in str(text).split(',') if s.strip()]


def left_to_keeper(slot: str, text: str) -> bool:
    """Return whether keeper_slots:= (`text`) leaves `slot` to the parts keeper."""
    return slot in keeper_slots(text)


def keeper_key(slot: str) -> str:
    """Return the launch configuration that carries `slot`'s arguments to the keeper."""
    return f'keeper_part_{slot}'


def keeper_text(arguments: Mapping[str, str]) -> str:
    """Return a part launch's arguments as one text: name:=value, one a line."""
    for name, value in arguments.items():
        if '\n' in str(value):
            raise ValueError(f'{name}:= has a line break, which the keeper cannot pass on')
    return '\n'.join(f'{name}:={value}' for name, value in arguments.items())


def keeper_entries(slot: str, text: str) -> List[str]:
    """Return the keeper's `arguments` entries for `slot`: "<slot> <name>:=<value>"."""
    return [f'{slot} {line}' for line in str(text).splitlines() if line.strip()]


# Sensor components into simulator's parameters (physics and sensor parts, step 1). Which
# number wins, highest first: a switch typed by hand (imu_model.gyro_white:=0.01), the
# component's noise:, the sensor model file; sensor_noise:=plain ignores all three and
# gives today's numbers and today's code path.
IMU_PREFIX = 'imu_model.'
GPS_PREFIX = 'gps_model.'
# RavenBody step 4: the lidar's, the radar's and the wheels' (`<slot>_model.<key>`).
RAY_SLOTS = ('lidar', 'radar')
WHEELS_IDEAL = 'ideal'      # wheels_part:=ideal: perfect wheels, no component


def check_profile(name: str) -> str:
    """Return sensor_noise:= checked: plain (empty too) or measured."""
    name = str(name).strip().lower() or NOISE_PROFILES[0]
    if name not in NOISE_PROFILES:
        raise ValueError(f'sensor_noise:={name}: plain or measured')
    return name


def typed_imu_model(configurations: Mapping[str, str]) -> Dict[str, float]:
    """Return the imu_model.<key>:= switches typed by hand, from a launch's configurations."""
    typed = {}
    for name, value in configurations.items():
        if name.startswith(IMU_PREFIX) and str(value).strip():
            key = name[len(IMU_PREFIX):]
            if key not in sensor_models.IMU_KEYS:
                raise ValueError(f"{name}:= is not one of the IMU model's "
                                 f'({", ".join(sensor_models.IMU_KEYS)})')
            try:
                typed[key] = float(value)
            except ValueError:
                raise ValueError(f'{name}:={value}: a number') from None
    return typed


def typed_gps_model(configurations: Mapping[str, str]) -> Dict[str, float]:
    """Return the gps_model.<key>:= switches typed by hand (flat names, sensor_models.GPS_KEYS)."""
    typed = {}
    for name, value in configurations.items():
        if name.startswith(GPS_PREFIX) and str(value).strip():
            key = name[len(GPS_PREFIX):]
            if key not in sensor_models.GPS_KEYS:
                raise ValueError(f"{name}:= is not one of the GPS model's "
                                 f'({", ".join(sensor_models.GPS_KEYS)})')
            try:
                typed[key] = float(value)
            except ValueError:
                raise ValueError(f'{name}:={value}: a number') from None
    return typed


def gps_component(car: Mapping) -> Optional[Mapping]:
    """
    Return the car's GPS component when its GPS is a noisy simulated one; None otherwise.

    gps_part real (sim_gps on Ravensim's fix) has one; world (a perfect fix) and off
    have none to read.
    """
    slot = car.get('slots', {}).get('gps')
    if not slot or slot['part'] in ('off', 'world'):
        return None
    if 'component' not in slot:
        raise ValueError("sensor_noise:=measured: the car file's gps slot has no "
                         'component: (config/cars/virtual.yaml has one to copy)')
    return slot['component']


def gps_numbers(car: Mapping, typed: Optional[Mapping[str, float]] = None) -> Dict:
    """Return the GPS component's model numbers: the file, its noise:, then typed."""
    component = gps_component(car)
    if component is None:
        return {}
    where = f"config/sensors/{component['model']}.yaml"
    model = sensor_models.load(component['model'])
    overrides = {**component['noise'], **(typed or {})}
    return sensor_models.gps_numbers(model, overrides, where)


def imu_component(car: Mapping) -> Optional[Mapping]:
    """Return the car's IMU component when its IMU is a simulated one; None otherwise."""
    slot = car.get('slots', {}).get('imu')
    if not slot or slot['part'] == 'off':
        return None
    if 'component' not in slot:
        raise ValueError("sensor_noise:=measured: the car file's imu slot has no "
                         'component: (config/cars/virtual.yaml has one to copy)')
    return slot['component']


def imu_numbers(car: Mapping, typed: Optional[Mapping[str, float]] = None) -> Dict[str, float]:
    """Return the IMU component's model numbers: the file, its noise:, then typed."""
    component = imu_component(car)
    if component is None:
        return {}
    where = f"config/sensors/{component['model']}.yaml"
    numbers = sensor_models.imu_numbers(sensor_models.load(component['model']),
                                        component['noise'], where)
    return sensor_models.imu_numbers({'kind': 'imu', **numbers}, typed, 'imu_model.*:=')


def ray_component(car: Mapping, slot: str) -> Optional[Mapping]:
    """Return a lidar's or the radar's component (`slot`), or None: off, or none given."""
    spec = car.get('slots', {}).get(slot)
    if not spec or spec['part'] == 'off':
        return None
    return spec.get('component')


def wheels_component(car: Mapping) -> Optional[Mapping]:
    """Return the wheels' component, or None: wheels_part ideal, or none given."""
    spec = car.get('slots', {}).get('wheels')
    if not spec or spec['part'] == WHEELS_IDEAL:
        return None
    return spec.get('component')


def body_sensor_params(car: Mapping, counts_per_rev: int) -> Dict:
    """
    Return simulator's lidar_*, radar_* and wheels_* parameters (RavenBody step 4).

    Only for a slot with a component: `<slot>_component: True`, its model's numbers
    (`<slot>_model.<key>`: the file, then the component's noise:), rate, seed and mount
    error; the wheels' count is vehicle.yaml's `counts_per_rev`. A slot without one stays
    today's, even under measured.
    """
    params = {}
    for slot in RAY_SLOTS:
        component = ray_component(car, slot)
        if component is None:
            continue
        where = f"config/sensors/{component['model']}.yaml"
        numbers = sensor_models.ray_numbers(sensor_models.load(component['model']),
                                            component['noise'], where)
        params.update({f'{slot}_component': True,
                       **{f'{slot}_model.{k}': v for k, v in numbers.items()},
                       f'{slot}_rate': component['rate'], f'{slot}_seed': component['seed'],
                       f'{slot}_mount_error_xyz': component['mount_error']['xyz'],
                       f'{slot}_mount_error_rpy': component['mount_error']['rpy']})
    wheels = wheels_component(car)
    if wheels is not None:
        where = f"config/sensors/{wheels['model']}.yaml"
        numbers = sensor_models.wheels_numbers(sensor_models.load(wheels['model']),
                                               wheels['noise'], where)
        if not isinstance(counts_per_rev, int) or counts_per_rev < 1:
            raise ValueError(f'vehicle.yaml encoder_counts_per_rev {counts_per_rev!r}: '
                             'a whole number, 1 or more')
        params.update({'wheels_component': True,
                       'wheels_model.counts_per_rev': float(counts_per_rev),
                       **{f'wheels_model.{k}': v for k, v in numbers.items()},
                       'wheels_seed': wheels['seed']})
    return params


def sensor_params(car: Mapping, profile: str,
                  typed: Optional[Mapping[str, float]] = None,
                  typed_gps: Optional[Mapping[str, float]] = None,
                  counts_per_rev: Optional[int] = None) -> Dict:
    """
    Return simulator's sensor parameters for this car file and sensor_noise:=`profile`.

    plain: {'sensor_noise': 'plain'} alone, so simulator runs today's noise. measured:
    the IMU component's model (imu_model.<key>), mount error, rate and seed; the GPS
    component's (gps_model.<key>, gps_model.sky_elevations in rad, gps_mount_error_xyz,
    gps_rate, gps_seed). `typed`, `typed_gps`: the imu_model.<key>:= and gps_model.<key>:=
    switches typed by hand (typed_imu_model, typed_gps_model). With `counts_per_rev`
    (vehicle.yaml's encoder_counts_per_rev): the lidar's, radar's and wheels' too
    (body_sensor_params).
    """
    profile = check_profile(profile)
    if profile == 'plain':
        return {'sensor_noise': 'plain'}
    params = {'sensor_noise': 'measured'}
    component = imu_component(car)
    if component is not None:
        params.update({f'{IMU_PREFIX}{k}': v for k, v in imu_numbers(car, typed).items()})
        params.update({'imu_mount_error_xyz': component['mount_error']['xyz'],
                       'imu_mount_error_rpy': component['mount_error']['rpy'],
                       'imu_rate': component['rate'], 'imu_seed': component['seed']})
    gps = gps_component(car)
    if gps is not None:
        params.update({f'{GPS_PREFIX}{k}': v for k, v in gps_numbers(car, typed_gps).items()})
        params.update({'gps_mount_error_xyz': gps['mount_error']['xyz'],
                       'gps_rate': gps['rate'], 'gps_seed': gps['seed']})
    if counts_per_rev is not None:
        params.update(body_sensor_params(car, counts_per_rev))
    return params


def imu_relay_params(car: Mapping, profile: str,
                     typed: Optional[Mapping[str, float]] = None) -> Dict[str, str]:
    """
    Return sim_imu's model arguments (part_imu.launch.py): its covariances from the model.

    plain, or no simulated IMU: {} (sim_imu's own covariances, today's). measured:
    model_file (the sensor model file), model_rate (Hz) and model_noise (the overrides,
    as YAML flow text), all as text for a launch argument.
    """
    if check_profile(profile) == 'plain':
        return {}
    component = imu_component(car)
    if component is None:
        return {}
    overrides = {**component['noise'], **(typed or {})}
    noise = yaml.safe_dump(overrides, default_flow_style=True).strip() if overrides else ''
    return {'model_file': sensor_models.config_path(component['model']),
            'model_rate': str(component['rate']), 'model_noise': noise}
