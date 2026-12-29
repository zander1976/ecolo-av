"""
Read config/vehicle.yaml and derive what other nodes need from it.

The launch files use this so the car's measurements live in one file:

    from aav_description import vehicle
    v = vehicle.load()['vehicle']
    vehicle.min_turning_radius(v)    # the car's tightest turn (base_link)
    vehicle.footprint(v)             # Nav2 costmaps
    vehicle.stop_zone_points(v)      # Nav2 collision_monitor: ahead, going forward
    vehicle.rear_stop_zone_points(v) # ... and behind, reversing
    vehicle.blind_behind(reversing, lidar=..., rear_camera=...)  # may Nav2 reverse?
    vehicle.obstacle_heights(v)      # the lidar's band of obstacle heights (lidar_scan)
    vehicle.nav2_rewrites(v, reversing, planner)  # Nav2's file: forward only, or reversing too
    vehicle.check_planner(name, real)  # planner:=, only the car-shaped ones on the car
    vehicle.check_ndt_ekf(value, ndt_map, present, where)  # ndt_ekf:=auto: on with a map
    vehicle.nav2_tuned(nav2, v, reversing, max_speed, radar, lidar, ghost)  # what
                                                                # RewrittenYaml can't write
    vehicle.ego_params(vehicle.load())          # ego: the whole file (the actuators too)
    vehicle.track_params(nav2, cfg, ego, max_speed)  # the follower's speed and checks
    vehicle.mpc_params(nav2, cfg, ego, max_speed)  # aav_mpc's (tracker:=mpc)
    vehicle.check_speed_loop(name, tracker)  # speed_loop:=, the profile every car model assumes
    vehicle.check_speed_loop_model(name, car_loop, tracker)  # speed_loop_model:=, '' = car's
    vehicle.centre_of_mass(v, front, rear, front_lifted, lift)   # from the scales (M7, M7b)
    vehicle.wheel_angles(v, centre)  # each front wheel's angle for a centre (bicycle) angle
    vehicle.centre_angle(v, inner, outer)       # the reverse: from M5's two measured angles
"""

import copy
import math
import os
import re

from aav_description.car_model import SPEED_LOOP_PROFILES
import yaml


def config_path():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('aav_description'), 'config', 'vehicle.yaml')


def load(path=None):
    with open(path or config_path()) as f:
        return yaml.safe_load(f)


# T5.5's tags (vehicle.yaml's header): every value says how it was measured, and when, or
# why not yet. MEASURED needs a date; the other two name the version that measures them.
MEASURED_TAG = re.compile(r'\bMEASURED \d{1,2} [A-Z][a-z]{2} \d{4}\b')
LEFT_TAGS = {'unmeasured': 'UNMEASURED (T5.5 v2)', 'old': 'OLD (T5.5 v2)'}


def measurement_tags(path=None):
    """
    Return {dotted key: tag} for every value in vehicle.yaml.

    A value is a key with something after its colon (a number, a list, a word). Its tag
    is read from the comment on its line and the comment lines under it: 'measured'
    (MEASURED with a date), 'unmeasured', 'old', or None when it has none (T5.5: no value
    without a measurement and a date, or a reason why not).
    """
    with open(path or config_path(), encoding='utf-8') as f:
        lines = f.read().splitlines()
    comments, stack, last = {}, [], None
    for line in lines:
        body, _, comment = line.partition('#')
        if not body.strip():
            if last and comment and line.startswith(' '):
                comments[last] += ' ' + comment
            else:
                last = None
            continue
        indent = len(body) - len(body.lstrip())
        name, _, value = body.strip().partition(':')
        stack = [(i, n) for i, n in stack if i < indent] + [(indent, name)]
        last = '.'.join(n for _, n in stack) if value.strip() else None
        if last:
            comments[last] = comment
    return {key: measurement_tag(text) for key, text in comments.items()}


def measurement_tag(comment):
    """Return the tag a value's comment gives: 'old', 'unmeasured', 'measured' or None."""
    for tag, mark in LEFT_TAGS.items():
        if mark in comment:
            return tag
    return 'measured' if MEASURED_TAG.search(comment) else None


def min_turning_radius(v):
    """Radius of the path of base_link (the rear axle centre) at full lock, in metres."""
    return v['wheelbase'] / math.tan(v['max_steering_angle'])


# max_steering_angle is the virtual wheel in the middle of the front axle: the bicycle
# model's angle, which ego and Nav2 use. With Ackermann steering both front wheels point
# at one turning centre on the rear axle's line, so the inner wheel turns further and the
# outer less (docs/measure-the-car.md M5 measures both):
#
#     cot(outer) - cot(inner) = track / wheelbase,   cot(centre) = (cot(inner) + cot(outer)) / 2


def wheel_angles(v, centre):
    """Return (inner, outer) front wheel angles (rad, >= 0) for a centre angle (rad)."""
    c = abs(centre)
    if c == 0.0:
        return 0.0, 0.0
    radius = v['wheelbase'] / math.tan(c)       # rear axle centre to the turning centre
    half = v['track'] / 2.0
    return (math.atan2(v['wheelbase'], radius - half),
            math.atan2(v['wheelbase'], radius + half))


def centre_angle(v, inner, outer):
    """Return the centre (bicycle) angle from both measured front wheel angles (rad)."""
    if inner <= 0.0 or outer <= 0.0:
        raise ValueError('measure both wheels turned the same way, each > 0')
    return math.atan(2.0 / (1.0 / math.tan(inner) + 1.0 / math.tan(outer)))


def footprint_points(v):
    """Return the body outline as [x, y] corners in base_link, front-left first."""
    body = v['body']
    rear = -body['rear_overhang']
    front = rear + body['length']
    half = body['width'] / 2.0
    return [[front, half], [front, -half], [rear, -half], [rear, half]]


# The car as its own lidar sees it: the body and every sensor mounted on it, widened by a
# margin. Gazebo's lidar (3 cm of range noise) put about 3 % of its hits on the car's own
# roof corners and front cameras just outside a box flush with the body; over a drive
# they drew a ghost double line 1.5 m up in NDT's map (found 30 Oct). 0.15 m is 5 sigma of
# that noise, and covers a sensor's own housing (the URDF draws each one 8 cm across).
SELF_MARGIN = 0.15      # m, each side
SENSOR_HALF_SIZE = 0.04  # m: half a sensor's box in the URDF (aav.urdf.xacro sensor_frame)


def self_box(cfg, margin=SELF_MARGIN):
    """
    Return the box, in base_link from above, that holds the car and its sensors.

    cfg is the whole vehicle.yaml (load()). Returns {'min': [x, y], 'max': [x, y]} (m):
    the body outline and each sensor's mount (plus SENSOR_HALF_SIZE), widened by margin.
    A lidar point inside is the car itself: NDT's scan filter and its map drop them.
    """
    (front, left), _, (rear, right), _ = footprint_points(cfg['vehicle'])
    xs, ys = [rear, front], [right, left]
    for sensor in cfg.get('sensors', {}).values():
        x, y = float(sensor['xyz'][0]), float(sensor['xyz'][1])
        xs += [x - SENSOR_HALF_SIZE, x + SENSOR_HALF_SIZE]
        ys += [y - SENSOR_HALF_SIZE, y + SENSOR_HALF_SIZE]
    return {'min': [min(xs) - margin, min(ys) - margin],
            'max': [max(xs) + margin, max(ys) + margin]}


def polygon(points):
    """Return [x, y] corners in the string form Nav2 takes for a polygon."""
    return '[' + ', '.join(f'[{x:.3f}, {y:.3f}]' for x, y in points) + ']'


def footprint(v):
    """Return the outline in the string form Nav2's costmaps take for `footprint`."""
    return polygon(footprint_points(v))


# collision_monitor's stop zone, ahead of the front bumper. At Nav2's 1 m/s, ego's 2 m/s^2
# stops the car in 0.25 m; add about 0.4 s for the radar's frame, the mux, ego and the
# brakes (0.4 m), and 0.35 m for the radar's range noise and the guessed measurements.
STOP_ZONE_AHEAD = 1.0   # m
STOP_ZONE_MARGIN = 0.2  # m each side of the body


def stop_zone_points(v, ahead=STOP_ZONE_AHEAD, margin=STOP_ZONE_MARGIN):
    """Return the stop zone's corners: from the front bumper to `ahead` past it, widened."""
    body = v['body']
    front = body['length'] - body['rear_overhang']
    half = body['width'] / 2.0 + margin
    return [[front + ahead, half], [front + ahead, -half], [front, -half], [front, half]]


# The stop zone while reversing, behind the rear bumper. Reversing is at most
# max_reverse_speed (0.5 m/s): ego's 2 m/s^2 stops it in 0.06 m, 0.4 s of delay adds 0.2 m;
# the rest is margin for the lidar's noise and a guessed rear overhang.
STOP_ZONE_BEHIND = 1.0  # m


def rear_stop_zone_points(v, behind=STOP_ZONE_BEHIND, margin=STOP_ZONE_MARGIN):
    """Return the reversing stop zone's corners: from the rear bumper to `behind` past it."""
    body = v['body']
    rear = -body['rear_overhang']
    half = body['width'] / 2.0 + margin
    return [[rear, half], [rear, -half], [rear - behind, -half], [rear - behind, half]]


# What can see behind the car, for collision_monitor's reversing zone: the roof lidar
# (all round), and the rear camera's detections (camera_obstacles, rear_camera=True: its
# detector reads the rear picture). Not the radar: it faces forward. Not camera_obstacles
# alone: by default it reads the front left camera only.
SEES_BEHIND = ('lidar', 'rear_camera')


def blind_behind(reversing, **sensors):
    """
    Why navigation must not reverse with these sensors, or None if it may.

    sensors: name=True for each one running (lidar=..., radar=..., rear_camera=...).
    """
    if not reversing or any(sensors.get(name) for name in SEES_BEHIND):
        return None
    return ('nothing sees behind the car (the radar faces forward): navigation stays forward '
            "only. Start the lidar (or the rear camera's obstacles) to let it reverse")


# The lidar's obstacles: what lies between these heights above the road (base_link's z).
# Below: the road itself, kerbs, and the ground the lidar sees as its beams tilt with the
# car (0.3 m is the ground 10 m away, with the car pitched 1.7 degrees). Above the car's
# roof by more than OVERHEAD_MARGIN: branches, signs, a garage door the car passes under.
GROUND_CLEARANCE = 0.3  # m
# m: how far the planner's copy of the lidar's layer marks (the follower's: 12 m). A box
# parked in the lane was first planned round 7-11 m ahead at 2.5 m/s (the global costmap
# and the plan each once a second), too late for a gentle pass (16 Nov). Not further: the
# ground at 20 m is 0.6 m up with the car pitched 1.7 degrees.
PLANNER_SEES = 18.0
# s: how long the planner's copy of the lidar keeps each marking scan (14 Dec). With only
# the newest, a car parked 17 m off came and went between the global costmap's updates (a
# far face hit by a few beams), so IsPathValid sometimes found the old path clear for 9 s.
PLANNER_REMEMBERS = 2.0
# m: with the one voxel map (voxel_map), how far the planner sees: past PLANNER_SEES the map's
# coarse 0.5 m cubes (/perception/voxel_map/far, from VOXEL_FAR_FROM), fine near and coarse
# far (TODO 22). The band is cut over the fitted road, not base_link's height, so the
# ground rising at 20 m isn't an obstacle. The live map holds points out to the band's
# range_max (30 m).
VOXEL_FAR_FROM = 12.0
VOXEL_FAR_TO = 30.0
OVERHEAD_MARGIN = 0.5   # m above the body's height


def obstacle_heights(v):
    """Return (lowest, highest) m above the road that counts as an obstacle for the lidar."""
    return GROUND_CLEARANCE, float(v['body']['height']) + OVERHEAD_MARGIN


# Both EKFs let the car's command slow their speed (robot_localization's control term,
# TODO 207). With the wheels silent (a fault, a lost frame) an EKF with no speed
# measurement kept its last speed and its last acceleration: ekf_local ran on 15 m while
# the car stood, and map -> odom jumped 10 m back when the wheels came back (the
# follower's path then lay outside its costmap, and goals failed). Now a command below the
# speed slows the prediction toward it (or to 0 once the command is silent
# EKF_CONTROL_TIMEOUT s: twist_mux's locks send nothing), at EKF_CONTROL_GAIN (1/s) and at
# most the car's max_brake. A command above the speed never speeds the prediction up
# (acceleration limit 0): the car answers late (its actuators' lag), and a prediction
# that ran ahead of wheels saying 0 dragged the position metres on (tried, 17 Nov). The
# wheels, when they speak, still decide.
EKF_CONTROL_TOPIC = '/control/cmd_vel'
EKF_CONTROL_TIMEOUT = 0.5
EKF_CONTROL_GAIN = 2.0


def ekf_control_params(cfg):
    """
    Return robot_localization's control term for both EKFs, from vehicle.yaml's actuators.

    Only the forward speed (vx) follows the command, and only down: acceleration limit 0,
    deceleration up to max_brake. The turn is the IMU's. Six values each (vx, vy, vz,
    vroll, vpitch, vyaw), as robot_localization wants.
    """
    brake = float(cfg['actuators']['max_brake'])
    return {'use_control': True, 'stamped_control': True,
            'control_timeout': EKF_CONTROL_TIMEOUT,
            'control_config': [True, False, False, False, False, False],
            'acceleration_limits': [0.0] + [1.0] * 5,
            'acceleration_gains': [EKF_CONTROL_GAIN] + [1.0] * 5,
            'deceleration_limits': [brake] + [1.0] * 5,
            'deceleration_gains': [EKF_CONTROL_GAIN] + [1.0] * 5}


def ego_params(cfg):
    """Return what ego takes from vehicle.yaml (the whole file): its geometry and its body."""
    v, act = cfg['vehicle'], cfg['actuators']
    return {
        'wheelbase': float(v['wheelbase']),
        'max_steering_angle': float(v['max_steering_angle']),
        'max_reverse_speed': float(v['max_reverse_speed']),
        'mass': float(v['mass']),
        'track': float(v['track']),
        'cg_height': float(v['centre_of_mass']['height']),
        'tyre_grip': float(v['tyre_grip']),
        'full_throttle_accel': float(act['max_accel']),
        'full_brake_decel': float(act['max_brake']),
    }


def speed_loop_model(cfg):
    """
    Return the bridge's pi loop's car model from vehicle.yaml (the whole file).

    The car's push and brake and its drag (actuators:), and on stands how many times faster
    the free wheels answer: mass / free_wheel_mass (speed_loop.stands_gain; TODO 285).
    """
    v, act = cfg['vehicle'], cfg['actuators']
    free = float(v['free_wheel_mass'])
    if not free > 0.0:
        raise ValueError(f'vehicle.yaml free_wheel_mass {free}: above 0 kg')
    model = {f'speed_loop.{k}': float(act[k]) for k in ('max_accel', 'max_brake', 'drag')}
    model['speed_loop.stands_gain'] = float(v['mass']) / free
    return model


def centre_of_mass(v, front, rear, front_lifted=None, lift=None):
    """
    Return the centre of mass from the scales: (x ahead of the rear axle, height), m.

    front, rear: the weight on each axle, level (docs/measure-the-car.md, M7; any unit).
    front_lifted, lift: the front axle again with both rear wheels on blocks `lift` m high
    (M7b). Without them the height is None.

    Level, the front axle carries the share of the weight that x is of the wheelbase.
    Lifted, the car tips forward by asin(lift / L), and a centre of mass h - r above the
    axles moves (h - r) tan(tilt) forward, so the front gains W (h - r) tan(tilt) / L.
    """
    L, total = float(v['wheelbase']), float(front + rear)
    x = L * front / total
    if front_lifted is None or not lift:
        return x, None
    tilt = math.asin(lift / L)
    r = float(v['wheel_diameter']) / 2.0
    return x, r + L * (front_lifted - front) / (total * math.tan(tilt))


def spine_params(v):
    return {
        'wheelbase': float(v['wheelbase']),
        'track': float(v['track']),
    }


def reverse_limit(v, reversing):
    """Return the lowest speed Nav2 may command (m/s): -max_reverse_speed, or 0 forward only."""
    return -float(v['max_reverse_speed']) if reversing else 0.0


# The planner plans turns this much wider than the car's tightest, so the controller has
# steering left to stay on the path. At full lock in the plan, both controllers cut the last
# turn before a goal, arrived 0.5 m off and facing wrong, and drove round again (22 Oct).
PLAN_TURN_MARGIN = 1.25


def plan_turning_radius(v):
    """Return the turning radius the planner plans with (m): full lock, PLAN_TURN_MARGIN wider."""
    return min_turning_radius(v) * PLAN_TURN_MARGIN


def s_bend_length(radius, offset):
    """
    Return how far ahead (m) a car needs to step `offset` m sideways and face the same way.

    Two arcs of `radius`, one each way: the shortest forward move that does it. Beyond
    2 x radius sideways it can't be done this way: it's a loop (math.inf).
    """
    d = abs(offset)
    if d > 2.0 * radius:
        return math.inf
    return math.sqrt(4.0 * radius * d - d * d)


def final_approach(v):
    """
    Return how near the goal (m) Nav2 must keep its path rather than plan again (TODO 17).

    Planned from a few metres out, a little off the approach line, a car's path to the
    goal's heading is a loop: an S-bend back onto the line needs more room ahead than is
    left. The worst S-bend, 2 turning radii sideways, needs 2 radii ahead: within that,
    a new path may be a loop, so the behaviour trees keep the one they have.
    """
    r = plan_turning_radius(v)
    return s_bend_length(r, 2.0 * r)


# How often the navigator plans a to-pose goal again (Hz): Nav2's own tree's 1 Hz. The
# wiggle's second test (TODO 149) plans once per goal: REPLAN_ONCE_HZ, once in about three
# hours (navigator_params' replan_period).
REPLAN_HZ = 1.0
REPLAN_ONCE_HZ = 1e-4

# Where the navigator's replan for the same goal starts (replan_from:=, 29 Nov): path, from
# the old path 2 m ahead of the car (REJOIN_AHEAD), while the car is within REJOIN_MAX_GAP
# of it, so a follower's error is taken out, not kept (docs/history/
# league-results-2026-11-29.md, "Straight lines"; the default since 3 Dec, Ben, 2 Dec:
# "replan_from:=path should be the default then"); car, from the car (Nav2's trees), the
# fallback.
REPLAN_FROM = ('car', 'path')
DEFAULT_REPLAN_FROM = 'path'
REJOIN_AHEAD = 2.0
REJOIN_MAX_GAP = 1.5
# m: a plan from the old path that is longer than the old path's rest by more than this
# (a loop to make the goal's heading, from 2 m on) is dropped for one from the car.
REJOIN_MAX_DETOUR = 2.0


def check_replan_from(name):
    """Return replan_from:= checked: car or path; empty gives DEFAULT_REPLAN_FROM."""
    name = (name or DEFAULT_REPLAN_FROM).strip().lower()
    if name not in REPLAN_FROM:
        raise ValueError(f'replan_from:={name}: one of {", ".join(REPLAN_FROM)}')
    return name


# The planner's goal snap (goal_snap:=, 29 Nov): off, the asked goal (Nav2's way, the
# default); line, a challenger: a goal ahead, facing the car's way and less than one cell
# beside the car's line is planned to the point on that line, so the lattice doesn't
# swerve near it (aav_planner's snap.rs; docs/history/league-results-2026-11-29.md, "The goal
# snap"). The navigator still judges arrival against the asked goal.
GOAL_SNAPS = ('off', 'line')
DEFAULT_GOAL_SNAP = 'off'


def check_goal_snap(name):
    """Return goal_snap:= checked: off or line; empty gives DEFAULT_GOAL_SNAP."""
    name = (name or DEFAULT_GOAL_SNAP).strip().lower()
    if name not in GOAL_SNAPS:
        raise ValueError(f'goal_snap:={name}: one of {", ".join(GOAL_SNAPS)}')
    return name


# NDT matched into ekf_global (ndt_ekf:=). auto, the default since 3 Dec (Ben, 3 Dec: "Yes,
# default with a map"): on wherever the world or the car has an NDT map, off (the GPS and
# the EKF alone) where it doesn't. true and false given by hand win; the launch refuses
# true without its map. The lot's scores: docs/history/league-results-2026-12-03.md.
NDT_EKF_CHOICES = ('auto', 'true', 'false')
DEFAULT_NDT_EKF = 'auto'


def ndt_watched(ndt_ekf, gps):
    """
    Return whether pose_check watches NDT against the GPS: both of them feed ekf_global.

    One rule for the node (localization.launch.py) and the sensor watchdog's input (the
    car's launch and the sim's), so neither runs without the other (the audit's A19).
    """
    return bool(ndt_ekf and gps)


def check_ndt_ekf(value, ndt_map, present, where, blocked=''):
    """
    Return (on, line): whether ekf_global takes NDT's pose, and one line saying why.

    value: ndt_ekf:= (empty is auto). ndt_map: NDT's map for this world or car, '' where
    there is none. present: whether that file is there. where: the world or the car, for
    the line. blocked: why NDT can't run here even with a map ('' when it can), such as
    'no lidar'. Only auto looks at the map; true and false are taken as given.
    """
    value = (value or DEFAULT_NDT_EKF).strip().lower()
    if value not in NDT_EKF_CHOICES:
        raise ValueError(f'ndt_ekf:={value}: one of {", ".join(NDT_EKF_CHOICES)}')
    if value == 'true':
        return True, f'NDT on: {ndt_map or "(no map)"} (ndt_ekf:=true)'
    if value == 'false':
        return False, 'NDT off: ndt_ekf:=false (the GPS and the EKF alone)'
    if not (ndt_map and present):
        return False, f'NDT off: no NDT map for {where}'
    if blocked:
        return False, f'NDT off: {blocked} ({where} has its map, {ndt_map})'
    return True, f'NDT on: {ndt_map}'


# The car's lane map (car.launch.py lane_map:=, 13 Dec): the lanes.yaml its lane parts read,
# found as NDT's map is (ndt_ekf:=auto): with the file, the stack's lane parts run (the lane
# pose, the lane-centre route, the road ahead on the lane, the map's stop lines); without
# it each falls back to its champion's way, said in one line. Never required. Empty: where
# pixi run campus --to-orin copies the campus's; none (or false, off): no lane map.
CAR_LANE_MAP = '~/aav/maps/campus/lanes.yaml'
NO_LANE_MAP = ('none', 'false', 'off')


def car_lane_map(given, exists=os.path.isfile):
    """
    Return (the car's lanes.yaml, why there is none): one of the two is ''.

    given: lane_map:= (empty: CAR_LANE_MAP; none, false or off: no lane map). A path that
    isn't there is no lane map, not an error: the car still starts.
    """
    given = str(given or '').strip()
    if given.lower() in NO_LANE_MAP:
        return '', f'lane_map:={given}'
    path = os.path.expanduser(given or CAR_LANE_MAP)
    if exists(path):
        return path, ''
    return '', f'no lane map at {path} (pixi run campus --to-orin)'


# The car's campus tiles: the link pixi run campus --to-orin copies as a real folder.
CAR_TILES = '~/aav/maps/campus/chunks'
NO_CHUNKS = ('off', 'false', 'none')


def car_ndt_chunks(given, ndt_map='', tiles=None):
    """
    Return ndt_chunks:= for the car's NDT: '' for none, else the NDT layer's real folder.

    given: ndt_chunks:= (off, false or none: none; a folder: it). Empty, with no ndt_map:=
    given: the campus tiles' ndt/ (`CAR_TILES`, the map joiner's G1: one tiles folder on
    the car) when they are there, else none; with ndt_map:= given, its whole map. The
    link is resolved once, and a folder that is not approved is refused
    (tiles_link.LinkError, a ValueError). It turns NDT on by itself only with
    ndt:=true (or ndt_ekf:=true): ndt_ekf:=auto still waits for ndt_map:=.
    """
    from aav_description import tiles_link
    given = str(given or '').strip()
    if given.lower() in NO_CHUNKS:
        return ''
    if given:
        return str(tiles_link.resolve_tiles_path(given))
    if str(ndt_map or '').strip():
        return ''
    folder = os.path.expanduser(tiles or CAR_TILES)
    if not os.path.isfile(os.path.join(folder, 'chunks.yaml')):
        return ''
    return str(tiles_link.resolve_tiles_path(os.path.join(folder, 'ndt')))


def car_lane_parts(picks, lane_map, why=''):
    """
    Return (the lane parts' launch values, one line for the log) for the car.

    picks: the resolved switches (lane_pose, lane_route, behaviour, lane_costs,
    lane_source: 'true'/'false' and a source name). lane_map: the lanes.yaml ('' for
    none); why: why there is none. The values: lane_pose (bool), and the lanes.yaml each
    of lane_route, lane_map (the road ahead's line), map_stops and lane_costs reads, ''
    where it is off. Without the map each part picked falls back to the champion's way.
    """
    def on(name):
        return str(picks.get(name, 'false')).strip().lower() == 'true'

    wanted = {'lane_pose': on('lane_pose'), 'lane_route': on('lane_route'),
              'road ahead': on('behaviour'),
              'lane_costs': on('lane_costs') and picks.get('lane_source', 'map') != 'camera'}
    have = bool(lane_map)
    values = {'lane_pose': wanted['lane_pose'] and have,
              'lane_route': lane_map if wanted['lane_route'] else '',
              'lane_map': lane_map if wanted['road ahead'] else '',
              'map_stops': lane_map if wanted['road ahead'] else '',
              'lane_costs': lane_map if wanted['lane_costs'] else ''}
    picked = [name for name, want in wanted.items() if want]
    if not picked:
        return values, f'lane map: {lane_map or "none"}, no lane part picked'
    if have:
        return values, f'lane map: {lane_map}: {", ".join(picked)} on it'
    fallback = {'lane_pose': 'lane_pose off (the EKF without it)',
                'lane_route': 'lane_route off (the lattice alone)',
                'road ahead': "the road ahead on /plan's line, no map stop lines",
                'lane_costs': 'no lane costs from the map'}
    return values, f'lane map: none ({why}): ' + ', '.join(fallback[p] for p in picked)


def car_costmap_chunks(given, map_yaml):
    """
    Return costmap_chunks:= for the car's navigation: '' for the whole map, else a folder.

    off (false, empty): the whole map. auto (true): the chunks/ folder beside map:= when
    it has a chunks.yaml (pixi run campus makes the campus's), else the whole map: the
    car's default map is empty, so there it is the whole (empty) map, as before 13 Dec.
    Anything else: that folder.
    """
    given = str(given or '').strip()
    if given.lower() in ('', 'off', 'false'):
        return ''
    if given.lower() in ('auto', 'true'):
        folder = os.path.join(os.path.dirname(os.path.abspath(map_yaml)), 'chunks')
        return folder if os.path.isfile(os.path.join(folder, 'chunks.yaml')) else ''
    return given


# The path follower (tracker:=): it serves follow_path. mpc, the only one since 15 Dec
# (Ben: "commit to the path"), is aav_mpc's node (Rust): the one MPC with its barriers
# (3 Dec, docs/designs/2026-12-03_one-mpc.md). The switch stays so a new one can join it.
# MPPI (aav_mppi, Nav2's MPPI ported, the champion from 17 Nov to 13 Dec) went on 15 Dec
# (git tag save/mppi-2026-12-15; its scores in docs/history/league-results-2026-12-13.md).
# Nav2's controller_server went with Nav2 (17 Nov), Regulated Pure Pursuit with it;
# pure_pursuit, stanley and lqr on 26 Nov (Ben:
# "aren't used really at all"; git tag save/trackers-stanley-lqr-pp-2026-11-26); the
# Python MPCs (aav_track's mpc, mpc_full, mpc_lag) on 3 Dec (git tag save/mpc-variants);
# the data-driven MPC (aav_mpc_data) on 13 Dec (Ben; git tag save/mpc-data).
TRACKERS = ('mpc',)
DEFAULT_TRACKER = 'mpc'
# The trackers that drive forwards only: refused with reversing:=true. None: mpc reverses
# since 20 Nov (TODO 213: each backwards stretch mirrored, aav_mpc's gears.rs).
FORWARD_ONLY_TRACKERS = ()


def check_tracker(tracker, reversing=False):
    """Return the tracker's name (lower case), or raise ValueError saying what to pick."""
    name = str(tracker).strip().lower()
    if name not in TRACKERS:
        raise ValueError(f'tracker:={tracker}: pick one of {", ".join(TRACKERS)}')
    if name in FORWARD_ONLY_TRACKERS and reversing:
        raise ValueError(f'tracker:={name} drives forwards only: add reversing:=false '
                         "(the planner would plan reversing it can't follow)")
    return name


# Whose costmaps (costmap:=, docs/own-costmap.md): own (aav_costmap), the only one since
# Nav2's went (17 Nov, TODO 184); the switch stays so a challenger can join it. Its raw
# local costmap; its local costmap, for the screens' look ahead.
COSTMAPS = ('own',)
DEFAULT_COSTMAP = 'own'
COSTMAP_RAW_TOPICS = {'own': '/drivers/nav/costmap/local_raw'}
LOCAL_COSTMAP_TOPIC = '/drivers/nav/costmap/local'
GLOBAL_COSTMAP_GRID_TOPIC = '/drivers/nav/costmap/global'


def check_costmap(costmap):
    """Return the costmap's name (lower case), or raise ValueError saying what to pick."""
    name = str(costmap).strip().lower()
    if name not in COSTMAPS:
        raise ValueError(f'costmap:={costmap}: pick one of {", ".join(COSTMAPS)}')
    return name


# Whose navigator (navigator:=, docs/own-navigator.md): own (aav_navigator), the only one
# since bt_navigator and waypoint_follower went with Nav2 (17 Nov). It serves the four
# actions under Nav2's own names, so no goal sender changed.
NAVIGATORS = ('own',)
DEFAULT_NAVIGATOR = 'own'
NAVIGATOR_ACTIONS = ('navigate_to_pose', 'navigate_through_poses', 'follow_waypoints',
                     'follow_gps_waypoints')


def check_navigator(navigator):
    """Return the navigator's name (lower case), or raise ValueError saying what to pick."""
    name = str(navigator).strip().lower()
    if name not in NAVIGATORS:
        raise ValueError(f'navigator:={navigator}: pick one of {", ".join(NAVIGATORS)}')
    return name


# Whose velocity smoother (smoother:=, docs/own-smoother.md): own (aav_smoother's
# car_smoother: the turn rate from where the wheels can be), the only one since Nav2's
# velocity_smoother went (17 Nov). It runs under that node name and reads its block.
SMOOTHERS = ('own',)
DEFAULT_SMOOTHER = 'own'


def check_smoother(smoother):
    """Return the smoother's name (lower case), or raise ValueError saying what to pick."""
    name = str(smoother).strip().lower()
    if name not in SMOOTHERS:
        raise ValueError(f'smoother:={smoother}: pick one of {", ".join(SMOOTHERS)}')
    return name


# Which voxels node cuts the lidar into cubes (voxels:= or screen_cubes:=, voxels_impl:=):
# rust (aav_voxels, the default since 9 Dec: the same node name, topics and answers as
# the Python, about 8 times faster). The Python (aav_voxels_py) went on 15 Dec (git tag
# save/python-fallbacks-2026-12-15). The switch stays, a hook.
VOXELS_IMPLS = {'rust': 'aav_voxels'}
DEFAULT_VOXELS_IMPL = 'rust'


def check_voxels_impl(impl):
    """Return the voxels node's language (lower case), or raise ValueError saying what to pick."""
    name = str(impl).strip().lower()
    if name not in VOXELS_IMPLS:
        raise ValueError(f'voxels_impl:={impl}: pick one of {", ".join(VOXELS_IMPLS)}')
    return name


# Which lidar_scan flattens the lidar (lidar:=true, lidar_impl:=): rust (aav_lidar, the
# default since 17 Nov: the same node name, topics and ranges, 2 % of a core against 5 %).
# The Python node (aav_lidar's) went on 22 Nov (tag save/python-fallbacks-1); aav_lidar
# keeps scan.py and ground.py, which other code imports. The switch stays, a hook.
LIDAR_IMPLS = {'rust': 'aav_lidar'}
DEFAULT_LIDAR_IMPL = 'rust'


def check_lidar_impl(impl):
    """Return lidar_scan's language (lower case), or raise ValueError saying what to pick."""
    name = str(impl).strip().lower()
    if name not in LIDAR_IMPLS:
        raise ValueError(f'lidar_impl:={impl}: pick one of {", ".join(LIDAR_IMPLS)}')
    return name


# Which AMCL runs (amcl:=true, amcl_impl:=): rust (aav_amcl, the default since 18 Nov,
# TODO 231: stock's topics, parameters and frames, a plain node). Stock nav2_amcl, the last
# of Nav2, went on 20 Nov (TODO 232, tag save/nav2-amcl); the switch stays, a hook.
AMCL_IMPLS = {'rust': 'aav_amcl'}
DEFAULT_AMCL_IMPL = 'rust'


def check_amcl_impl(impl):
    """Return which AMCL runs (lower case), or raise ValueError saying what to pick."""
    name = str(impl).strip().lower()
    if name not in AMCL_IMPLS:
        raise ValueError(f'amcl_impl:={impl}: pick one of {", ".join(AMCL_IMPLS)}')
    return name


# Which things node tracks the cubes (things:=true, things_impl:=): rust (aav_things,
# the default since 17 Nov: the same node name, topics, parameters and things, 1.5 % of a
# core against 7.5 %). The Python went on 20 Nov (tag save/python-things); the switch
# stays, a challenger's hook.
THINGS_IMPLS = {'rust': 'aav_things'}
DEFAULT_THINGS_IMPL = 'rust'


def check_things_impl(impl):
    """Return the things node's language (lower case), or raise ValueError: what to pick."""
    name = str(impl).strip().lower()
    if name not in THINGS_IMPLS:
        raise ValueError(f'things_impl:={impl}: pick one of {", ".join(THINGS_IMPLS)}')
    return name


# The lidar group (aav_lidar_group's lidar_group; navigation.launch.py lidar_group:=true,
# the default since 13 Dec, docs/designs/2026-12-13_lidar-merge.md): the nodes it can run
# in one program, by name, each with the package whose node it is.
LIDAR_GROUP = {'lidar_scan': 'aav_lidar', 'voxels': 'aav_voxels', 'things': 'aav_things',
               'radar_clusters': 'aav_radar_clusters'}


# Which object detector runs (aav_detector's detector.launch.py; sim, lab and car
# detector_impl:=): rust (aav_detector: RF-DETR through Core ML itself on a Mac, ONNX
# Runtime elsewhere: TensorRT, then CUDA, then the CPU on the Orin). The only one since 17
# Dec (TODO 2a: the Python detector, aav_detector_py, removed; tag
# save/camera-stream-detector-py-2026-12-17). auto, the old default, means rust. The
# switch stays, a hook.
DETECTOR_IMPLS = {'rust': 'aav_detector'}
DEFAULT_DETECTOR_IMPL = 'rust'
PYTHON_DETECTOR_GONE = ('the Python detector (aav_detector_py) was removed on 17 Dec (tag '
                        'save/camera-stream-detector-py-2026-12-17)')


def check_detector_impl(impl):
    """Return the detector's language: rust (auto and empty mean rust); else a ValueError."""
    name = str(impl).strip().lower()
    if name in ('', 'auto'):
        return 'rust'
    if name == 'python':
        raise ValueError(f'detector_impl:={impl}: {PYTHON_DETECTOR_GONE}: pick rust')
    if name not in DETECTOR_IMPLS:
        raise ValueError(f'detector_impl:={impl}: pick rust (or auto)')
    return name


# The detector's model files, from the repository's root: Core ML's package on a Mac
# (Core ML itself), the ONNX file elsewhere (ONNX Runtime). tools/export_model.py makes both.
DETECTOR_ONNX = 'models/rf-detr-nano.onnx'
DETECTOR_PACKAGE = 'models/rf-detr-nano.mlpackage'
DETECTOR_MODELS = ('.onnx', '.mlpackage', '.mlmodel', '.mlmodelc')


def detector_models(model, platform):
    """
    Return the model files the detector may read, best first.

    model:= if given, else this computer's own (a Mac: the Core ML package, then the ONNX
    file; elsewhere the ONNX).

    A model it can't read (YOLO's .pt, PyTorch's .pth, a TensorRT .engine: the Python
    detector's) is a ValueError, saying how to make one it can.
    """
    model = str(model).strip()
    if model:
        if not model.lower().endswith(DETECTOR_MODELS):
            raise ValueError(f'model:={model}: the detector reads RF-DETR as an .onnx (or, on a '
                             'Mac, an .mlpackage): pixi run -e ml python3 '
                             'tools/export_model.py --format onnx. '
                             f'{PYTHON_DETECTOR_GONE}, and with it .pth, .pt and .engine')
        return [model]
    if platform == 'darwin':
        return [DETECTOR_PACKAGE, DETECTOR_ONNX]
    return [DETECTOR_ONNX]


# Linux: where the detector's ONNX Runtime library is looked for (aav_detector opens it
# when it starts, ort's load-dynamic: nothing is linked). ORT_DYLIB_PATH, when set, wins.
# The car kit's (car_install.sh: the Jetson build, TensorRT and CUDA in) first.
ORT_DYLIB_ENV = 'ORT_DYLIB_PATH'
ONNXRUNTIME_LIB = 'libonnxruntime.so'


def onnxruntime_places(home, root, conda_prefix=''):
    """Return where a libonnxruntime.so is looked for, in order (absolute paths)."""
    places = [os.path.join(home, 'aav-jazzy', 'onnxruntime', 'lib', ONNXRUNTIME_LIB),
              os.path.join(root, 'vendor', 'onnxruntime', 'lib', ONNXRUNTIME_LIB)]
    if conda_prefix:
        places.append(os.path.join(conda_prefix, 'lib', ONNXRUNTIME_LIB))
    places += [os.path.join(d, ONNXRUNTIME_LIB) for d in (
        '/usr/local/lib', '/usr/lib/aarch64-linux-gnu', '/usr/lib/x86_64-linux-gnu', '/usr/lib')]
    return places


def onnxruntime_library(environ, home, root, exists=os.path.exists):
    """
    Return (the libonnxruntime.so to open, where it came from), or ('', why none).

    ORT_DYLIB_PATH if set (it must exist), else the first of onnxruntime_places.
    """
    given = str(environ.get(ORT_DYLIB_ENV, '')).strip()
    if given:
        if exists(given):
            return given, ORT_DYLIB_ENV
        return '', f'{ORT_DYLIB_ENV}={given}: no such file'
    for place in onnxruntime_places(home, root, environ.get('CONDA_PREFIX', '')):
        if exists(place):
            return place, place
    return '', (f'no ONNX Runtime library ({ONNXRUNTIME_LIB}): the car kit puts the Jetson '
                'build in ~/aav-jazzy/onnxruntime (docs/onnx.md); or set '
                f'{ORT_DYLIB_ENV}')


def detector_problem(platform, built, models, exists, runtime_why=''):
    """
    Return why the detector can't run here, or ''.

    built: aav_detector's detector is installed. models: detector_models's list, made
    absolute; the first that exists is the one it reads. runtime_why: off a Mac,
    onnxruntime_library's reason ('' when found); a Mac has ONNX Runtime linked in.
    """
    if not built:
        return 'aav_detector is not built here (pixi run build)'
    if not any(exists(m) for m in models):
        return (f'{" or ".join(models)} is missing. Make it with pixi run -e ml python3 '
                'tools/export_model.py --format onnx (a Mac: --format coreml), or '
                'pixi run get models')
    if platform != 'darwin' and runtime_why:
        return runtime_why
    return ''


# Which ego runs (ego.launch.py, car.launch.py, sim.launch.py ego_impl:=): rust
# (aav_ego: ego and look_ahead in one process; the default on the car and in the
# simulator, Ben, 16 Nov). The Python nodes (aav_ego's two) went on 22 Nov (tag
# save/python-fallbacks-1); aav_ego keeps the launch file, the config and the maths.
# The switch stays, a hook.
EGO_IMPLS = {'rust': 'aav_ego'}
DEFAULT_EGO_IMPL = 'rust'
# The simulator's default: the car's since 16 Nov (the name stays for sim.launch.py).
SIM_DEFAULT_EGO_IMPL = DEFAULT_EGO_IMPL


def check_ego_impl(impl):
    """Return ego's language (lower case), or raise ValueError saying what to pick."""
    name = str(impl).strip().lower()
    if name not in EGO_IMPLS:
        raise ValueError(f'ego_impl:={impl}: pick one of {", ".join(EGO_IMPLS)}')
    return name


# Which behaviour node runs, with behaviour:=true (navigation.launch.py, car.launch.py,
# sim.launch.py behaviour_impl:=): rust (aav_behaviour, the default on the car and in
# the simulator, Ben, 16 Nov). The Python went on 20 Nov (tag save/python-behaviour); the
# switch stays, a challenger's hook.
BEHAVIOUR_IMPLS = {'rust': 'aav_behaviour'}
DEFAULT_BEHAVIOUR_IMPL = 'rust'
# The simulator's default: the car's since 16 Nov (the name stays for sim.launch.py).
SIM_DEFAULT_BEHAVIOUR_IMPL = DEFAULT_BEHAVIOUR_IMPL


# Which sensor watchdog runs (watchdog.launch.py, car.launch.py, sim.launch.py
# watchdog_impl:=): rust (aav_watchdog, the default since Ben decided, 16 Nov:
# "watchdog in rust sure"). The Python went on 20 Nov (tag save/python-safety-nodes); the
# switch stays, a challenger's hook.
WATCHDOG_IMPLS = {'rust': 'aav_watchdog'}
DEFAULT_WATCHDOG_IMPL = 'rust'


def check_watchdog_impl(impl):
    """Return the sensor watchdog's language (lower case), or raise ValueError: what to pick."""
    name = str(impl).strip().lower()
    if name not in WATCHDOG_IMPLS:
        raise ValueError(f'watchdog_impl:={impl}: pick one of {", ".join(WATCHDOG_IMPLS)}')
    return name


# Which sensor mux and output mux run (io_mux.launch.py, car.launch.py, sim.launch.py
# io_mux_impl:=): rust (aav_io_mux, the default on the car and in the simulator since
# Ben decided, 17 Nov: "Rust tomorrow ... I don't think we want to do this again later").
# The Python nodes (aav_io_mux's) went on 22 Nov (tag save/python-fallbacks-1); that
# package keeps the launch file and the rules. Both muxes switch together; the switch
# stays, a hook.
IO_MUX_IMPLS = {'rust': 'aav_io_mux'}
DEFAULT_IO_MUX_IMPL = 'rust'


def check_io_mux_impl(impl):
    """Return the muxes' language (lower case), or raise ValueError: what to pick."""
    name = str(impl).strip().lower()
    if name not in IO_MUX_IMPLS:
        raise ValueError(f'io_mux_impl:={impl}: pick one of {", ".join(IO_MUX_IMPLS)}')
    return name


# Which legacy_uart_bridge runs (legacy.launch.py, car.launch.py, sim.launch.py esp32:=true;
# legacy_impl:=): rust (aav_legacy, the default since Ben decided, 17 Nov: "Rust
# tomorrow ... I don't think we want to do this again later"). legacy_impl:=python went on
# 15 Dec (Ben: one path); the Python bridge itself on 17 Dec, its package (aav_legacy_py)
# folded into aav_legacy (tag save/legacy-py-2026-12-17b). A hook.
LEGACY_IMPLS = {'rust': 'aav_legacy'}
DEFAULT_LEGACY_IMPL = 'rust'


def check_legacy_impl(impl):
    """Return the UART bridge's language (lower case), or raise ValueError: what to pick."""
    name = str(impl).strip().lower()
    if name not in LEGACY_IMPLS:
        raise ValueError(f'legacy_impl:={impl}: pick one of {", ".join(LEGACY_IMPLS)}')
    return name


# Which rc_driver runs (rc.launch.py, legacy.launch.py, car.launch.py; rc_impl:=): rust
# (aav_rc, the default since 17 Nov, with the bridge). The Python (aav_rc_py) went on
# 15 Dec (git tag save/python-fallbacks-2026-12-15). The switch stays, a hook.
RC_IMPLS = {'rust': 'aav_rc'}
DEFAULT_RC_IMPL = 'rust'


def check_rc_impl(impl):
    """Return rc_driver's language (lower case), or raise ValueError: what to pick."""
    name = str(impl).strip().lower()
    if name not in RC_IMPLS:
        raise ValueError(f'rc_impl:={impl}: pick one of {", ".join(RC_IMPLS)}')
    return name


# Which point_driver drives to one point (drive_to_point.launch.py, and the sim, bench and car
# profiles that start it; drive_to_point_impl:=): rust (aav_drive_to_point, the default
# since 18 Nov). The Python node and client (aav_drive_to_point's) went on 22 Nov (tag
# save/python-fallbacks-1); that package keeps the launch file, the config and the maths.
# The switch stays, a hook.
DRIVE_TO_POINT_IMPLS = {'rust': 'aav_drive_to_point'}
DEFAULT_DRIVE_TO_POINT_IMPL = 'rust'


def check_drive_to_point_impl(impl):
    """Return point_driver's language (lower case), or raise ValueError: what to pick."""
    name = str(impl).strip().lower()
    if name not in DRIVE_TO_POINT_IMPLS:
        raise ValueError(f'drive_to_point_impl:={impl}: pick one of '
                         f'{", ".join(DRIVE_TO_POINT_IMPLS)}')
    return name


# Which arm_when_open arms the stand-ins' spine (bench.launch.py arm:=true, ravensim.launch.py
# spine:=true; arm_when_open_impl:=): rust (aav_spine's, beside the Rust bridge, the
# default since 18 Nov). The Python (aav_spine_py's) went on 22 Nov (tag
# save/python-fallbacks-1); the switch stays, a hook.
ARM_WHEN_OPEN_IMPLS = {'rust': 'aav_spine'}
DEFAULT_ARM_WHEN_OPEN_IMPL = 'rust'


def check_arm_when_open_impl(impl):
    """Return arm_when_open's language (lower case), or raise ValueError: what to pick."""
    name = str(impl).strip().lower()
    if name not in ARM_WHEN_OPEN_IMPLS:
        raise ValueError(f'arm_when_open_impl:={impl}: pick one of '
                         f'{", ".join(ARM_WHEN_OPEN_IMPLS)}')
    return name


# Which lane_finder finds the lane lines (lane_finder.launch.py, and every profile that starts
# it: lane:=true, lane_pose:=true, the car's lane part; lane_finder_impl:=): rust
# (aav_lane_finder, the default since Ben, 18 Nov: "it helps the car stay on the correct
# side"; no OpenCV) or learned (aav_lane_finder_learned, a challenger, TODO 262b: our
# UFLD-v2-style model through ONNX Runtime, the same message; needs models/lane-ufld.onnx).
# Each one's package. The Python node (aav_lane_finder's) went on 22 Nov (tag
# save/python-fallbacks-1); that package keeps the launch file, the config and the maths.
LANE_FINDER_IMPLS = {'rust': 'aav_lane_finder', 'learned': 'aav_lane_finder_learned'}
DEFAULT_LANE_FINDER_IMPL = 'rust'


def check_lane_finder_impl(impl):
    """Return lane_finder's language (lower case), or raise ValueError: what to pick."""
    name = str(impl).strip().lower()
    if name not in LANE_FINDER_IMPLS:
        raise ValueError(f'lane_finder_impl:={impl}: pick one of '
                         f'{", ".join(LANE_FINDER_IMPLS)}')
    return name


# Which camera_stream pulls each camera Pi stream (aav_camera_stream's
# camera_stream.launch.py, the car's camera_stream part; camera_stream_impl:=): rust
# (aav_camera_stream, Ben, 18 Nov: "lets port them to rust"). It runs no model: the
# detector (aav_detector) reads its image_raw. The only one since 17 Dec (TODO 2a: the
# Python one, which ran the detector inside, removed; tag
# save/camera-stream-detector-py-2026-12-17). The switch stays, a hook.
CAMERA_STREAM_IMPLS = {'rust': 'aav_camera_stream'}
DEFAULT_CAMERA_STREAM_IMPL = 'rust'


def check_camera_stream_impl(impl):
    """Return camera_stream's language (lower case), or raise ValueError: what to pick."""
    name = str(impl).strip().lower()
    if name == 'python':
        raise ValueError(f'camera_stream_impl:={impl}: the Python camera_stream was removed '
                         'on 17 Dec (tag save/camera-stream-detector-py-2026-12-17): pick rust')
    if name not in CAMERA_STREAM_IMPLS:
        raise ValueError(f'camera_stream_impl:={impl}: pick one of '
                         f'{", ".join(CAMERA_STREAM_IMPLS)}')
    return name


# The camera stream's decoders (aav_camera_stream's stream-core decoders.rs) and the
# program each runs, for car.launch.py's check that this computer has it. '': the node
# picks (auto; gst-soft and gst-mac: the gst environment's GStreamer, or the system's).
STREAM_DECODERS = ('auto', 'ffmpeg', 'gst-nvidia', 'gst-soft', 'gst-mac')
DECODER_PROGRAMS = {'ffmpeg': 'ffmpeg', 'gst-nvidia': '/usr/bin/gst-launch-1.0'}


def decoder_program(decoder, transport='tcp', program=''):
    """Return the program a decoder runs ('' when the node picks), or raise ValueError."""
    decoder = str(decoder).strip()
    if decoder not in STREAM_DECODERS:
        gone = (" (opencv was the Python camera_stream's, removed 17 Dec)"
                if decoder == 'opencv' else '')
        raise ValueError(f'decoder:={decoder}: use one of {", ".join(STREAM_DECODERS)}{gone}')
    if str(transport).strip() not in ('tcp', 'udp'):
        raise ValueError(f'transport:={transport}: use tcp or udp')
    if decoder == 'auto':
        return ''
    return str(program).strip() or DECODER_PROGRAMS.get(decoder, '')


# Which joy_alive runs (teleop.launch.py, car.launch.py; joy_alive_impl:=): rust
# (aav_joy_alive, the default since Ben, 17 Nov: "I don't think we want to do this again
# later"). The Python went on 20 Nov (tag save/python-safety-nodes).
JOY_ALIVE_IMPLS = {'rust': 'aav_joy_alive'}
DEFAULT_JOY_ALIVE_IMPL = 'rust'

# Which joystick driver runs (teleop.launch.py, sim.launch.py, car.launch.py; joy_teleop:=):
# stock (teleop_twist_joy, the default: the steering stick is a turn rate) or ackermann
# (aav_joy_teleop, a challenger since 1 Dec: the stick is the wheels' angle, and a car
# command on /drivers/joy/car_cmd beside each twist). Both read teleop_twist_joy.yaml and
# run as teleop_twist_joy_node.
JOY_TELEOPS = {'stock': 'teleop_twist_joy', 'ackermann': 'aav_joy_teleop'}
JOY_TELEOP_EXECUTABLES = {'stock': 'teleop_node', 'ackermann': 'teleop_ackermann'}
DEFAULT_JOY_TELEOP = 'stock'
# teleop_twist_joy.yaml's settings aav_joy_teleop reads (the others are stock's only).
JOY_TELEOP_KEYS = ('publish_stamped_twist', 'frame', 'require_enable_button', 'enable_button',
                   'enable_turbo_button', 'axis_linear.x', 'scale_linear.x',
                   'scale_linear_turbo.x', 'axis_angular.yaw', 'scale_angular.yaw',
                   'inverted_reverse')


def check_joy_teleop(value):
    """Return joy_teleop:= (lower case; empty: stock), or raise ValueError: what to pick."""
    name = str(value).strip().lower() or DEFAULT_JOY_TELEOP
    if name not in JOY_TELEOPS:
        raise ValueError(f'joy_teleop:={value}: pick one of {", ".join(JOY_TELEOPS)}')
    return name


def _flat(params, prefix=''):
    """Return nested ROS parameters as one dict of dotted names ({'a': {'x': 1}}: a.x)."""
    out = {}
    for key, value in params.items():
        name = f'{prefix}{key}'
        if isinstance(value, dict):
            out.update(_flat(value, f'{name}.'))
        else:
            out[name] = value
    return out


def joy_teleop_params(teleop_yaml, cfg):
    """
    Return aav_joy_teleop's parameters: teleop_twist_joy.yaml's, and the car's.

    teleop_yaml: the whole of teleop_twist_joy.yaml. Its section is named /**/... for any
    namespace, which an rclrs node never matches (joy_alive, 18 Nov), so the launch file
    passes the values themselves. cfg: the whole of vehicle.yaml (max_steering_angle,
    wheelbase: never copied).
    """
    sections = [v['ros__parameters'] for k, v in teleop_yaml.items()
                if k.rsplit('/', 1)[-1] == 'teleop_twist_joy_node']
    if len(sections) != 1:
        raise ValueError('teleop_twist_joy.yaml: one teleop_twist_joy_node section')
    flat = _flat(sections[0])
    params = {k: flat[k] for k in JOY_TELEOP_KEYS if k in flat}
    v = cfg['vehicle']
    params.update(max_steering_angle=float(v['max_steering_angle']),
                  wheelbase=float(v['wheelbase']))
    return params


def check_joy_alive_impl(impl):
    """Return joy_alive's language (lower case), or raise ValueError: what to pick."""
    name = str(impl).strip().lower()
    if name not in JOY_ALIVE_IMPLS:
        raise ValueError(f'joy_alive_impl:={impl}: pick one of {", ".join(JOY_ALIVE_IMPLS)}')
    return name


# Which geofence, stop_hold and goal_leash run (geofence_impl:=, stop_hold_impl:=,
# goal_leash_impl:=): rust (aav_safety, the defaults since 19 Nov: Ben, 16 Nov, "lets
# remove python were possible"; the Python's answers event by event and bit by bit). The
# Python nodes went on 20 Nov (tag save/python-safety-nodes); the switches stay, hooks.
# geofence.launch.py, navigation.launch.py, car, sim and bench pass them on.
SAFETY_IMPLS = {'rust': 'aav_safety'}
GEOFENCE_IMPLS = STOP_HOLD_IMPLS = GOAL_LEASH_IMPLS = SAFETY_IMPLS
DEFAULT_GEOFENCE_IMPL = 'rust'
DEFAULT_STOP_HOLD_IMPL = 'rust'
DEFAULT_GOAL_LEASH_IMPL = 'rust'


def _check_safety_impl(argument, impl):
    name = str(impl).strip().lower()
    if name not in SAFETY_IMPLS:
        raise ValueError(f'{argument}:={impl}: pick one of {", ".join(SAFETY_IMPLS)}')
    return name


def check_geofence_impl(impl):
    """Return the geofence's language (lower case), or raise ValueError: what to pick."""
    return _check_safety_impl('geofence_impl', impl)


def check_stop_hold_impl(impl):
    """Return stop_hold's language (lower case), or raise ValueError: what to pick."""
    return _check_safety_impl('stop_hold_impl', impl)


def check_goal_leash_impl(impl):
    """Return goal_leash's language (lower case), or raise ValueError: what to pick."""
    return _check_safety_impl('goal_leash_impl', impl)


# Which gps_heading runs (localization.launch.py, gps_heading_impl:=): rust
# (aav_gps_heading, the default since 19 Nov: course.py's answers to the bit). The
# Python went on 20 Nov (tag save/python-gps-heading); the switch stays, a challenger's hook.
GPS_HEADING_IMPLS = {'rust': 'aav_gps_heading'}
DEFAULT_GPS_HEADING_IMPL = 'rust'


def check_gps_heading_impl(impl):
    """Return gps_heading's language (lower case), or raise ValueError: what to pick."""
    name = str(impl).strip().lower()
    if name not in GPS_HEADING_IMPLS:
        raise ValueError(f'gps_heading_impl:={impl}: pick one of {", ".join(GPS_HEADING_IMPLS)}')
    return name


# Which lane_pose runs (localization.launch.py with lane_pose:=true, car and sim pass it on;
# lane_pose_impl:=): rust (aav_lane_pose, the default since Ben, 13 Dec: "Lets try to
# update everything to the modern versions all in rust"; lane_fix.py's answers on shared
# vectors). The Python (aav_lane_pose_py) went on 15 Dec (git tag
# save/python-fallbacks-2026-12-15). The switch stays, a hook.
LANE_POSE_IMPLS = {'rust': 'aav_lane_pose'}
DEFAULT_LANE_POSE_IMPL = 'rust'


def check_lane_pose_impl(impl):
    """Return lane_pose's language (lower case), or raise ValueError: what to pick."""
    name = str(impl).strip().lower()
    if name not in LANE_POSE_IMPLS:
        raise ValueError(f'lane_pose_impl:={impl}: pick one of {", ".join(LANE_POSE_IMPLS)}')
    return name


# Which stop_sign_watcher runs (car.launch.py's stop_signs, sim.launch.py and
# bench.launch.py with perception; stop_sign_impl:=): rust (aav_stop_sign, the default
# since Ben, 17 Nov). The Python node (aav_detector_py's) went on 22 Nov (tag
# save/python-fallbacks-1); its rules, stop_sign.py, stay there as the Rust's yardstick.
# The switch stays, a hook.
STOP_SIGN_IMPLS = {'rust': 'aav_stop_sign'}
DEFAULT_STOP_SIGN_IMPL = 'rust'


def check_stop_sign_impl(impl):
    """Return stop_sign_watcher's language (lower case), or raise ValueError: what to pick."""
    name = str(impl).strip().lower()
    if name not in STOP_SIGN_IMPLS:
        raise ValueError(f'stop_sign_impl:={impl}: pick one of {", ".join(STOP_SIGN_IMPLS)}')
    return name


# Which localization_health runs (localization.launch.py, car.launch.py, sim.launch.py
# localization_health_impl:=): rust (aav_localization_health, the default on the car and
# in the simulator, Ben, 16 Nov: the same answers at 1.5 % of a core against 9.4 %). The
# Python went on 20 Nov (tag save/python-localization-health); the switch stays, a hook.
# Warn only, so no safety lock.
LOCALIZATION_HEALTH_IMPLS = {'rust': 'aav_localization_health'}
DEFAULT_LOCALIZATION_HEALTH_IMPL = 'rust'
# The simulator's default: the car's since 16 Nov (the name stays for sim.launch.py).
SIM_DEFAULT_LOCALIZATION_HEALTH_IMPL = DEFAULT_LOCALIZATION_HEALTH_IMPL


def check_localization_health_impl(impl):
    """Return localization_health's language (lower case), or raise ValueError: what to pick."""
    name = str(impl).strip().lower()
    if name not in LOCALIZATION_HEALTH_IMPLS:
        raise ValueError(f'localization_health_impl:={impl}: pick one of '
                         f'{", ".join(LOCALIZATION_HEALTH_IMPLS)}')
    return name


def check_behaviour_impl(impl):
    """Return the behaviour node's language (lower case), or raise ValueError: what to pick."""
    name = str(impl).strip().lower()
    if name not in BEHAVIOUR_IMPLS:
        raise ValueError(f'behaviour_impl:={impl}: pick one of {", ".join(BEHAVIOUR_IMPLS)}')
    return name


# The spine's speed loop profile the car runs (sim.launch.py and bench.launch.py
# speed_loop:=): spine-core's SpeedLoopProfile, car_model.SPEED_LOOP_PROFILES. Every node
# with a model of the car predicts with the one the simulated car runs (TODO 163): ego's
# trace (trace_speed_loop), the behaviour planner's stopping law,
# aav_mpc (mpc.speed_loop). The car's spine runs default.
DEFAULT_SPEED_LOOP = 'default'
# Trackers whose model has only the PI's law: they can't predict the LQI.
PI_ONLY_TRACKERS = ('mpc',)


def check_speed_loop(name, tracker=None):
    """
    Return a speed loop profile's name (lower case), or raise ValueError saying what to pick.

    tracker: the path follower that will predict it; mpc refuses the LQI.
    """
    profile = str(name).strip().lower()
    if profile not in SPEED_LOOP_PROFILES:
        raise ValueError(f'speed_loop:={name}: pick one of {", ".join(SPEED_LOOP_PROFILES)}')
    if tracker in PI_ONLY_TRACKERS and SPEED_LOOP_PROFILES[profile].lqi is not None:
        raise ValueError(f"speed_loop:={profile}: tracker:={tracker} models the PI's "
                         'profiles only (default, smooth, firm)')
    return profile


def check_speed_loop_model(name, car_loop, tracker=None):
    """
    Return the profile every model of the car assumes (speed_loop_model:=), or raise ValueError.

    Empty: the car's own loop (car_loop), so the models predict the car they drive. Given:
    the models plan with it while the car runs car_loop (TODO 163: car firm, models smooth).
    tracker: as check_speed_loop.
    """
    if not str(name).strip():
        return check_speed_loop(car_loop, tracker)
    try:
        return check_speed_loop(name, tracker)
    except ValueError as err:
        raise ValueError(str(err).replace('speed_loop:=', 'speed_loop_model:=', 1)) from None


def smoother_params(cfg, ego, vehicle_yaml):
    """
    Return car_smoother's car parameters (smoother:=own), beside nav2.yaml's own block.

    cfg: vehicle.yaml (load()); ego: ego.yaml's ros__parameters; vehicle_yaml: its path,
    which the node reads through the car model. The steering rate is the tighter of the
    steering actuator's (actuators.steer_rate) and ego's ramp, as track_params takes it.
    """
    rate = float(cfg['actuators']['steer_rate'])
    if ego and 'max_steering_rate' in ego:
        rate = min(rate, float(ego['max_steering_rate']))
    return {'vehicle_yaml': str(vehicle_yaml), 'steering_rate': rate,
            'min_speed_for_steering': float((ego or {}).get('min_speed_for_steering', 0.05))}


def navigator_action(action):
    """
    Return the action's full name, the same whichever navigator runs: '/navigate_to_pose'.

    action: one of NAVIGATOR_ACTIONS.
    """
    if action not in NAVIGATOR_ACTIONS:
        raise ValueError(f'{action}: one of {", ".join(NAVIGATOR_ACTIONS)}')
    return '/' + action


# The navigator's BackUp recovery (TODO 319, Ben 30 Nov: "back up and look"). The roof
# lidar's lowest beam (15 degrees down) meets the road lidar height / tan 15 deg out
# (5.67 m): nearer, nothing is seen, and aav_voxels keeps a kerb there for as long as
# it stays (TODO 219). A car held before something there must back up until the spot
# is in view again: then the lidar sees a real kerb once more, or sees through the spot
# and forgets it. Without a lidar place, Nav2's own 1 m.
LIDAR_LOWEST_BEAM = math.radians(15.0)
BACKUP_MARGIN = 0.5      # m past the blind circle's edge
BACKUP_SIDE = 0.1        # m kept at each side of the body going back
BACKUP_DEFAULT = 1.0     # m: Nav2's back up, with no lidar to see past


def backup_distance(v, lidar_xyz=None, stops_short=0.0):
    """
    Return the BackUp recovery's distance (m): far enough for the lidar to look again.

    Something the car stopped for, at most STOP_ZONE_AHEAD past the bumper, leaves the
    lidar's blind circle by BACKUP_MARGIN. v: vehicle.yaml's vehicle block; lidar_xyz:
    its sensors.lidar_link.xyz (None: BACKUP_DEFAULT). stops_short (m): the follower ends
    a path up to this short (its goal checker's xy_goal_tolerance: sim-check --kerb,
    30 Nov, backed 3.2 m of 3.86 asked).
    Today's car: 5.67 - (1.72 + 1.0 - 0.49) + 0.5 = 3.94 m, + 1.0 short = 4.94 m.
    """
    if lidar_xyz is None:
        return BACKUP_DEFAULT
    x, _, z = (float(a) for a in lidar_xyz)
    body = v['body']
    front = body['length'] - body['rear_overhang']
    blind = z / math.tan(LIDAR_LOWEST_BEAM)
    out = blind - (front + STOP_ZONE_AHEAD - x) + BACKUP_MARGIN + float(stops_short)
    return round(max(BACKUP_DEFAULT, out), 2)


def follower_stops_short(nav2):
    """Return the follower's goal tolerance (m): it ends a path up to this short."""
    server = nav2['controller_server']['ros__parameters']
    return float(server[server['goal_checker_plugins'][0]]['xy_goal_tolerance'])


def navigator_params(v, reversing, waypoints='pass_through', replan_hz=None,
                     replan_from=DEFAULT_REPLAN_FROM, lidar_xyz=None, stops_short=0.0):
    """
    Return aav_navigator's settings (navigator:=own) as a dict, for its JSON parameter.

    The trees' numbers (behavior_trees/*_car*.xml): replanning at 1 Hz, but a to-pose goal
    keeps a valid path up to 10 s (keep_path_age: the trees since 14 Nov, TODO 149; here
    since 15 Nov, TODO 168) (through-poses 0.333 Hz), the final approach
    (final_approach(v), TODO 17), 6 recoveries, Wait 5 s,
    BackUp at half max_reverse_speed only with reversing, far enough for the lidar to see
    what held the car (backup_distance(v, lidar_xyz, stops_short), TODO 319; 1 m without
    lidar_xyz; stops_short: the follower's xy_goal_tolerance),
    RemovePassedGoals' 1 m. held_wait: a car the stop zone holds waits this long (it may
    be a person) before it may back up; the line back is checked against the local costmap
    (backup's rear, half_width).
    waypoints: pass_through (ours: one through-poses goal, TODO 140) or stop_at_each
    (Nav2's waypoint_follower). The time limits, so a server that dies mid-goal fails it:
    plan_timeout, twice nav2.yaml's max_planning_time (5 s); follow_timeout, the
    follower's silence, Nav2's bond_timeout (4 s); recovery_timeout, a costmap clear.
    replan_from: path (the default) or car, where a replan for the same goal starts
    (check_replan_from; rejoin_ahead, rejoin_max_gap, rejoin_max_detour).
    """
    hz = REPLAN_HZ if replan_hz is None else float(replan_hz)
    if hz < 0.0:
        raise ValueError(f'replan_hz:={hz:g}: 0 (plan once) or more')
    out = {'replan_period': 1.0 / (hz if hz > 0.0 else REPLAN_ONCE_HZ),
           'through_replan_period': 3.0,
           'final_approach': round(final_approach(v), 3), 'path_end_tolerance': 0.5,
           'path_max_age': 20.0, 'keep_path_age': 10.0, 'retries': 6, 'wait': 5.0,
           'held_wait': 20.0,
           'pass_radius': 1.0, 'on_path': 2.0, 'waypoints': waypoints, 'stop_on_failure': False,
           'replan_failures': 3, 'backup': None,
           'plan_timeout': 10.0, 'follow_timeout': 4.0, 'recovery_timeout': 5.0,
           'replan_from': check_replan_from(replan_from),
           'rejoin_ahead': REJOIN_AHEAD, 'rejoin_max_gap': REJOIN_MAX_GAP,
           'rejoin_max_detour': REJOIN_MAX_DETOUR}
    if reversing:
        out['backup'] = {'distance': backup_distance(v, lidar_xyz, stops_short),
                         'speed': 0.5 * float(v['max_reverse_speed']),
                         # The strip it sweeps: checked against the costmap first.
                         'rear': float(v['body']['rear_overhang']),
                         'half_width': float(v['body']['width']) / 2.0 + BACKUP_SIDE}
    return out


# The planners (planner:=, docs/own-planner.md). own (aav_planner): Nav2's State Lattice
# (and its Hybrid-A*, planner_search:=hybrid) ported to Rust, on the same primitives file
# and penalties: the only one (TRIAL_PLANNERS: the block it plans from). Nav2's
# planner_server and its planners (SmacPlannerHybrid, SmacPlannerLattice, Smac2D,
# NavFn, Theta*) went with Nav2 on 17 Nov (TODO 184).
PLANNERS = ('own',)
CAR_PLANNERS = ('own',)
TRIAL_PLANNERS = {'own': 'lattice'}
# Our planner's action; the navigator calls it.
OWN_PLANNER_ACTION = '/drivers/nav/planner/compute_path_to_pose'
# ... and its through-poses action (the navigator's).
OWN_PLANNER_THROUGH_ACTION = '/drivers/nav/planner/compute_path_through_poses'
# Ours, forward or reversing (its Hybrid-A* is planner_search:=hybrid).
DEFAULT_PLANNER = 'own'
FORWARD_ONLY_PLANNER = 'own'
# Each planner's block in nav2.yaml's planner_server (GridBased is hybrid's own): the
# file keeps Nav2's layout, so our ports read the blocks they were tuned with.
PLANNER_BLOCKS = {'hybrid': 'GridBased', 'lattice': 'Lattice', 'own': 'Lattice'}


def server_planner(planner):
    """Return nav2.yaml's planner block planner:= plans with: the lattice's (ours ported)."""
    return TRIAL_PLANNERS.get(planner, planner)


# The lattice's turning radius against plan_turning_radius: the file keeps 3 decimals.
LATTICE_TOLERANCE = 0.005
# The lattice primitives files (lattice_headings:=): 16 headings, the default, and 32, a
# trial (finer headings, more moves; tools/lattice_primitives.py --headings 32).
LATTICE_HEADINGS = (16, 32)


# Our planner's search (planner_search:=, with planner:=own; docs/own-planner.md): lattice,
# Nav2's State Lattice ported (the default, the league's lattice); hybrid, Nav2's
# Hybrid-A* ported (SmacPlannerHybrid, a challenger: hybrid), on nav2.yaml's GridBased
# block. Both in aav_planner, sharing the search, the checks, the estimates and the smoother.
PLANNER_SEARCHES = ('lattice', 'hybrid')


def check_planner_search(search, planner='own'):
    """Return planner_search:= checked (empty: lattice), or raise ValueError saying why."""
    name = str(search).strip().lower() or PLANNER_SEARCHES[0]
    if name not in PLANNER_SEARCHES:
        raise ValueError(f'planner_search:={search}: pick one of {", ".join(PLANNER_SEARCHES)}')
    if name != PLANNER_SEARCHES[0] and planner != 'own':
        raise ValueError(f"planner_search:={name} is our planner's (planner:=own), "
                         f"not planner:={planner}'s")
    return name


def lattice_file_name(headings=LATTICE_HEADINGS[0]):
    """Return the primitives file's name in aav_navigation's config/, for its headings."""
    headings = int(headings)
    if headings not in LATTICE_HEADINGS:
        raise ValueError(f'lattice_headings:={headings}: pick one of '
                         f'{", ".join(str(h) for h in LATTICE_HEADINGS)}')
    tail = '' if headings == LATTICE_HEADINGS[0] else f'_{headings}'
    return f'lattice_ackermann{tail}.json'


def default_planner(reversing):
    """Return the planner to use when none is asked for: the lattice only if Nav2 may reverse."""
    return DEFAULT_PLANNER if reversing else FORWARD_ONLY_PLANNER


def check_planner(planner, real=False):
    """
    Return the planner's name (lower case), or raise ValueError saying what to pick.

    real: the launch drives the real car (data source REAL, car.launch.py). There only
    CAR_PLANNERS, whose paths keep to the turning radius: a corner from a grid planner is
    a path the car can't drive, and the safest answer is not to offer it at all.
    """
    name = str(planner).strip().lower()
    if name not in PLANNERS:
        raise ValueError(f'planner:={planner}: pick one of {", ".join(PLANNERS)}')
    if real and name not in CAR_PLANNERS:
        raise ValueError(f"planner:={name} ignores the car's turning radius: a trial for "
                         f'sim and bench only. On the car: {", ".join(CAR_PLANNERS)}')
    return name


def lattice_problems(meta, v, resolution):
    """
    Return what is wrong with a lattice primitives file for this car and map (empty: fine).

    meta: the file's lattice_metadata; v: vehicle.yaml's vehicle; resolution: the map's
    cells (m), which the global costmap takes. Nav2 measures the primitives in cells of
    the file's own size, so another map's cells would stretch or shrink every move.
    """
    out = []
    if meta.get('motion_model') != 'ackermann':
        out.append(f"motion_model {meta.get('motion_model')}, not ackermann")
    want = round(plan_turning_radius(v), 3)
    if abs(float(meta.get('turning_radius', 0.0)) - want) > LATTICE_TOLERANCE:
        out.append(f"turning radius {meta.get('turning_radius')} m, but the car plans with "
                   f'{want} m (plan_turning_radius)')
    if abs(float(meta.get('grid_resolution', 0.0)) - float(resolution)) > 1e-9:
        out.append(f"cells of {meta.get('grid_resolution')} m, but the map's are "
                   f'{resolution} m')
    return out


def track_params(nav2, cfg, ego=None, max_speed=None, speed_loop=DEFAULT_SPEED_LOOP,
                 reversing=False):
    """
    Return the MPCs' shared parameters: the same speed and "done" as Nav2's controllers.

    nav2: nav2.yaml as loaded;
    cfg: vehicle.yaml (load()); ego: ego.yaml's ros__parameters, for its steering rate.
    The cruise speed is RPP's desired_linear_vel, or `max_speed` (sim_speed:=); the goal
    and progress checks are controller_server's; speeding up and slowing down are the
    velocity smoother's. `speed_loop`: the profile mpc predicts (check_speed_loop).
    `reversing`: it may back up, at vehicle.yaml's max_reverse_speed (0: forward only).
    """
    server = nav2['controller_server']['ros__parameters']
    goal = server[server['goal_checker_plugins'][0]]
    progress = server[server['progress_checker_plugins'][0]]
    rpp = server['FollowPath']
    smoother = nav2['velocity_smoother']['ros__parameters']
    v, act = cfg['vehicle'], cfg['actuators']
    rate = float(act['steer_rate'])
    if ego and 'max_steering_rate' in ego:
        # ego's own ramp is the tighter one today (0.6 against the motor's 0.8 rad/s).
        rate = min(rate, float(ego['max_steering_rate']))
    return {
        'rate_hz': float(server['controller_frequency']),
        'odom_topic': server['odom_topic'],
        'cruise_speed': float(max_speed) if max_speed else float(rpp['desired_linear_vel']),
        'acceleration': float(smoother['max_accel'][0]),
        'deceleration': abs(float(smoother['max_decel'][0])),
        'max_brake': float(act['max_brake']),
        'transform_tolerance': float(rpp['transform_tolerance']),
        'xy_goal_tolerance': float(goal['xy_goal_tolerance']),
        'yaw_goal_tolerance': float(goal['yaw_goal_tolerance']),
        'progress_radius': float(progress['required_movement_radius']),
        'progress_angle': float(progress.get('required_movement_angle', math.inf)),
        'progress_time': float(progress['movement_time_allowance']),
        'wheelbase': float(v['wheelbase']),
        'max_steering_angle': float(v['max_steering_angle']),
        'max_steering_rate': rate,
        'stamped': bool(server.get('enable_stamped_cmd_vel', False)),
        'mpc.speed_loop': check_speed_loop(speed_loop),
        'max_reverse_speed': -reverse_limit(v, reversing),
    }


# vehicle.yaml's actuator keys the MPC's lag model takes (as actuators.<key>). The dead
# times are optional there: 0 when unset.
ACTUATOR_KEYS = ('max_accel', 'throttle_deadband', 'throttle_lag', 'max_brake',
                 'brake_lag', 'drag', 'steer_rate', 'steer_lag', 'steer_offset',
                 'steer_deadband', 'throttle_dead_time', 'brake_dead_time',
                 'steer_dead_time')


def mpc_params(nav2, cfg, ego=None, max_speed=None, speed_loop=DEFAULT_SPEED_LOOP,
               reversing=False):
    """
    Return aav_mpc's parameters: track_params, and the car's actuators.

    vehicle.yaml's actuators as actuators.<key> (ACTUATOR_KEYS; the dead times 0 when
    unset). `reversing`: it may
    back up, at vehicle.yaml's max_reverse_speed (0: forward only; TODO 213).
    """
    params = dict(track_params(nav2, cfg, ego, max_speed, speed_loop, reversing=reversing))
    act = cfg['actuators']
    params.update({f'actuators.{k}': float(act.get(k, 0.0)) for k in ACTUATOR_KEYS})
    return params


# The road ahead (aav_interfaces/RoadAhead, the behaviour planner's), which the MPC
# reads for the behaviour's holds.
ROAD_AHEAD_TOPIC = '/world/road_ahead'


def costmap_timeout(server, costmap):
    """
    Return the s after which a costmap is too old to act on, for a node outside Nav2.

    server: planner_server's or controller_server's ros__parameters (their
    costmap_update_timeout, Nav2's defaults 1.0 and 0.3 s); costmap: its costmap's
    (publish_frequency): the reader sees a new costmap only once a publish period.
    """
    wait = float(server.get('costmap_update_timeout', 0.3))
    return round(wait + 1.0 / float(costmap.get('publish_frequency', 1.0)), 3)


# Nav2's own defaults for what nav2.yaml leaves out (costmap_2d's ObstacleLayer and
# ObservationBuffer, Jazzy), so our costmap reads a block as Nav2 does.
COSTMAP_SOURCE_DEFAULTS = {
    'topic': '', 'data_type': 'LaserScan', 'marking': True, 'clearing': False,
    'min_obstacle_height': 0.0, 'max_obstacle_height': 2.0,
    'obstacle_min_range': 0.0, 'obstacle_max_range': 2.5,
    'raytrace_min_range': 0.0, 'raytrace_max_range': 3.0,
    'inf_is_valid': False, 'observation_persistence': 0.0, 'view_angle': 0.0,
}


# The Lattice block's keys our planner reads (aav_planner's lattice-planner Settings).
OWN_PLANNER_KEYS = (
    'lattice_filepath', 'allow_reverse_expansion', 'allow_unknown', 'tolerance',
    'max_iterations', 'max_on_approach_iterations', 'max_planning_time',
    'terminal_checking_interval', 'reverse_penalty', 'change_penalty', 'cusp_penalty',
    'non_straight_penalty', 'cost_penalty', 'retrospective_penalty', 'rotation_penalty',
    'analytic_expansion_ratio', 'analytic_expansion_max_length',
    'analytic_expansion_max_cost', 'analytic_expansion_max_cost_override',
    'lookup_table_size', 'smooth_path', 'smoother')


# The Hybrid-A* block's keys our planner reads (planner_search:=hybrid), besides the shared
# ones in OWN_PLANNER_KEYS; motion_model_for_search and minimum_turning_radius are written.
OWN_HYBRID_KEYS = ('angle_quantization_bins', 'allow_primitive_interpolation',
                   'downsample_obstacle_heuristic')


def planner_params(tuned, v, costmap='own', search='lattice', nav2=None,
                   goal_snap=DEFAULT_GOAL_SNAP, stop_box=True):
    """
    Return aav_planner's settings (planner:=own) as a dict, from the tuned nav2.yaml.

    tuned: nav2.yaml after nav2_tuned with planner:=own (the Lattice block, the file and
    reversing filled in, is planner_server's GridBased); v: vehicle.yaml's `vehicle`;
    costmap: which global costmap it plans on (nav2 or own). The same block, the car's
    outline and padding, and the global costmap's inflation, so ours plans as Nav2's does.
    search (PLANNER_SEARCHES): hybrid plans with Hybrid-A* on nav2.yaml's own Hybrid-A*
    block (`nav2`, the file as loaded: nav2_tuned keeps only the lattice's), as
    nav2_rewrites writes it for planner:=hybrid: the planning radius
    (plan_turning_radius), and REEDS_SHEPP when the lattice may reverse, else DUBIN; and
    the global costmap's cells, which its moves are made for. goal_snap (GOAL_SNAPS): off,
    or line, the goal snap (check_goal_snap). stop_box (stop_box_check:=, 21 Dec): the
    stop zone's boxes (stop_zone_points ahead, rear_stop_zone_points behind), so the
    planner never plans a pose the stop zone would stop at; False: None, the car alone.
    """
    search = check_planner_search(search)
    goal_snap = check_goal_snap(goal_snap)
    block = tuned['planner_server']['ros__parameters']['GridBased']
    gc = tuned['global_costmap']['global_costmap']['ros__parameters']
    if search == 'hybrid':
        if nav2 is None:
            raise ValueError('planner_search:=hybrid needs nav2.yaml (nav2) for its block')
        reversing = bool(block.get('allow_reverse_expansion', False))
        hybrid = nav2['planner_server']['ros__parameters'][PLANNER_BLOCKS['hybrid']]
        out = {k: hybrid[k] for k in OWN_PLANNER_KEYS + OWN_HYBRID_KEYS if k in hybrid}
        out['search'] = 'hybrid'
        out['motion_model_for_search'] = 'REEDS_SHEPP' if reversing else 'DUBIN'
        out['minimum_turning_radius'] = round(plan_turning_radius(v), 3)
        out['resolution'] = float(gc.get('resolution', 0.05))
    else:
        out = {k: block[k] for k in OWN_PLANNER_KEYS if k in block}
    out['goal_snap'] = goal_snap
    out['footprint'] = footprint_points(v)
    out['footprint_padding'] = float(gc.get('footprint_padding', 0.01))
    out['stop_box'] = ({'forward': stop_zone_points(v), 'backward': rear_stop_zone_points(v)}
                       if stop_box else None)
    out['costmap_timeout'] = costmap_timeout(tuned['planner_server']['ros__parameters'], gc)
    out['inflation'] = None
    for plugin in gc['plugins']:
        layer = gc.get(plugin, {})
        if (layer.get('plugin', '').endswith('InflationLayer') and
                layer.get('enabled', True)):
            out['inflation'] = {'radius': float(layer.get('inflation_radius', 0.55)),
                                'scaling': float(layer.get('cost_scaling_factor', 10.0))}
    return out


# planner:=own: each global costmap's raw topic, its partial updates, and whether it is
# latched (Nav2 sends the whole map once, then only the changed parts).
GLOBAL_COSTMAP_TOPICS = {
    'own': ('/drivers/nav/costmap/global_raw', '', False),
}


# The sources that see from the roof lidar: a low thing under its lowest beam keeps its mark
# (aav_costmap `lowest_beam`). Not the voxel map's cubes: that map does its own clearing.
ROOF_LIDAR_TOPICS = ('/sensors/lidar/scan', '/perception/voxels/cubes',
                     '/perception/voxels/ground')


def costmap_params(tuned, v, radar=False, camera=False, lidar_xyz=None):
    """
    Return aav_costmap's two blocks, {'local': {...}, 'global': {...}}, from nav2.yaml.

    tuned: nav2.yaml after nav2_tuned (its layers as Nav2 runs them); v: vehicle.yaml's
    `vehicle`. radar and camera turn on the local costmap's obstacle_layer and
    camera_layer, as the launch file's rewrites do for Nav2. Each block holds only what
    our costmap reads, in plain types, with Nav2's defaults filled in: the frame, the
    window, the rates, the car's outline (vehicle.yaml's) and padding, the static map,
    the inflation, and each enabled obstacle layer with its sources. lidar_xyz: the roof
    lidar's place (sensors.lidar_link.xyz), for what its lowest beam passes over.
    """
    enabled = {'obstacle_layer': radar, 'camera_layer': camera}
    out = {}
    for name in ('local', 'global'):
        block = tuned[f'{name}_costmap'][f'{name}_costmap']['ros__parameters']
        spec = {
            'global_frame': block.get('global_frame', 'map'),
            'rolling': bool(block.get('rolling_window', False)),
            'width': float(block.get('width', 5)),
            'height': float(block.get('height', 5)),
            'resolution': float(block.get('resolution', 0.05)),
            'track_unknown': bool(block.get('track_unknown_space', False)),
            'update_frequency': float(block.get('update_frequency', 5.0)),
            'publish_frequency': float(block.get('publish_frequency', 1.0)),
            'transform_tolerance': float(block.get('transform_tolerance', 0.3)),
            'footprint': footprint_points(v),
            'footprint_padding': float(block.get('footprint_padding', 0.01)),
            'static_layer': False, 'inflation': None, 'layers': [],
        }
        for plugin in block['plugins']:
            layer = block.get(plugin, {})
            kind = layer.get('plugin', '').split('::')[-1]
            if not enabled.get(plugin, layer.get('enabled', True)):
                continue
            if kind == 'StaticLayer':
                spec['static_layer'] = True
            elif kind == 'InflationLayer':
                spec['inflation'] = {'radius': float(layer.get('inflation_radius', 0.55)),
                                     'scaling': float(layer.get('cost_scaling_factor', 10.0))}
            elif kind in ('ObstacleLayer', 'VoxelLayer'):
                sources = []
                for source in str(layer.get('observation_sources', '')).split():
                    s = dict(COSTMAP_SOURCE_DEFAULTS, **layer.get(source, {}))
                    sources.append({'name': source, 'topic': s['topic'],
                                    'data_type': s['data_type'],
                                    'marking': bool(s['marking']),
                                    'clearing': bool(s['clearing']),
                                    'inf_is_valid': bool(s['inf_is_valid']),
                                    **{k: float(s[k]) for k in (
                                        'min_obstacle_height', 'max_obstacle_height',
                                        'obstacle_min_range', 'obstacle_max_range',
                                        'raytrace_min_range', 'raytrace_max_range',
                                        'observation_persistence', 'view_angle')}})
                    if s.get('replaces'):
                        sources[-1]['replaces'] = True
                    if lidar_xyz is not None and s['topic'] in ROOF_LIDAR_TOPICS:
                        sources[-1].update(lowest_beam=LIDAR_LOWEST_BEAM,
                                           eye=[float(a) for a in lidar_xyz])
                spec['layers'].append({
                    'name': plugin,
                    'min_obstacle_height': float(layer.get('min_obstacle_height', 0.0)),
                    'max_obstacle_height': float(layer.get('max_obstacle_height', 2.0)),
                    'footprint_clearing': bool(layer.get('footprint_clearing_enabled', True)),
                    'sources': sources})
        out[name] = spec
    return out


def behaviour_params(nav2, cfg, ego=None, max_speed=None,
                     speed_loop=DEFAULT_SPEED_LOOP):
    """
    Return aav_behaviour's parameters: the cap's top, the lane ahead, ego's limits.

    base_speed is the follower's own top speed (FollowPath's desired_linear_vel, the
    MPC's cruise speed, or `max_speed`, sim_speed:=). front and
    half_width are the body's front bumper and half its width plus the stop zone's margin;
    stop_gap is the stop zone's reach (STOP_ZONE_AHEAD): the obstacle's final stop.
    speed_loop: the spine's profile the stopping law's lag comes from (check_speed_loop).
    The trajectory (trajectory:=true) keeps to ego's limits too (its jerk to max_jerk),
    to the body's sideways one (track, cg_height, tyre_grip: ego_params's, as ego reads
    them), and backing up to vehicle.yaml's max_reverse_speed.
    """
    server = nav2['controller_server']['ros__parameters']
    if max_speed:
        base = float(max_speed)
    else:
        base = float(server['FollowPath']['desired_linear_vel'])
    v = cfg['vehicle']
    body = v['body']
    out = {'base_speed': base,
           'front': float(body['length'] - body['rear_overhang']),
           'half_width': float(body['width'] / 2.0 + STOP_ZONE_MARGIN),
           'stop_gap': float(STOP_ZONE_AHEAD),
           'max_reverse_speed': float(v['max_reverse_speed']),
           'speed_loop': check_speed_loop(speed_loop)}
    for key in ('max_deceleration', 'max_jerk', 'max_acceleration', 'max_lateral_accel'):
        if ego and key in ego:
            out[key] = float(ego[key])
    body_keys = ('track', 'cg_height', 'tyre_grip')
    out.update({k: val for k, val in ego_params(cfg).items() if k in body_keys})
    return out


# Stops reset the drift (TODO 191; the whole-car design, research idea 12): wheels that
# read nothing mean the car stands still, so its speed, sideways speed and turn rate are
# exactly 0: free information. The backends then send them nearly certain, and the EKFs'
# yaw stops creeping on the gyro's bias. Under STANDSTILL_SPEED the encoders can't tell
# motion from noise (one pulse per window).
STANDSTILL_SPEED = 0.01        # m/s
STANDSTILL_VARIANCE = 1e-6     # (m/s)², (rad/s)²: the zero is known, not guessed
TWIST_STILL = (0, 7, 35)       # vx, vy, vyaw on a 6 x 6 twist covariance's diagonal


def standstill_covariance(speed, covariance):
    """
    Return the wheels' twist covariance, nearly certain while they read standing still.

    speed: the wheels' speed (m/s); covariance: the 36 numbers the backend would send.
    Moving (or NaN), the list comes back unchanged.
    """
    out = list(covariance)
    if math.isfinite(speed) and abs(speed) < STANDSTILL_SPEED:
        for i in TWIST_STILL:
            out[i] = STANDSTILL_VARIANCE
    return out


LIDAR_MEMORY_SOURCES = ('lidar', 'voxels')    # the local lidar layer's marking sources


def with_lidar_memory(cfg, seconds):
    """
    Return nav2.yaml's dict with the local lidar layer remembering marks for `seconds`.

    observation_persistence on the lidar's marking sources (the scan, or the cubes): a box
    the roof lidar saw on the way in stays marked that long after it drops below the
    lowest beam, about 2.5 m from the bumper for a 0.5 m box (TODO 188, the stock
    blind-zone memory). 0: the newest scan only, as the file has it. Nav2's costmap and
    ours both read it.
    """
    if not (math.isfinite(seconds) and seconds >= 0.0):
        raise ValueError(f'lidar_memory must be 0 or more seconds (got {seconds})')
    layer = cfg['local_costmap']['local_costmap']['ros__parameters']['lidar_layer']
    for source in LIDAR_MEMORY_SOURCES:
        if source in layer:
            layer[source]['observation_persistence'] = float(seconds)
    return cfg


def stop_zone_params(tuned, car):
    """
    Return our stop zone's settings (aav_stop_zone's JSON) from tuned nav2.yaml and the car.

    The same as Nav2's collision_monitor reads, so the shadow decides on the same things:
    the forward and backward boxes (stop_zone_points, rear_stop_zone_points) with their
    speed ranges, min_points, the timeouts, and each observation source's topic, type,
    heights and range. Each source's mount in base_link: the radar's from vehicle.yaml
    (its points come in its own frame); every other source sends base_link already.
    tuned: nav2_tuned's dict; car: vehicle.load().
    """
    v = car['vehicle']
    monitor = tuned['collision_monitor']['ros__parameters']
    zone = monitor['StopZone']
    corners = {'forward': stop_zone_points(v), 'backward': rear_stop_zone_points(v)}
    bands = [{'name': name, 'points': corners[name],
              'speed': [float(zone[name]['linear_min']), float(zone[name]['linear_max'])],
              'turn': [float(zone[name]['theta_min']), float(zone[name]['theta_max'])]}
             for name in zone['velocity_polygons']]
    radar = car['sensors']['radar_link']
    mounts = {'radar': [*map(float, radar['xyz']), float(radar['rpy'][2])]}
    sources = []
    for name in monitor['observation_sources']:
        block = monitor[name]
        source = {'name': name, 'topic': block['topic'], 'kind': block['type'],
                  'min_range': float(block.get('min_range', 0.0)),
                  'mount': mounts.get(name, [0.0, 0.0, 0.0, 0.0])}
        for bound in ('min_height', 'max_height'):
            if bound in block:
                source[bound] = float(block[bound])
        sources.append(source)
    return {'min_points': int(zone['min_points']),
            'source_timeout': float(monitor['source_timeout']),
            'stop_pub_timeout': float(monitor['stop_pub_timeout']),
            'bands': bands, 'sources': sources}


# Our global costmap from the map's 64 m chunks (costmap_chunks:=, TODO 175 step 3): the
# chunks the route crosses in the next CHUNKS_AHEAD m are held besides the 3 x 3 round the
# car (the design's C3), and CHUNKS_MARGIN more chunks round them all, room for the planner
# to go round a block the route's own chunks leave out.
CHUNKS_AHEAD = 100.0
CHUNKS_MARGIN = 1


def costmap_chunks_block(folder, ahead=CHUNKS_AHEAD, margin=CHUNKS_MARGIN):
    """
    Return the global costmap's `chunks` block for aav_costmap: {dir, ahead, margin}.

    folder: what map-chunks' chunk-map wrote (chunks.yaml, fine/i_j.pgm); made absolute,
    the link maps/campus/chunks resolved once (the map joiner: the costmap keeps the real
    folder). Raises ValueError without its chunks.yaml, for an unapproved folder
    (tiles_link.LinkError), or with a negative ahead or margin.
    """
    from aav_description import tiles_link
    path = os.path.abspath(folder)
    if not os.path.isfile(os.path.join(path, 'chunks.yaml')):
        raise ValueError(f'costmap_chunks:={folder}: no chunks.yaml there. Make the chunks '
                         'with pixi run campus (or map-chunks chunk-map)')
    path = str(tiles_link.resolve_tiles_path(path))
    if not (math.isfinite(ahead) and ahead >= 0.0) or int(margin) < 0:
        raise ValueError(f'chunks: ahead {ahead} m and margin {margin} must be 0 or more')
    return {'dir': path, 'ahead': float(ahead), 'margin': int(margin)}


# Hz: the global costmap's update and publish rate when it holds the whole map, not its
# chunks (navigation.launch.py without costmap_chunks:=): 1, as until 17 Dec. nav2.yaml's
# 4 Hz is for the chunks round the car; the campus whole is 41 MB a message.
WHOLE_MAP_HZ = 1.0


def with_global_rate(cfg, hz):
    """Set the tuned nav2.yaml's global costmap to update and publish at `hz`; return cfg."""
    block = cfg['global_costmap']['global_costmap']['ros__parameters']
    block['update_frequency'] = float(hz)
    block['publish_frequency'] = float(hz)
    return cfg


def with_global_window(cfg, metres):
    """
    Return nav2.yaml's dict with the global costmap a `metres` square rolling with the car.

    The three levels' middle level (TODO 175, step 3): 192 m is the 3 x 3 map chunks round
    the car. The planner then searches only that, and the static layer fills it from the
    map as it rolls. The street router's legs (10-30 m between waypoints) always fit; a
    goal further than half the window away can't be planned to. 0: the whole map, as the
    file has it. Nav2's costmap and ours both read it.
    """
    if not (math.isfinite(metres) and metres >= 0.0):
        raise ValueError(f'global_window must be 0 or more metres (got {metres})')
    if metres > 0.0:
        block = cfg['global_costmap']['global_costmap']['ros__parameters']
        block.update(rolling_window=True, width=float(metres), height=float(metres))
    return cfg


# How hard the planner's smoother pulls its path straight (plan_smoothing:=; TODO 168).
# nav2: Nav2's own weights (w_data 0.2, w_smooth 0.3), the default. strong, a challenger:
# w_data 0.02, so the smoother also takes out the lattice's staircase. A road at an angle
# between two of its 16 headings comes out as steps about 9 m long and 0.2 m high; Nav2's
# weights only take out wiggles shorter than about 2 m, so the follower drove the steps:
# the sway on the campus roads. Offline (aav_planner's example staircase, 2.2 m/s) the
# plan's own swing 0.08-0.16 m -> 0.02-0.07 m. Both planners read it (Nav2's lattice and
# ours, planner:=own), from the GridBased block's `smoother`.
PLAN_SMOOTHINGS = {'nav2': None, 'strong': {'w_data': 0.02, 'w_smooth': 0.3}}


# The followers that send a car command beside each twist (car_topic): the steering angle
# itself, so the smoother and ego need no atan, and turn the wheels at a standstill (1 Dec,
# docs/designs/2026-11-30_trajectories.md, option C).
CAR_COMMAND_TRACKERS = ('mpc',)
# The drivers whose car command ego listens for (car_cmd_drivers, /drivers/<d>/car_cmd):
# navigation, and people too (Ben, 1 Dec: "ackermann all the way down"): the joystick
# (joy_teleop:=ackermann) and the RC (rc_driver's car_command). A driver that sends none
# changes nothing: its twists steer as before.
CAR_COMMAND_DRIVERS = ('nav', 'joy', 'rc')


def rc_car_command_params(rc_impl, value):
    """
    Return rc_driver's car_command parameter for car_command:= ({} when off).

    Only the Rust rc_driver (aav_rc) sends a car command: with rc_impl python, true is
    refused, as ego would then listen for one that never comes.
    """
    if not check_car_command(value):
        return {}
    if check_rc_impl(rc_impl) != 'rust':
        raise ValueError('car_command:=true needs rc_impl:=rust: only the Rust rc_driver '
                         'sends a car command')
    return {'car_command': True}


def check_car_command(value, tracker=None):
    """
    Return car_command:= as a bool: 'true' or 'false' (empty too: off, the default).

    With a tracker, true is refused for one that sends no car command: the smoother would
    then hear nothing and the car never move.
    """
    text = str(value).strip().lower()
    if text not in ('', 'true', 'false'):
        raise ValueError(f'car_command:={value}: true or false')
    on = text == 'true'
    if on and tracker is not None and tracker not in CAR_COMMAND_TRACKERS:
        raise ValueError(f'car_command:=true needs tracker:= one of '
                         f'{", ".join(CAR_COMMAND_TRACKERS)} (not {tracker}): only they '
                         f'send a car command')
    return on


# trajectory:= (1 Dec, the trajectories design's step 1): with the behaviour planner,
# /world/trajectory too. The default since 3 Dec (Ben, 2 Dec: "lets get that working");
# trajectory:=false turns it off.
DEFAULT_TRAJECTORY = 'true'

# reference:= (1 Dec, the trajectories design's step 3): where the follower takes its
# speed from. trajectory (the default since 3 Dec): /world/trajectory's planned speed;
# path: the path's flat speed (vx_max, the cruise) and the road ahead downstream, the
# fallback. The line followed is the path's either way.
REFERENCES = ('path', 'trajectory')
DEFAULT_REFERENCE = 'trajectory'
# The followers that read /world/trajectory (trajectory_topic).
REFERENCE_TRACKERS = ('mpc',)
TRAJECTORY_TOPIC = '/world/trajectory'


def check_reference(value, tracker=None, trajectory=None):
    """
    Return reference:= checked: 'trajectory' (empty too: the default) or 'path'.

    'trajectory' falls back to 'path' where nothing would give the follower one: with a
    tracker that doesn't read /world/trajectory, or with `trajectory` false (the behaviour
    planner off, or trajectory:=false). The follower then keeps the path's speed, as it
    did before 3 Dec.
    """
    text = str(value).strip().lower() or DEFAULT_REFERENCE
    if text not in REFERENCES:
        raise ValueError(f'reference:={value}: path or trajectory')
    if text == 'trajectory':
        if tracker is not None and tracker not in REFERENCE_TRACKERS:
            return 'path'
        if trajectory is not None and not trajectory:
            return 'path'
    return text


def check_mpc_corridor(value):
    """Return mpc_corridor:= as a bool: 'true' or 'false' (empty too: off)."""
    text = str(value).strip().lower()
    if text not in ('', 'true', 'false'):
        raise ValueError(f'mpc_corridor:={value}: true or false')
    return text == 'true'


def mpc_corridor_params(cfg, lane_map, lanemap=''):
    """
    Return mpc's corridor parameters (Ben, 26 Nov; docs/designs/2026-11-26_corridor.md).

    lane_map: the lanes.yaml whose lines bound the corridor; lanemap: a tiles folder whose
    lane layer bounds it instead (lanemap:=, the lane layer plan, step 5); half_width: half
    the car's body width, from vehicle.yaml (never copied). The margin is the node's own
    (config/mpc.yaml, corridor.margin).
    """
    half_width = float(cfg['vehicle']['body']['width']) / 2.0
    if lanemap:
        return {'corridor.lanemap': str(lanemap), 'corridor.half_width': half_width}
    return {'corridor.lane_map': str(lane_map), 'corridor.half_width': half_width}


def check_plan_smoothing(smoothing):
    """Return plan_smoothing:= checked (empty: nav2), or raise ValueError saying what to pick."""
    name = str(smoothing).strip().lower() or 'nav2'
    if name not in PLAN_SMOOTHINGS:
        raise ValueError(f'plan_smoothing:={smoothing}: pick one of '
                         f'{", ".join(PLAN_SMOOTHINGS)}')
    return name


def with_plan_smoothing(cfg, smoothing):
    """
    Return nav2.yaml's dict (tuned) with the planner's smoother weights for plan_smoothing:=.

    nav2 leaves the file's (Nav2's defaults); strong writes PLAN_SMOOTHINGS' weights into
    the GridBased block's `smoother`, which Nav2's Smac planners and ours
    (planner_params) both read.
    """
    weights = PLAN_SMOOTHINGS[check_plan_smoothing(smoothing)]
    plans = cfg.get('planner_server', {}).get('ros__parameters', {})
    if weights and 'GridBased' in plans:
        plans['GridBased'].setdefault('smoother', {}).update(weights)
    return cfg


def _typed(value):
    """Return a rewrite's text as its number or bool (RewrittenYaml's convert_types)."""
    if not isinstance(value, str):
        return value
    try:
        parsed = yaml.safe_load(value)
    except yaml.YAMLError:
        return value
    return parsed if isinstance(parsed, (bool, int, float)) else value


def rewrite(cfg, rewrites):
    """
    Return a copy of a parameter file's dict with `rewrites` written in (no ROS).

    Nav2's RewrittenYaml's rules, so nav2.yaml's tuning reads the same without Nav2: a key
    with no dot (`footprint`) changes every key of that name, at any depth; a dotted path
    (`collision_monitor.ros__parameters.StopZone.forward.points`) changes that one key,
    and adds it where it is missing. Text that reads as a number or a bool becomes one.
    """
    out = copy.deepcopy(cfg)
    leaves = {k: _typed(v) for k, v in rewrites.items() if '.' not in k}

    def walk(node):
        if isinstance(node, dict):
            for key in node:
                if key in leaves:
                    node[key] = leaves[key]
                else:
                    walk(node[key])
        elif isinstance(node, list):
            for item in node:
                walk(item)

    walk(out)
    for path, value in rewrites.items():
        if '.' not in path:
            continue
        *parents, leaf = path.split('.')
        node = out
        for key in parents:
            node = node.setdefault(key, {})
        node[leaf] = _typed(value)
    return out


def nav2_rewrites(v, reversing=False, planner='hybrid'):
    """
    Values to substitute into aav_navigation/config/nav2.yaml.

    RewrittenYaml takes a leaf key (every key of that name) or a whole dotted path. With
    `reversing`, Nav2 may drive backwards, at up to max_reverse_speed: the planner plans
    Reeds-Shepp paths (forward and back), and the follower follows them backwards. Without
    it, the planner plans forward only (Dubins paths). The velocity smoother's limit is a
    list, which RewrittenYaml can't write: see nav2_tuned.
    A whole path that isn't in the file is added (RewrittenYaml's add_params), so the
    Hybrid planner's search model is written only with planner hybrid; the other planners'
    settings are nav2_tuned's.
    """
    low, high = obstacle_heights(v)
    hybrid = ({'planner_server.ros__parameters.GridBased.motion_model_for_search':
               'REEDS_SHEPP' if reversing else 'DUBIN'} if planner == 'hybrid' else {})
    return {
        **hybrid,
        'footprint': footprint(v),
        'lidar_scan.ros__parameters.min_height': f'{low:.3f}',
        'lidar_scan.ros__parameters.max_height': f'{high:.3f}',
        'voxels.ros__parameters.min_height': f'{low:.3f}',
        'voxels.ros__parameters.max_height': f'{high:.3f}',
        'minimum_turning_radius': f'{plan_turning_radius(v):.3f}',  # SmacPlannerHybrid
        'collision_monitor.ros__parameters.StopZone.forward.points':
            polygon(stop_zone_points(v)),
        'collision_monitor.ros__parameters.StopZone.backward.points':
            polygon(rear_stop_zone_points(v)),
        'controller_server.ros__parameters.FollowPath.allow_reversing': str(reversing).lower(),
    }


def nav2_tuned(nav2, v, reversing=False, max_speed=None, radar=True, lidar=False,
               ghost=False, plan_around=True, camera=False,
               planner='own', lattice_file=None, voxels=False, kerbs=False,
               voxel_map=False,
               virtual_things=False):
    """
    Return a copy of nav2.yaml's settings (`nav2`, loaded) with what RewrittenYaml can't write.

    RewrittenYaml writes only strings and numbers: a list comes out as a string, and an
    index into a list (`min_velocity.0`) raises a TypeError. So the launch file writes
    these into a copy of the file instead:
    - the velocity smoother's lowest speed, the last stop for a negative speed inside Nav2:
      0, or -max_reverse_speed with `reversing`;
    - with `max_speed` (m/s, sim.launch.py sim_speed:=), the follower's speed and the
      smoother's top speed;
    - the sensors collision_monitor reads: the radar, the lidar, and with `camera` the
      camera obstacles (each camera's detections on the road: behind too, with the rear one);
    - the local costmap's lidar_layer, only with the lidar: a layer that is there but
      disabled still subscribes to its topic;
    - with `ghost` (aav_ghost), the ghost as one more source, and its own layer,
      ghost_layer: it only adds a pretend obstacle, never clears the real sensors' marks;
    - with `virtual_things` (aav_peer, the peer-to-peer world), the virtual things' scan as
      one more source (`virtual`) and its own layer, virtual_layer, in the local costmap
      and, with `plan_around`, the planner's: they only add. Without it, the sources and
      layers are exactly as before;
    - with `radar` or `lidar` and `plan_around`, the same sensor layers in the planner's
      costmap too, so it plans round what they see, the kerb_layer with `kerbs` too (the
      ghost stays out: the car must stop for it). Without plan_around the planner sees
      only the map, and the car stops for what's in its way: the stop zone's tests;
    - the planner (PLANNERS; hybrid when none is named, as it needs no `lattice_file`;
      the launch files always name one, as default_planner(reversing) picks): its
      block (PLANNER_BLOCKS) becomes GridBased, the name the behaviour trees ask for, and
      the spare blocks go. lattice also takes
      `lattice_file` (the primitives) and, with `reversing`, may expand backwards;
    - with `voxels` and `lidar` (aav_voxels, a trial): the lidar_layer reads the cubes and
      the road they saw (sources voxels, voxels_ground) instead of the scan, and
      collision_monitor's voxels source takes the lidar's place;
    - with `voxel_map` and `lidar` (aav_voxel_map, a challenger, TODO 22): the lidar_layer
      reads the one voxel map's cubes and road (/perception/voxel_map/*) instead; the stop
      zone keeps what it had;
    - with `kerbs` and `lidar` (TODO 119): the local costmap's kerb_layer (marks only) and
      collision_monitor's steps source, both on /perception/voxels/steps: the step
      finder's kerbs, those of the last 10 s kept by the node (the roof lidar loses a kerb
      about 4 m before the bumper, before it reaches the stop zone).
    """
    planner = server_planner(check_planner(planner))
    out = copy.deepcopy(nav2)
    # (A part of nav2.yaml with no planner_server, as some tests give, keeps none.)
    plans = out.get('planner_server', {}).get('ros__parameters')
    if plans is not None:
        chosen = copy.deepcopy(plans[PLANNER_BLOCKS[planner]])
        for block in PLANNER_BLOCKS.values():
            plans.pop(block, None)
        if planner == 'lattice' and lattice_file:
            # The launch always gives it (navigation.launch.py lattice_for, checked).
            chosen['lattice_filepath'] = lattice_file
            chosen['allow_reverse_expansion'] = bool(reversing)
        plans['GridBased'] = chosen
    servers = out['controller_server']['ros__parameters']
    monitor = out['collision_monitor']['ros__parameters']
    cubes = voxels and lidar
    lidar_source = 'voxels' if cubes else 'lidar'
    monitor['observation_sources'] = [name for name, on in (('radar', radar),
                                                            (lidar_source, lidar),
                                                            ('steps', kerbs and lidar),
                                                            ('camera', camera),
                                                            ('camera_rear', camera),
                                                            ('ghost', ghost),
                                                            ('virtual', virtual_things))
                                      if on]
    local = out['local_costmap']['local_costmap']['ros__parameters']
    gone = {layer for layer, on in (('lidar_layer', lidar), ('ghost_layer', ghost),
                                    ('kerb_layer', kerbs and lidar),
                                    ('virtual_layer', virtual_things)) if not on}
    local['plugins'] = [p for p in local['plugins'] if p not in gone]
    if cubes or (voxel_map and lidar):
        # The cubes stand up to the roof plus its margin: the layer, which bounds every
        # source's heights too, must let them through.
        layer = local['lidar_layer']
        layer['observation_sources'] = 'voxels voxels_ground'
        for bound in ('min_obstacle_height', 'max_obstacle_height'):
            layer[bound] = float(layer['voxels'][bound])
        if voxel_map:
            # The one voxel map's cubes instead (TODO 22, a challenger): the costmap only.
            # The stop zone (collision_monitor above) keeps the scan or voxels' cubes.
            for source in ('voxels', 'voxels_ground'):
                layer[source]['topic'] = layer[source]['topic'].replace(
                    '/perception/voxels/', '/perception/voxel_map/')
    # The planner sees what the sensors see too, so it plans round an obstacle that isn't on
    # the map (docs/plan.md M5): a copy of each running sensor's layer, before the inflation.
    # Not the ghost: it tests the stop, and the car must stop for it, not steer round it.
    # The kerbs too (13 Dec): the map's road edges may be metres off (OpenStreetMap), and a
    # kerb only the local costmap knows the planner would route across, leaving it to
    # the follower and the stop zone. The node keeps each step 10 s and the layer never
    # clears: a kerb doesn't move.
    planner = out['global_costmap']['global_costmap']['ros__parameters']
    seen = [layer for layer, on in (('obstacle_layer', radar), ('lidar_layer', lidar),
                                    ('kerb_layer', kerbs and lidar),
                                    ('virtual_layer', virtual_things))
            if on and plan_around]
    for layer in seen:
        planner[layer] = copy.deepcopy(local[layer])
        planner[layer]['enabled'] = True
        if layer == 'lidar_layer':
            for source in planner[layer].get('observation_sources', '').split():
                block = planner[layer][source]
                block['obstacle_max_range'] = max(float(block.get('obstacle_max_range', 0.0)),
                                                  PLANNER_SEES)
                block['raytrace_max_range'] = max(float(block.get('raytrace_max_range', 0.0)),
                                                  PLANNER_SEES + 3.0)
                if block.get('marking', True):
                    block['observation_persistence'] = max(
                        float(block.get('observation_persistence', 0.0)), PLANNER_REMEMBERS)
    if voxel_map and lidar and 'lidar_layer' in seen:
        # Fine near, coarse far: the map's 0.5 m cubes out to VOXEL_FAR_TO for the planner
        # only (the follower's costmap keeps the 0.25 m ones); they mark, and their rays
        # clear the way to them.
        layer = planner['lidar_layer']
        far = copy.deepcopy(layer['voxels'])
        far.update(topic='/perception/voxel_map/far', obstacle_min_range=0.0,
                   obstacle_max_range=VOXEL_FAR_TO, raytrace_max_range=VOXEL_FAR_TO + 3.0)
        layer['voxel_far'] = far
        layer['observation_sources'] += ' voxel_far'
        # The road seen clears as far as the far cubes mark: past it a far cube's mark
        # stayed until a ray to another far cube crossed it (15 Dec, the s-course's 208).
        layer['voxels_ground']['raytrace_max_range'] = VOXEL_FAR_TO + 3.0
    if seen:
        at = planner['plugins'].index('inflation_layer')
        planner['plugins'] = planner['plugins'][:at] + seen + planner['plugins'][at:]
    smoother = out['velocity_smoother']['ros__parameters']
    smoother['min_velocity'] = ([reverse_limit(v, reversing)] +
                                [float(x) for x in smoother['min_velocity'][1:]])
    if max_speed is not None:
        follow = servers['FollowPath']
        follow['desired_linear_vel'] = float(max_speed)
        smoother['max_velocity'][0] = float(max_speed)
    return out
