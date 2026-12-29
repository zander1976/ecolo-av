#!/usr/bin/env python3
"""
Run a virtual vehicle that is not our car, from its vehicle file (RavenBody).

    pixi run robot                  # the sample rover on the road world: a square, PASS or FAIL
    pixi run drone                  # the sample quad: takes off to 3 m, holds, flies 15 m,
                                    #   lands; PASS or FAIL; its body on the world domain
    pixi run drone --land           # it finds a printed marker with its own camera and lands
                                    #   on it; PASS within 0.2 m of the middle (0.4 in wind)
    pixi run drone --land --wind 4,0,0 --gusts 1     # ... in 4 m/s of wind, gusting
    pixi run drone --watch          # ... with the world sim open (pixi run world): see it fly
    pixi run robot --hold           # either, then keep it running: drive or fly it yourself
                                    #   on /control/sim/cmd_vel (TwistStamped); Ctrl-C ends it
    pixi run robot --car-file F     # another vehicle file (physics: diff_drive or drone)

It starts `aav_sim_models` `vehicle.launch.py` in its own process group, on a free ROS
domain of 150-230 (this computer only: `tools/ros.sh --local`). The robot gets the plan
below on `/control/sim/cmd_vel` at 20 Hz: ahead, a quarter turn on the spot, ahead again,
stop. The drone flies its own mission (`mission:=`, Ravensim's autopilot) and shares its
body on the world domain 101, this computer only (`world_peer:=true`), where the world sim
draws it at its height. Ravensim's truth says where the body went. Each vehicle runs in
its own namespace, its name's (`rover-1` -> `/rover_1`). A robot passes only if its sensor
nodes and TF tree came too (0.8): its IMU on `/rover_1/sensors/imu/data_raw`, its lidar on
`/rover_1/sensors/lidar/points`, and every link of its URDF on `/rover_1/tf` or
`/rover_1/tf_static`, odom -> its root among them. Ends 0: passed, 1: not, 2: can't run.

With `--land` a `landing_pad` is put on the road at PAD, the drone is told it is somewhere
near NEAR (1.4 m off), and `drone_eyes` and `drone_land` (aav_drone) do the rest. Its cameras
are built first: minutes, the first time.

Subscribes  /<ns>/vehicle/sim/truth (nav_msgs/Odometry); a robot's /<ns>/sensors/imu/data_raw
            (sensor_msgs/Imu), /<ns>/sensors/lidar/points (sensor_msgs/PointCloud2),
            /<ns>/tf and /<ns>/tf_static (tf2_msgs/TFMessage); with --land,
            /<ns>/drivers/land/state (diagnostic_msgs/DiagnosticStatus)
Publishes   /control/sim/cmd_vel (geometry_msgs/TwistStamped, 20 Hz; the robot only)
Calls       /<ns>/vehicle/sim/spawn_entity (simulation_interfaces/SpawnEntity): the landing pad
"""

import argparse
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

from _source_tree import ROOT
from aav_description import car_file as car_files
from aav_sim_models import bodies, worlds

ROBOTS = ROOT / 'ros/sim/aav_sim_models/robots'
ROVER = ROBOTS / 'rover/rover.yaml'
QUAD = ROBOTS / 'quad/quad.yaml'
START_TIME = 60.0   # s for the simulator to send its first truth
RATE = 20.0         # Hz: the twists
FLIGHT_TIME = 60.0  # s: the most a drone's mission may take

# The robot's plan: (seconds, forward m/s, turn rad/s), one after another.
ROBOT_PLAN = ((4.0, 0.8, 0.0), (math.pi / 2 / 0.8 + 0.4, 0.0, 0.8), (3.0, 0.8, 0.0),
              (2.0, 0.0, 0.0))
# The drone's mission: up to 3 m, hold, 15 m ahead (the road world's x), hold, down.
HEIGHT = 3.0
GOAL = (15.0, 0.0)
MISSION = f'takeoff {HEIGHT:g}; hold 3; goto {GOAL[0]:g} {GOAL[1]:g}; hold 2; land'

# The landing: where the pad lies (m, m, rad), and where the drone is told to look for it.
PAD = (10.0, 2.0, 0.7)
NEAR = (11.0, 1.0)
LAND_TIME = 150.0    # s: a climb, the flight there, and up to three climbs to look again
ON_IT = 0.2          # m from the pad's middle, in still air
ON_IT_IN_WIND = 0.4


def plan_at(plan, t):
    """Return (forward, turn) the plan asks for t s after it starts; None once it's done."""
    for length, forward, turn in plan:
        if t < length:
            return forward, turn
        t -= length
    return None


def judge_robot(poses):
    """
    Return (passed, why) for a robot's drive: [(t, x, y, z, yaw)] from the truth.

    It must have gone at least 3 m from where it started, turned at least 60 degrees, and
    stood still (under 5 cm) in its last second.
    """
    if len(poses) < 2:
        return False, 'no truth heard'
    _, x0, y0, _, yaw0 = poses[0]
    t_end, x1, y1, _, yaw1 = poses[-1]
    far = max(math.hypot(x - x0, y - y0) for _, x, y, _, _ in poses)
    turned = abs(math.atan2(math.sin(yaw1 - yaw0), math.cos(yaw1 - yaw0)))
    last = [(x, y) for t, x, y, _, _ in poses if t >= t_end - 1.0]
    still = max(math.hypot(x - x1, y - y1) for x, y in last)
    why = f'went {far:.1f} m, turned {math.degrees(turned):.0f} deg, last second {still:.3f} m'
    return far >= 3.0 and turned >= math.radians(60) and still < 0.05, why


def judge_drone(poses, height=HEIGHT, goal=GOAL):
    """
    Return (passed, why) for a drone's mission: [(t, x, y, z, yaw)] from the truth.

    Its highest within 10 % of the height asked, and it ends on the ground (under 5 cm)
    within 0.5 m of the goal.
    """
    if len(poses) < 2:
        return False, 'no truth heard'
    top = max(z for _, _, _, z, _ in poses)
    _, x, y, z, _ = poses[-1]
    off = math.hypot(x - goal[0], y - goal[1])
    why = f'rose to {top:.2f} m, ended {off:.2f} m from ({goal[0]:g}, {goal[1]:g}) at {z:.2f} m'
    return abs(top - height) <= 0.1 * height and off <= 0.5 and z < 0.05, why


def judge_landing(poses, windy, said='', pad=PAD):
    """
    Return (passed, why) for a landing on the marker: [(t, x, y, z, yaw)] from the truth.

    It must have flown (over 2 m up) and stand on the pad: within ON_IT of its middle, or
    ON_IT_IN_WIND. `said`: the last thing drone_land said.
    """
    if len(poses) < 2:
        return False, 'no truth heard'
    top = max(z for _, _, _, z, _ in poses)
    _, x, y, z, yaw = poses[-1]
    off = math.hypot(x - pad[0], y - pad[1])
    turned = abs(math.atan2(math.sin(yaw - pad[2]), math.cos(yaw - pad[2])))
    why = (f'rose to {top:.1f} m, ended {off:.2f} m from the middle of the marker at '
           f'{z:.2f} m, {math.degrees(turned):.0f} deg off its way'
           + (f' (drone_land: {said})' if said else ''))
    return top > 2.0 and z < 0.05 and off <= (ON_IT_IN_WIND if windy else ON_IT), why


def air(text):
    """Return --wind's three numbers (m/s: map x, y, up), or raise ValueError."""
    numbers = [float(v) for v in text.split(',')]
    if len(numbers) != 3 or not all(math.isfinite(v) and abs(v) <= 15 for v in numbers):
        raise ValueError(f'{text}: three numbers, x,y,up in m/s, 15 at most')
    return numbers


def place_pad(node, space):
    """Lay the landing pad on the road; return whether the simulator did."""
    from simulation_interfaces.srv import SpawnEntity
    import rclpy
    client = node.create_client(SpawnEntity, f'/{space}/vehicle/sim/spawn_entity')
    if not client.wait_for_service(timeout_sec=20.0):
        return False
    request = SpawnEntity.Request(name='landing_pad', uri='model://landing_pad')
    request.initial_pose.header.frame_id = 'map'
    pose = request.initial_pose.pose
    pose.position.x, pose.position.y = PAD[:2]
    pose.orientation.z, pose.orientation.w = math.sin(PAD[2] / 2), math.cos(PAD[2] / 2)
    placed = client.call_async(request)
    rclpy.spin_until_future_complete(node, placed, timeout_sec=10.0)
    return placed.done() and placed.result().result.result == 1


def urdf_links(car_file):
    """Return (the vehicle's namespace, every link of its URDF) from its vehicle file."""
    car = car_files.load(car_file)
    urdf = car_files.body_path(car, car_file)
    links = {link.get('name') for link in ET.parse(urdf).getroot().iter('link')}
    return bodies.namespace(car['name']), links


def judge_parts(heard, links):
    """
    Return (passed, why) for a robot's sensor nodes and TF tree, from what was heard.

    `heard`: {'imu': messages, 'lidar': clouds, 'frames': {(parent, child)}}; `links`: its
    URDF's. Each sensor heard at least once, every link a frame of the tree, odom among the
    parents (Ravensim's odom -> its root).
    """
    children = {child for _, child in heard['frames']}
    missing = sorted(links - children)
    odom = any(parent == 'odom' for parent, _ in heard['frames'])
    why = (f"IMU {heard['imu']} readings, lidar {heard['lidar']} clouds, "
           f'{len(children & links)} of {len(links)} links in its TF tree'
           + (f" (missing {', '.join(missing)})" if missing else '')
           + ('' if odom else ', no odom'))
    return heard['imu'] > 0 and heard['lidar'] > 0 and not missing and odom, why


def landed_at_goal(poses, goal=GOAL):
    """Return whether the drone has come down near the goal (its mission done)."""
    if not poses:
        return False
    _, x, y, z, _ = poses[-1]
    return z < 0.02 and math.hypot(x - goal[0], y - goal[1]) < 0.5


def run(drone, hold, space, heard=None, landing=None):
    """
    Fly the drone's mission or drive the robot's plan; return [(t, x, y, z, yaw)].

    `space`: the vehicle's namespace. `heard` (a robot's): filled with what its sensor nodes
    and TF tree sent, as `judge_parts` reads it. `landing` (a drone's, --land): filled with
    `said`, the last thing drone_land said.
    """
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, PointCloud2
    from tf2_msgs.msg import TFMessage

    rclpy.init()
    node = rclpy.create_node('body_run')
    poses = []
    if heard is not None:
        heard.update(imu=0, lidar=0, frames=set())

        def count(key):
            return lambda _: heard.__setitem__(key, heard[key] + 1)

        def frames(msg):
            heard['frames'].update((t.header.frame_id, t.child_frame_id)
                                   for t in msg.transforms)

        latched = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(Imu, f'/{space}/sensors/imu/data_raw', count('imu'), 10)
        node.create_subscription(PointCloud2, f'/{space}/sensors/lidar/points',
                                 count('lidar'), 10)
        node.create_subscription(TFMessage, f'/{space}/tf', frames, 50)
        node.create_subscription(TFMessage, f'/{space}/tf_static', frames, latched)

    def truth(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        poses.append((time.monotonic(), p.x, p.y, p.z, yaw))

    node.create_subscription(Odometry, f'/{space}/vehicle/sim/truth', truth, 10)
    twist = node.create_publisher(TwistStamped, '/control/sim/cmd_vel', 1)

    def spin_for(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)

    end = time.monotonic() + START_TIME
    while not poses and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if poses and landing is not None:
        from diagnostic_msgs.msg import DiagnosticStatus

        def state(msg):
            if msg.message != landing.get('said'):
                print(f'  {msg.message}, {poses[-1][3]:.1f} m up')
            landing.update(said=msg.message,
                           over=any(v.key == 'over' and v.value == 'true' for v in msg.values))

        node.create_subscription(DiagnosticStatus, f'/{space}/drivers/land/state', state, 10)
        if place_pad(node, space):
            end = time.monotonic() + LAND_TIME
            while time.monotonic() < end and not landing.get('over'):
                spin_for(0.5)
            spin_for(1.0)
        else:
            landing['said'] = 'the simulator did not place the landing pad'
    elif poses and drone:
        end = time.monotonic() + FLIGHT_TIME
        while time.monotonic() < end:
            spin_for(0.5)
            if max(z for _, _, _, z, _ in poses) > 1.0 and landed_at_goal(poses):
                spin_for(1.0)
                break
    elif poses:
        poses.clear()
        start = time.monotonic()
        while (asked := plan_at(ROBOT_PLAN, time.monotonic() - start)) is not None:
            msg = TwistStamped()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.twist.linear.x, msg.twist.angular.z = asked
            twist.publish(msg)
            spin_for(1.0 / RATE)
    if poses and hold:
        print('holding: drive it on /control/sim/cmd_vel (TwistStamped; a drone: linear.z '
              'up); Ctrl-C ends it')
        try:
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.5)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
    node.destroy_node()
    rclpy.try_shutdown()
    return [(t - poses[0][0], x, y, z, yaw) for t, x, y, z, yaw in poses] if poses else []


def stop(launch):
    """
    Stop a launch by its own process group: SIGINT, then SIGTERM, then SIGKILL.

    A second Ctrl-C while it stops is ignored (pixi passes one on too): the launch is in its
    own session, so this program dying first would leave it running.
    """
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    for sig, wait in ((signal.SIGINT, 10.0), (signal.SIGTERM, 3.0), (signal.SIGKILL, 1.0)):
        if launch.poll() is not None:
            return
        try:
            os.killpg(launch.pid, sig)
        except ProcessLookupError:
            return
        try:
            launch.wait(wait)
        except subprocess.TimeoutExpired:
            pass


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.strip().split('\n\n')[0])
    parser.add_argument('kind', choices=('robot', 'drone'))
    parser.add_argument('--car-file', help='a vehicle file (default: the sample rover or quad)')
    parser.add_argument('--world', default='road')
    parser.add_argument('--mission', default=MISSION, help="a drone's mission")
    parser.add_argument('--land', action='store_true',
                        help='a drone: land on a marker its own camera finds')
    parser.add_argument('--wind', default='0,0,0', help="a drone's air: x,y,up in m/s")
    parser.add_argument('--gusts', type=float, default=0.0, help='gusts round it, m/s')
    parser.add_argument('--hold', action='store_true', help='keep it running afterwards')
    parser.add_argument('--watch', action='store_true',
                        help='open the world sim first (pixi run world), to see it')
    parser.add_argument('--log', default='/tmp/aav-body-run.log')
    args = parser.parse_args(argv)
    drone = args.kind == 'drone'
    try:
        windy = any(air(args.wind)) or args.gusts > 0
    except ValueError as e:
        parser.error(f'--wind {e}')
    if not drone and (args.land or windy):
        parser.error('--land, --wind and --gusts: a drone only')
    car_file = args.car_file or str(QUAD if drone else ROVER)
    space, links = urdf_links(car_file)
    from aav_io_mux.domains import free_domain
    try:
        os.environ['ROS_DOMAIN_ID'] = str(free_domain(150, 230))
    except RuntimeError as e:
        print(f"can't run: {e}")
        return 2
    print(f'{Path(car_file).name} on the {args.world} world, domain '
          f"{os.environ['ROS_DOMAIN_ID']}, namespace /{space}; the simulator's log in "
          f'{args.log}')
    command = ['ros2', 'launch', 'aav_sim_models', 'vehicle.launch.py',
               f'car_file:={car_file}', f'world:={args.world}']
    if drone:
        command += ['world_peer:=true', f'wind:={args.wind}', f'gusts:={args.gusts}']
    if args.land:
        command += ['land:=true', f'near_x:={NEAR[0]}', f'near_y:={NEAR[1]}']
        print('building its camera, if it changed (minutes, the first time)')
        if subprocess.run(['cargo', 'build', '--release', '-q', '--features',
                           worlds.sim_cameras_features(os.environ), '--manifest-path',
                           str(ROOT / worlds.SIM_CAMERAS)], cwd=ROOT).returncode:
            print("can't run: its camera did not build")
            return 2
    elif drone:
        command.append(f'mission:={args.mission}')
        print(f'mission: {args.mission}')
    started = []
    try:
        if args.watch:
            # The world sim: joins the world domain on this computer and draws every body.
            started.append(subprocess.Popen([str(ROOT / 'tools/world.sh')], cwd=ROOT,
                                            start_new_session=True))
        with open(args.log, 'w') as f:
            started.append(subprocess.Popen(command, start_new_session=True, stdout=f,
                                            stderr=subprocess.STDOUT))
        parts = None if drone else {}
        landing = {} if args.land else None
        poses = run(drone, args.hold, space, parts, landing)
    finally:
        for process in reversed(started):
            stop(process)
    if not poses:
        print(f"can't run: the simulator sent no truth in {START_TIME:.0f} s (its log: "
              f'{args.log})')
        return 2
    if args.land:
        passed, why = judge_landing(poses, windy, landing.get('said', ''))
    else:
        passed, why = (judge_drone if drone else judge_robot)(poses)
    print(f"{'PASS' if passed else 'FAIL'}: {why}")
    if parts is not None:
        found, said = judge_parts(parts, links)
        print(f"{'PASS' if found else 'FAIL'}: its sensors and TF: {said}")
        passed = passed and found
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
