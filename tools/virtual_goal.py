#!/usr/bin/env python3
"""
Send a virtual car one goal once, or round a route until stopped (the digital twin).

One goal, once, when the car is ready (CUJ 2); or with `--route` a route of goals, again
and again, until stopped.

    ROS_DOMAIN_ID=61 tools/ros.sh --local python3 tools/virtual_goal.py 87.7 -72.6 [yaw] \
        [--others N]
    ROS_DOMAIN_ID=61 tools/ros.sh --local python3 tools/virtual_goal.py --route ring \
        --start-at 0 [--others N]

`pixi run virtualcars ... --goal X,Y[,YAW]` runs one per car, on its domain. It waits until
the car is ready (`frames_ready.CarReady`: map -> odom -> base_link and the local odometry
fresh, the sensor watchdog's lock off, the output mux OPEN, the navigator's action server
up, and with
`--others N` the N other cars' bodies placed in its Ravensim by the world sim, all for 5 s
on the car's clock), sends the goal once and prints how it ended. It never sends it again:
a goal the navigator aborts is the run's own result (3 Dec: MPPI's first goal, sent by
hand before the car was ready, had to be sent twice).

If the car's output mux latched STOP meanwhile (5 Dec: it opened, then latched when the
graph learnt its own sources' node names late under load), it says FAIL with the mux's
line and ends with LATCHED (3): `virtual_cars.py` restarts that car. It never clears the
latch (only a person does: /safety/output_mux/clear).

With `--route NAME` (`tools/campus_routes.yaml`; the car standing at its goal
`--start-at K`) it sends each next goal when the last is reached; a goal that fails is
sent once more, then skipped (`campus_routes.Tour`). Each line it prints starts with a
word `campus_routes.summary` counts: REACHED, FAIL, SKIP, LAP, STUCK (moved under 1 m in
60 s with a goal), MOVING (again). A goal with no end in 10 min is cancelled: a FAIL.

Subscribes  /tf (tf2_msgs/TFMessage), /localization/odom/local (nav_msgs/Odometry),
            /safety/sensor_watchdog/lock (std_msgs/Bool), /safety/output_mux/state
            (std_msgs/String), /vehicle/sim/entity_poses
            (geometry_msgs/PoseArray, latched: the models placed in its Ravensim)
Calls       /navigate_to_pose (nav2_msgs/NavigateToPose, our navigator)
"""

import argparse
import math
import os
import re
import sys
import time

from aav_description import vehicle
from action_msgs.msg import GoalStatus
import campus_routes
import frames_ready
from geometry_msgs.msg import PoseArray
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from tf2_msgs.msg import TFMessage

READY_TIME = 300.0   # s of wall time to wait for the car
DRIVE_TIME = 900.0   # s of wall time to wait for the goal's end
LEG_TIME = 600.0     # s of wall time for one goal of a route, then cancelled: a FAIL
LATCHED = 3          # the exit code: the car's output mux latched STOP before the first goal


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class GoalSender(Node):
    """Hears whether the car is ready; holds the navigator's action client."""

    def __init__(self, others):
        super().__init__('virtual_goal', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.car = frames_ready.CarReady(others=others, gate=True)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseArray, '/vehicle/sim/entity_poses', self.on_placed,
                                 latched)
        self.create_subscription(TFMessage, '/tf', self.on_tf, 50)
        self.create_subscription(Odometry, frames_ready.ODOMETRY, self.on_odom, 10)
        self.place = None   # (x, y) in odom: for the progress check
        self.create_subscription(Bool, '/safety/sensor_watchdog/lock', self.on_lock, 10)
        self.create_subscription(String, '/safety/output_mux/state', self.on_gate, 10)
        self.nav = ActionClient(self, NavigateToPose,
                                vehicle.navigator_action('navigate_to_pose'))

    def on_odom(self, msg):
        self.car.frames.odom(seconds(msg.header.stamp))
        self.place = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def on_tf(self, msg):
        for t in msg.transforms:
            self.car.frames.transform(t.header.frame_id, t.child_frame_id,
                                      seconds(t.header.stamp))

    def on_placed(self, msg):
        self.car.placed = len(msg.poses)

    def on_lock(self, msg):
        self.car.lock = msg.data

    def on_gate(self, msg):
        self.car.gate_state = msg.data

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_until(self, done, wall):
        end = time.monotonic() + wall
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if done():
                return True
        return False


def say(what):
    print(f'virtual_goal (domain {os.environ.get("ROS_DOMAIN_ID", "?")}, '
          f'{time.strftime("%H:%M:%S")}): {what}', flush=True)


def goal_of(x, y, yaw):
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
    goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
    goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
    return goal


def wait_ready(node):
    """Spin until the car is ready: True; False if it isn't in READY_TIME; LATCHED."""
    last = [None, 0.0]

    def ready():
        if node.car.latched:
            return True
        node.car.navigator = node.nav.server_is_ready()
        missing = node.car.missing(node.now())
        # What is missing, not how old: a line when that changes, or every 15 s.
        kinds = [re.sub(r'[\d.]+ s', 'N s', m) for m in missing]
        if missing and (kinds != last[0] or time.monotonic() - last[1] > 15.0):
            say('waiting: ' + '; '.join(missing))
            last[:] = [kinds, time.monotonic()]
        return not missing

    if node.spin_until(ready, READY_TIME):
        if node.car.latched:
            say(f'FAIL: the output mux latched: {node.car.latched}')
            return LATCHED
        return True
    say(f'FAIL: not ready in {READY_TIME:.0f} s')
    return False


def ending(answer):
    """(ok, why) of a NavigateToPose result."""
    if answer.status == GoalStatus.STATUS_SUCCEEDED:
        return True, ''
    why = getattr(answer.result, 'error_msg', '') or f'error {answer.result.error_code}'
    return False, f'status {answer.status}: {why}'


def once(node, x, y, yaw):
    """Send the one goal, once; return 0 if reached, else 1."""
    sent = node.nav.send_goal_async(goal_of(x, y, yaw))
    start = time.monotonic()
    say(f'ready: goal ({x:.1f}, {y:.1f}) sent, once')
    if not node.spin_until(sent.done, 30.0) or not sent.result().accepted:
        say('FAIL: the navigator refused the goal')
        return 1
    result = sent.result().get_result_async()
    if not node.spin_until(result.done, DRIVE_TIME):
        say(f'FAIL: no end in {DRIVE_TIME:.0f} s')
        return 1
    took = time.monotonic() - start
    ok, why = ending(result.result())
    if ok:
        say(f'REACHED the goal in {took:.0f} s')
        return 0
    say(f'FAIL: {why.replace(": ", f" after {took:.0f} s: ", 1)}')
    return 1


def drive_leg(node, goal, progress):
    """
    Send one goal of the route and wait for its end, watching the car's progress.

    Return (ok, why, seconds). A goal with no end in LEG_TIME is cancelled.
    """
    start = time.monotonic()

    def watch():
        if node.place is not None:
            said = progress.update(node.now(), *node.place)
            if said == 'stuck':
                say(f'STUCK: moved under {progress.move:.0f} m in {progress.time:.0f} s, '
                    f'at ({node.place[0]:.1f}, {node.place[1]:.1f}) odom')
            elif said == 'moving':
                say('MOVING again')

    sent = node.nav.send_goal_async(goal_of(goal.x, goal.y, goal.yaw))
    if not node.spin_until(sent.done, 30.0) or not sent.result().accepted:
        return False, 'the navigator refused the goal', time.monotonic() - start
    handle = sent.result()
    result = handle.get_result_async()
    end = start + LEG_TIME
    while time.monotonic() < end and not result.done():
        rclpy.spin_once(node, timeout_sec=0.1)
        watch()
    took = time.monotonic() - start
    if not result.done():
        cancel = handle.cancel_goal_async()
        node.spin_until(cancel.done, 5.0)
        return False, f'no end in {LEG_TIME:.0f} s: cancelled', took
    ok, why = ending(result.result())
    return ok, why, took


def loop(node, route, start):
    """Round the route until stopped (Ctrl-C, SIGTERM)."""
    tour = campus_routes.Tour(route, start, node.now())
    progress = campus_routes.Progress()
    say(f'ready: round {route.name} ({len(route.waypoints)} goals) from goal '
        f'{start + 1}, until stopped')
    while True:
        goal = tour.goal
        label = tour.label()
        tour.sent()
        ok, why, took = drive_leg(node, goal, progress)
        what = tour.result(ok, node.now())
        if ok:
            say(f'REACHED {label} in {took:.0f} s')
        elif what == 'again':
            say(f'FAIL {label} after {took:.0f} s: {why}; sending it once more')
        else:
            say(f'FAIL {label} after {took:.0f} s: {why}')
            say(f'SKIP {label}: failed twice, on to the next')
        if tour.lapped:
            s, reached, skipped = tour.last_lap
            say(f'LAP {tour.laps} of {route.name} in {s:.0f} s: {reached} reached, '
                f'{skipped} skipped')
        if not ok:
            node.spin_until(lambda: False, 2.0)   # a breath before the next try


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.strip().split('\n\n')[0])
    parser.add_argument('x', type=float, nargs='?')
    parser.add_argument('y', type=float, nargs='?')
    parser.add_argument('yaw', type=float, nargs='?', default=0.0)
    parser.add_argument('--others', type=int, default=0,
                        help="other cars' bodies to wait for in this car's Ravensim (0)")
    parser.add_argument('--route', help='drive round this route of --routes, until stopped')
    parser.add_argument('--start-at', type=int, default=0,
                        help="with --route: the route's goal the car stands at (0)")
    parser.add_argument('--routes', default=str(campus_routes.ROUTES),
                        help='the routes file (tools/campus_routes.yaml)')
    args = parser.parse_args(argv)
    route = None
    if args.route:
        try:
            route = campus_routes.load(args.routes)[args.route]
        except KeyError:
            parser.error(f'--route {args.route}: no such route in {args.routes}')
    elif args.x is None or args.y is None:
        parser.error('give X Y [YAW], or --route NAME')
    rclpy.init()
    node = GoalSender(args.others)
    try:
        ready = wait_ready(node)
        if ready == LATCHED:
            return LATCHED
        if not ready:
            return 1
        if route is not None:
            return loop(node, route, args.start_at)
        return once(node, args.x, args.y, args.yaw)
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
