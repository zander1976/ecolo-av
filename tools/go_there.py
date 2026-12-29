#!/usr/bin/env python3
"""
Send a virtual car somewhere by the map, and wait until it is there.

    pixi run tools/ros.sh --local python3 tools/go_there.py --ahead 30 [--left 5]
    pixi run tools/ros.sh --local python3 tools/go_there.py --x 12 --y -40

The web page's WHO DRIVES card runs it for "the map" (the Garage, step 4;
docs/designs/2026-12-28_the-garage.md, 5). The navigator plans the way and stops for things.
A virtual car only: it refuses unless /system/source says SIM. Ctrl-C cancels the goal, so the
car stops. Exit 0: it stopped within --near of the place.

Subscribes  /localization/odom/global (nav_msgs/Odometry): where the car is
            /system/source (aav_interfaces/DataSource, latched): which car this is
Calls       /navigate_to_pose (nav2_msgs/NavigateToPose), our navigator
"""

import argparse
import math
import sys

from one_goal import NoCarError, OneGoal


def place(pose, args):
    """Return the goal (x, y, yaw) on the map: facing the way there."""
    x, y, yaw = pose
    if args.x is not None:
        gx, gy = args.x, args.y
    else:
        gx = x + args.ahead * math.cos(yaw) - args.left * math.sin(yaw)
        gy = y + args.ahead * math.sin(yaw) + args.left * math.cos(yaw)
    return gx, gy, math.atan2(gy - y, gx - x)


def parse(argv):
    """Return the command line, checked."""
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0].strip())
    p.add_argument('--ahead', type=float, help='m ahead of the car')
    p.add_argument('--left', type=float, default=0.0, help='m to its left (- right)')
    p.add_argument('--x', type=float, help='m, on the map')
    p.add_argument('--y', type=float)
    p.add_argument('--near', type=float, default=1.5, help='m: this close counts')
    p.add_argument('--within', type=float, default=180.0, help='s: give up after this')
    args = p.parse_args(argv)
    if (args.x is None) != (args.y is None):
        p.error('--x needs --y, and --y needs --x')
    if (args.x is None) == (args.ahead is None):
        p.error('say where: --ahead, or --x and --y')
    numbers = [args.ahead, args.left, args.x, args.y, args.near, args.within]
    if not all(n is None or math.isfinite(n) for n in numbers):
        p.error('a number, please')
    return args


def drive(args):
    """Send the goal and wait; return the exit code."""
    from action_msgs.msg import GoalStatus
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import Odometry

    car = OneGoal('go_there', NavigateToPose, '/navigate_to_pose')
    seen = {}

    def on_odom(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        seen.update(pose=(p.x, p.y, yaw), speed=abs(m.twist.twist.linear.x))

    car.node.create_subscription(Odometry, '/localization/odom/global', on_odom, 10)
    try:
        car.find(lambda: 'pose' in seen)
        x, y, yaw = place(seen['pose'], args)
        far = math.dist(seen['pose'][:2], (x, y))
        print(f'going to ({x:.1f}, {y:.1f}) on the map, {far:.0f} m from here', flush=True)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)

        def say():
            left = math.dist(seen['pose'][:2], (x, y))
            print(f"{left:.0f} m left, {seen['speed']:.1f} m/s", flush=True)

        ended = car.run(goal, args.within, say)
        if ended is None:
            return 1
        off = math.dist(seen['pose'][:2], (x, y))
        there = ended.status == GoalStatus.STATUS_SUCCEEDED and off <= args.near
        print(f"{'PASS' if there else 'FAIL'}: stopped {off:.2f} m from the place")
        return 0 if there else 1
    except NoCarError as e:
        print(f'REFUSED: {e}')
        return 2
    finally:
        car.close()


if __name__ == '__main__':
    try:
        sys.exit(drive(parse(sys.argv[1:])))
    except KeyboardInterrupt:
        sys.exit('stopped before it began')
