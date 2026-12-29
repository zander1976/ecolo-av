#!/usr/bin/env python3
"""
Drive a virtual car in a straight pattern: speed up, hold, slow down.

    pixi run tools/ros.sh --local python3 tools/drive_pattern.py --speed 1.5 --up 5 --hold 10
    pixi run tools/ros.sh --local python3 tools/drive_pattern.py --speed 1 --metres 10

The web page's WHO DRIVES card runs it for "a pattern" and "so many metres" (the Garage, step
4). With --metres the wheels alone say when to slow down: no GPS, no map (dead reckoning). A
virtual car only: it refuses unless /system/source says SIM. Ctrl-C slows the car down and
waits until it stands. Exit 0: it drove the whole pattern.

Subscribes  /system/source (aav_interfaces/DataSource, latched): which car this is
Calls       /scripted_drive (aav_interfaces/ScriptedDrive), aav_scripted's driver
"""

import argparse
import math
import sys

from one_goal import NoCarError, OneGoal

RAMP = 0.5       # m/s^2, both ways, with --metres
PHASES = ('speeding up', 'holding', 'slowing down', 'stopped')
NEAR = 0.1       # the share of the way it may be out, with --metres; 0.5 m at least


def pattern(args):
    """Return the goal's numbers: speed, acceleration, deceleration, hold time, distance."""
    if args.metres is None:
        return (args.speed, args.speed / args.up, args.speed / args.down, args.hold, 0.0)
    # The ramps are part of the way (v^2 / 2a each); a short one never reaches the speed.
    speed = min(args.speed, math.sqrt(0.8 * args.metres * RAMP))
    return (speed, RAMP, RAMP, 0.0, args.metres - speed * speed / RAMP)


def parse(argv):
    """Return the command line, checked."""
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0].strip())
    p.add_argument('--speed', type=float, required=True, help='m/s')
    p.add_argument('--up', type=float, default=5.0, help='s to speed up')
    p.add_argument('--hold', type=float, default=10.0, help='s at that speed')
    p.add_argument('--down', type=float, default=5.0, help='s to slow down')
    p.add_argument('--metres', type=float, help='the whole way, instead of the times')
    args = p.parse_args(argv)
    above_0 = [args.speed, args.up, args.down]
    if args.metres is not None:
        above_0.append(args.metres)
    if not all(math.isfinite(n) and n > 0 for n in above_0):
        p.error('numbers above 0, please')
    if not (math.isfinite(args.hold) and args.hold >= 0):
        p.error('--hold: 0 or more')
    return args


def drive(args):
    """Send the goal and wait; return the exit code."""
    from aav_interfaces.action import ScriptedDrive
    from action_msgs.msg import GoalStatus

    car = OneGoal('drive_pattern', ScriptedDrive, '/scripted_drive')
    now = {}

    def say():
        if f := now.get('f'):
            print(f'{PHASES[f.phase]}: {f.measured_speed:.1f} m/s '
                  f'(asked {f.commanded_speed:.1f}), {f.distance_travelled:.1f} m', flush=True)

    try:
        car.find()
        speed, up, down, hold, metres = pattern(args)
        goal = ScriptedDrive.Goal()
        goal.target_speed, goal.acceleration, goal.deceleration = speed, up, down
        goal.hold_time, goal.hold_distance = hold, metres
        # The driver ends a stuck drive itself, at twice its time and 3 s.
        ideal = speed / up + speed / down + hold + metres / speed
        ended = car.run(goal, 2 * ideal + 10, say, lambda m: now.update(f=m.feedback))
        if ended is None:
            return 1
        far = ended.result.distance_travelled
        passed = ended.status == GoalStatus.STATUS_SUCCEEDED and ended.result.success
        words = '' if passed else f' ({ended.result.message})'
        if passed and args.metres is not None:
            passed = abs(far - args.metres) <= max(0.5, NEAR * args.metres)
            words = f' of {args.metres:g}, by the wheels'
        print(f"{'PASS' if passed else 'FAIL'}: {far:.1f} m{words}")
        return 0 if passed else 1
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
