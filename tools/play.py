#!/usr/bin/env python3
"""
Play a recorded drive's measurements, never its commands, on this computer only.

  pixi run play bags/<drive>            /sensors, /vehicle/odom and /tf_static, with a clock
  pixi run play bags/<drive> --also /perception    more areas or topics
  pixi run play bags/<drive> --rate 0.5 --start-offset 20 --loop
  pixi run play bags/<drive> --list     what it would play, and what it leaves out

tools/record.sh records the live commands and the e-stop under their own names, so a plain
`ros2 bag play` beside a running car sends old commands to it, or an old "e-stop off" (the
audit of 23 Dec, row 1.9). This one refuses every topic that commands (FORBIDDEN), and
pixi.toml starts it through tools/ros.sh --local. To drive a recorded drive again, on
purpose: tools/replay_commands.sh.
"""

import argparse
import os
from pathlib import Path
import sys

import yaml

# What the EKFs, perception and the maps read (replay.launch.py's list and every sensor).
PLAYED = ('/sensors', '/vehicle/odom', '/tf_static')
# Never: what drives, stops, arms or steers the car, or says where data comes from.
FORBIDDEN = ('/drivers', '/control', '/ego', '/safety', '/spine', '/can', '/cmd_vel',
             '/cmd_vel_nav', '/goal_pose', '/plan', '/drive_to_point', '/navigate_to_pose',
             '/system', '/hud', '/tf')


def under(topic, areas):
    """Whether `topic` is one of `areas`, or below one."""
    return any(topic == a or topic.startswith(a.rstrip('/') + '/') for a in areas)


def choose(topics, also=()):
    """
    Return the bag's topics to play, sorted.

    ValueError: `also` names a topic that commands, or one the bag hasn't got.
    """
    for a in also:
        if a == '/' or under(a, FORBIDDEN):
            raise ValueError(f'{a} commands the car, or speaks for its safety: never played '
                             '(to drive a drive again: tools/replay_commands.sh)')
        if not any(under(t, (a,)) for t in topics):
            raise ValueError(f'{a}: not in the bag')
    return sorted(t for t in topics
                  if under(t, (*PLAYED, *also)) and not under(t, FORBIDDEN))


def bag_dir(folder):
    """Return the bag in a drive's folder: the folder itself, or its bag/ (drive.yaml beside)."""
    inner = Path(folder) / 'bag'
    return inner if (inner / 'metadata.yaml').exists() else Path(folder)


def topics_of(bag):
    """Return the topics with messages in a bag directory, from its metadata.yaml."""
    with open(Path(bag) / 'metadata.yaml') as f:
        info = yaml.safe_load(f)['rosbag2_bagfile_information']
    return [t['topic_metadata']['name'] for t in info['topics_with_message_count']
            if t['message_count'] > 0]


def command(bag, topics, played, args):
    """Return the ros2 bag play command: the bag's own /clock if it has one, else --clock."""
    clock = ['/clock'] if '/clock' in topics else []
    cmd = ['ros2', 'bag', 'play', str(bag), '--rate', str(args.rate),
           '--start-offset', str(args.start_offset)]
    cmd += [] if clock else ['--clock']
    cmd += ['--loop'] if args.loop else []
    return [*cmd, '--topics', *clock, *played]


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().split('\n\n')[0])
    ap.add_argument('bag', help='the bag directory (bags/<drive>)')
    ap.add_argument('--also', nargs='+', default=[], metavar='TOPIC',
                    help='more topics or areas, such as /perception')
    ap.add_argument('--rate', type=float, default=1.0)
    ap.add_argument('--start-offset', type=float, default=0.0, metavar='S')
    ap.add_argument('--loop', action='store_true')
    ap.add_argument('--list', action='store_true', help='say what it would play, and stop')
    args = ap.parse_args()
    if os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
        sys.exit('play: this computer only: pixi run play <bag> (tools/ros.sh --local)')
    try:
        bag = bag_dir(args.bag)
        topics = topics_of(bag)
        played = choose(topics, args.also)
    except (OSError, KeyError, ValueError) as e:
        sys.exit(f'play: {e}')
    if not played:
        sys.exit(f'play: no measurement in {args.bag}')
    print('playing:', ' '.join(played))
    print('left out:', ' '.join(sorted(set(topics) - set(played) - {'/clock'})) or 'nothing')
    if not args.list:
        cmd = command(bag, topics, played, args)
        os.execvp(cmd[0], cmd)


if __name__ == '__main__':
    main()
