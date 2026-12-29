#!/usr/bin/env python3
"""
How far off is each way of knowing where we are? One recording, against tape marks.

Jobs P13 and H20 (docs/steps-4-lot.md): the car stops on tape marks, 10 s each, and this
says how far off the wheels, GPS, the lidar's map and the mix were at each.

    pixi run measure where bags/<it> --marks marks.csv
    pixi run measure where bags/<it> --marks marks.csv --laps 3       the loop, 3 times
    pixi run measure where bags/<it> --marks marks.csv --other-way    the loop backwards
    pixi run measure where bags/<it> --stops                          only list the stops
    pixi run measure where bags/<it> --truth                          Ravensim: its own truth

The marks: a CSV, `mark,x,y`, in metres from the start mark (tools/examples/tape-marks.csv).

Reads       /localization/odom/local   the wheels and the gyro (odom frame)
            /localization/gps/odom     GPS (map frame)
            /localization/ndt/pose     the lidar's map (map frame)
            /localization/odom/global  the mix (map frame)
            /vehicle/odom              when the car stood, and how far it drove
Writes      <recording>/where/report.md, where.json, where.svg (or --out)

The sums, and how the frames are lined up: tools/where_core.py. Only reads the recording;
needs ROS for that (tools/ros.sh --local).
"""

import argparse
import json
import math
import os
import sys

import where_core as core

LOCAL = '/localization/odom/local'
GLOBAL = '/localization/odom/global'
WAYS = (('Wheels and gyro', LOCAL), ('GPS', '/localization/gps/odom'),
        ("The lidar's map", '/localization/ndt/pose'), ('All of them, mixed', GLOBAL))
WHEEL = '/vehicle/odom'
TRUTH = '/vehicle/sim/truth'
NO_YAW = ('/localization/gps/odom',)        # a GPS fix has a place, no direction
UNKNOWN = 1e3       # m2: a covariance this big says "I don't know", not a number


def pose(t, stamped, topic):
    """Return a Pose from an Odometry's or a PoseWithCovarianceStamped's pose."""
    p, q, cov = stamped.pose.position, stamped.pose.orientation, stamped.covariance
    var = cov[0] + cov[7]
    return core.Pose(
        t, p.x, p.y,
        None if topic in NO_YAW else
        math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
        math.sqrt(var) if 0 < var < UNKNOWN else None)


def read_bag(path):
    """Return ({topic: [Pose]}, [(s, m/s)], the first message's s) from a recording."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    # tools/record.sh puts the bag itself in <recording>/bag
    inner = os.path.join(path, 'bag')
    if not os.path.exists(os.path.join(path, 'metadata.yaml')) and os.path.isdir(inner):
        path = inner
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    start = reader.get_metadata().starting_time.nanoseconds * 1e-9
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = [t for t in (*(t for _, t in WAYS), WHEEL, TRUTH) if t in types]
    if not wanted:
        raise core.MarksError('none of the places are in this recording')
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))
    classes = {t: get_message(types[t]) for t in wanted}
    poses, speeds = {t: [] for t in wanted}, {WHEEL: [], LOCAL: []}
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        msg, t = deserialize_message(data, classes[topic]), stamp * 1e-9
        if topic in speeds:
            speeds[topic].append((t, msg.twist.twist.linear.x))
        if topic != WHEEL:
            poses[topic].append(pose(t, msg.pose, topic))
    return poses, speeds[WHEEL] or speeds[LOCAL], start


def truth_marks(truth, stops):
    """Return the stops as marks, from the simulator's truth: x ahead of the car, y left."""
    at = [core.seen(truth, s) for s in stops]
    if len(at) < 2 or any(s is None for s in at):
        raise core.MarksError('--truth: needs the truth at two stops or more')
    a = at[0]
    c, s_ = math.cos(-a.yaw), math.sin(-a.yaw)
    return [core.Mark(str(i) if i else 'start', c * (p.x - a.x) - s_ * (p.y - a.y),
                      s_ * (p.x - a.x) + c * (p.y - a.y)) for i, p in enumerate(at)]


def parse(argv):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('recording', help='the folder of a recording')
    how = ap.add_mutually_exclusive_group(required=True)
    how.add_argument('--marks', help='the tape marks: a CSV, mark,x,y in metres from the start')
    how.add_argument('--stops', action='store_true', help='only list when the car stood')
    how.add_argument('--truth', action='store_true',
                     help="a simulator's recording: its own truth is the tape")
    ap.add_argument('--laps', type=int, default=1, help='the marks, this many times round')
    ap.add_argument('--other-way', action='store_true',
                    help='the loop was driven the other way: start, then the last mark first')
    ap.add_argument('--turn', choices=('fit', 'heading'), default='fit',
                    help="line each way up by its best turn, or by the car's own heading "
                         'on the start mark')
    ap.add_argument('--min-stop', type=float, default=core.MIN_STOP,
                    help='the shortest stop that counts, s')
    ap.add_argument('--out', help='where the report goes (default: <recording>/where)')
    args = ap.parse_args(argv)
    if args.laps < 1 or args.min_stop <= core.SETTLE:
        ap.error(f'--laps from 1, --min-stop over {core.SETTLE:g} s')
    return args


def main(argv=None):
    args = parse(argv)
    try:
        poses, speeds, start = read_bag(args.recording)
        stops = core.find_stops(speeds, min_stop=args.min_stop)
        if args.stops:
            print(core.list_stops(stops, start) or 'the car never stood still long enough')
            return 0
        if args.truth:
            marks = truth_marks(poses.get(TRUTH, []), stops)
        else:
            with open(args.marks, encoding='utf-8') as f:
                marks = core.read_marks(f.read())
        if args.other_way:
            marks = [marks[0], *reversed(marks[1:])]
        visits = core.match(marks, stops, start, args.laps)
    except (core.MarksError, OSError) as e:
        print(f'where: {e}', file=sys.stderr)
        return 2
    except RuntimeError as e:       # rosbag2_py's: no recording there
        print(f'where: {args.recording}: {e}', file=sys.stderr)
        return 2

    def scored(turn):
        return [core.score(name, poses.get(topic, []), visits, turn, poses.get(GLOBAL))
                for name, topic in WAYS]

    ways = scored(args.turn)
    other = scored('heading' if args.turn == 'fit' else 'fit')
    name = os.path.basename(os.path.normpath(args.recording))
    out = args.out or os.path.join(args.recording, 'where')
    os.makedirs(out, exist_ok=True)
    text = core.report(name, visits, ways, other, args.turn, start, 'where.svg')
    for file, what in (('report.md', text), ('where.svg', core.svg(visits, ways)),
                       ('where.json', json.dumps(core.as_json(name, visits, ways, args.turn,
                                                              start), indent=1) + '\n')):
        with open(os.path.join(out, file), 'w', encoding='utf-8') as f:
            f.write(what)
    print(text)
    print(f'written: {out}/report.md, where.json, where.svg')
    return 0


if __name__ == '__main__':
    sys.exit(main())
