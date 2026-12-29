#!/usr/bin/env python3
"""
Where a person and the computer differed: a drive with ONLY TALKS on.

    pixi run measure would bags/<date>_<name> [--out DIR] [--json]

With ONLY TALKS on (the web page's Drive tab) a person drives, and navigation plans on as
if it drove: /drivers/nav/cmd_vel is what it would have done, /vehicle/odom what the car
did. This lists each moment the two differed for a second or more, so two people can look
at each one and say who was right. Writes would.md beside the bag (or in --out).

  it would have gone       it asked for speed, the car stood
  it would have stopped    it asked to stand, the car drove
  faster, slower           both moved, more than 0.3 m/s apart
  turned another way       the two turns over 0.15 rad/s apart

What it doesn't say: who was right. And the computer plans from where the person took the
car, not from where it would have been, so its plans look worse than they are.
"""

import argparse
from bisect import bisect_right
import json
import os
import sys
from typing import List, NamedTuple, Optional, Sequence, Tuple

STILL = 0.08        # m/s: slower than this is standing
SPEED_GAP = 0.3     # m/s apart
TURN_GAP = 0.15     # rad/s apart
LASTS = 1.0         # s: shorter is a reaction time, not a difference
JOIN = 1.0          # s: the same difference again this soon is the same moment
QUIET = 1.0         # s without the computer's command: it had nothing to say

NAV, WHEELS = '/drivers/nav/cmd_vel', '/vehicle/odom'
LOCAL, POSE = '/localization/odom/local', '/localization/odom/global'
TALKS = '/safety/hand/only_talks'

Sample = Tuple[float, float, float]     # s, m/s, rad/s


class Moment(NamedTuple):
    """One time the two differed."""

    start: float
    end: float
    what: str
    person: float       # m/s, the mean over it
    computer: float
    x: Optional[float]  # on the map, where it began
    y: Optional[float]


def differ(person: Tuple[float, float], computer: Tuple[float, float]) -> Optional[str]:
    """Return in what way these two (m/s, rad/s) differ, if they do."""
    (v, w), (cv, cw) = person, computer
    stands, would_stand = abs(v) < STILL, abs(cv) < STILL
    if stands and would_stand:
        return None
    if stands:
        return 'it would have gone'
    if would_stand:
        return 'it would have stopped'
    if abs(v - cv) > SPEED_GAP:
        return 'it would have gone faster' if abs(cv) > abs(v) else 'it would have gone slower'
    if abs(w - cw) > TURN_GAP:
        return 'it would have turned more to the ' + ('left' if cw > w else 'right')
    return None


def newest(samples: Sequence[Tuple], times: Sequence[float], t: float, age: float):
    """Return the newest sample at `t`, or None if it is older than `age`."""
    i = bisect_right(times, t) - 1
    return samples[i] if i >= 0 and t - times[i] <= age else None


def moments(drove: Sequence[Sample], would: Sequence[Sample],
            poses: Sequence[Tuple[float, float, float]] = (),
            talks: Sequence[Tuple[float, bool]] = ()) -> List[Moment]:
    """
    Return every difference of LASTS or more, in order.

    With `talks`, only while ONLY TALKS was on: otherwise the computer may be driving.
    """
    would_t, pose_t = [s[0] for s in would], [p[0] for p in poses]
    talk_t = [s[0] for s in talks]
    runs: List[list] = []       # [what, start, end, sum person, sum computer, count]
    for t, v, w in drove:
        said = newest(would, would_t, t, QUIET)
        if talks:
            on = newest(talks, talk_t, t, 2.0)
            if on is None or not on[1]:
                continue
        what = differ((v, w), said[1:]) if said else None
        if what is None:
            continue
        run = runs[-1] if runs else None
        if run and run[0] == what and t - run[2] <= JOIN:
            run[2:] = [t, run[3] + v, run[4] + said[1], run[5] + 1]
        else:
            runs.append([what, t, t, v, said[1], 1])
    found = []
    for what, start, end, person, computer, n in runs:
        if end - start < LASTS:
            continue
        at = newest(poses, pose_t, start, 1.0)
        found.append(Moment(start, end, what, person / n, computer / n,
                            at[1] if at else None, at[2] if at else None))
    return found


def compared(drove: Sequence[Sample], would: Sequence[Sample],
             talks: Sequence[Tuple[float, bool]] = ()) -> float:
    """Return for how many seconds both had something to say."""
    would_t, talk_t = [s[0] for s in would], [s[0] for s in talks]
    total, last = 0.0, None
    for t, _, _ in drove:
        on = not talks or bool((newest(talks, talk_t, t, 2.0) or (0, False))[1])
        both = on and newest(would, would_t, t, QUIET) is not None
        if both and last is not None and t - last < 1.0:
            total += t - last
        last = t if both else None
    return total


def report(name: str, found: Sequence[Moment], seconds: float, zero: float,
           switched: bool) -> str:
    """Return would.md's text."""
    apart = sum(m.end - m.start for m in found)
    lines = [f'# Where you and the computer differed: {name}', '',
             f'Compared for **{seconds:.0f} s**. They differed **{len(found)} times**, '
             f'{apart:.0f} s in all.', '']
    if not switched:
        lines += ['**ONLY TALKS was not recorded as on**: the computer may have been driving '
                  'for some of this.', '']
    lines += ['Two people look at each one (`pixi run play` the recording) and write who was '
              'right.', '',
              '| At | For | What | You | It | Where (map) | Who was right? |',
              '|---|---|---|---|---|---|---|']
    for m in found:
        where = f'{m.x:.1f}, {m.y:.1f}' if m.x is not None else 'not known'
        lines.append(f'| {m.start - zero:.0f} s | {m.end - m.start:.1f} s | {m.what} | '
                     f'{m.person:.1f} m/s | {m.computer:.1f} m/s | {where} | ____ |')
    lines += ['', 'It plans from where **you** took the car, so its plans can look worse than '
              'they are.', '']
    return '\n'.join(lines)


def read_bag(path):
    """Return what the car did, what it would have done, the poses, the switch, the start."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    # The local odometry has the gyro's turn rate; the wheels alone say only the speed.
    motion = LOCAL if LOCAL in types else WHEELS
    wanted = {NAV, motion, POSE, TALKS} & set(types)
    reader.set_filter(rosbag2_py.StorageFilter(topics=sorted(wanted)))
    classes = {t: get_message(types[t]) for t in wanted}
    drove, would, poses, talks, zero = [], [], [], [], None
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        msg, t = deserialize_message(data, classes[topic]), stamp * 1e-9
        zero = t if zero is None else zero
        if topic == NAV:
            would.append((t, msg.twist.linear.x, msg.twist.angular.z))
        elif topic == motion:
            drove.append((t, msg.twist.twist.linear.x, msg.twist.twist.angular.z))
        elif topic == POSE:
            poses.append((t, msg.pose.pose.position.x, msg.pose.pose.position.y))
        else:
            talks.append((t, bool(msg.data)))
    return drove, would, poses, talks, zero or 0.0


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('bag', help='a recording made with ONLY TALKS on')
    parser.add_argument('--out', help='the folder for would.md (default: the recording)')
    parser.add_argument('--json', action='store_true', help='print the moments as JSON too')
    args = parser.parse_args(argv)
    drove, would, poses, talks, zero = read_bag(args.bag)
    if not drove:
        sys.exit(f'{args.bag}: no {LOCAL} or {WHEELS}: what did the car do?')
    if not would:
        sys.exit(f'{args.bag}: no {NAV}: the computer never had a goal')
    found, seconds = moments(drove, would, poses, talks), compared(drove, would, talks)
    if seconds == 0:
        sys.exit(f'{args.bag}: ONLY TALKS and a goal were never on together')
    name = os.path.basename(os.path.normpath(args.bag))
    folder = args.out or (args.bag if os.path.isdir(args.bag) else os.path.dirname(args.bag))
    os.makedirs(folder or '.', exist_ok=True)
    text = report(name, found, seconds, zero, any(on for _, on in talks))
    path = os.path.join(folder, 'would.md')
    with open(path, 'w') as f:
        f.write(text)
    print(text)
    if args.json:
        print(json.dumps([m._asdict() for m in found]))
    print(f'wrote {path}')


if __name__ == '__main__':
    main()
