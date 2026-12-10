#!/usr/bin/env python3
"""
Drive a test course in the simulator and score it (docs/designs/2026-12-10_test-courses.md).

    pixi run course                     # the courses there are
    pixi run course s-course            # one virtual car drives it; the score
    pixi run course s-course --follower mpc_lag_rs
    pixi run course s-course --in-the-way   # one more cone, in the first straight's middle:
                                        # the car must go round it, and still pass
    pixi run course s-course --blocked  # a fence of cones right across the first straight:
                                        # this must NOT pass, or the score is worth nothing

It starts one virtual car (`virtual_cars.py`'s own command, on a free domain of 61-80, this
computer only) at the course's start, places the cones in its Ravensim, and sends the gates
to the navigator one at a time, each once the last is reached: the goals any drive gets. A
gate the navigator gives up on ends the run. Then the score (`courses.score`), from
Ravensim's truth. The car's locks and limits are as in every simulated drive; the course's
`speed` is the launch's sim_speed, and no course can ask for more than `courses.FASTEST`.

Never the real car: it refuses any domain outside 61-80.

The run's folder (`--out`, ~/aav-tests/courses/<time>-<name>): `truth.csv` (s, x, y, yaw),
`result.yaml` (the score), `path.png` (the drive from above), `course.log` (the car's).
Ends 0: passed, 1: not, 2: can't run.

Subscribes  /vehicle/sim/truth (nav_msgs/Odometry), and what `virtual_goal.GoalSender` does
Calls       /vehicle/sim/spawn_entity (simulation_interfaces/SpawnEntity),
            /navigate_to_pose (nav2_msgs/NavigateToPose, our navigator)
"""

import argparse
import csv
import dataclasses
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))

import courses  # noqa: E402
import virtual_cars  # noqa: E402
import yaml  # noqa: E402

ROOT = virtual_cars.ROOT
CONE = ROOT / 'ros/sim/aav_sim_models/models/cone/model.sdf'
RESULTS = Path.home() / 'aav-tests/courses'
START_TIME = 120.0    # s of wall time for the launch to start its nodes
CAN_NOT = 2           # the exit code: the run could not be made, so there is no score


def say(what):
    """Print one line, with the time."""
    print(f'course ({time.strftime("%H:%M:%S")}): {what}', flush=True)


def table(score):
    """Return the score as lines to read."""
    lines = [f'  {"PASS" if ok else "FAIL"}  {question:34s} {what}'
             for question, ok, what in score.answers()]
    closest = 'no cones' if math.isinf(score.closest) else f'{score.closest:.2f} m'
    if score.off_end is not None:
        past, left = score.off_end
        lines.append(f'        {"Stopped, from the last gate":34s} {abs(past):.2f} m '
                     f'{"past" if past > 0 else "short"}, {abs(left):.2f} m to the side')
    return lines + [f'        {"Closest to a cone":34s} {closest}',
                    f'        {"Time, distance":34s} {score.seconds:.0f} s, '
                    f'{score.metres:.0f} m']


def result(course, score, follower, why):
    """Return what result.yaml keeps."""
    return {
        'course': course.name, 'where': 'simulator', 'follower': follower,
        'passed': score.ok, 'why': why,
        'answers': [{'question': q, 'passed': ok, 'what': w} for q, ok, w in score.answers()],
        'gates_at_s': [round(t - score.began, 1) for t in score.passed],
        'closest_m': None if math.isinf(score.closest) else round(score.closest, 3),
        'off_end_m': None if score.off_end is None else [round(v, 3) for v in score.off_end],
        'seconds': round(score.seconds, 1), 'metres': round(score.metres, 1)}


def with_cones(course, more):
    """Return the course with more cones on it, scored as its own are."""
    return dataclasses.replace(course, cones=course.cones + tuple(more))


def in_the_way(course):
    """Return the place half way from the start to the first gate."""
    a, b = course.start, course.gates[0].pose
    return ((a.x + b.x) / 2, (a.y + b.y) / 2)


def fence(course, every=0.8):
    """Return cones right across the area there, too close together for the car."""
    ahead, _ = course.corner.seen(*in_the_way(course))
    wide = course.area[1]
    places = (course.corner.put(ahead, every / 2 + i * every) for i in range(int(wide / every)))
    return [(p.x, p.y) for p in places]


def picture(course, poses, score, path):
    """Draw the drive from above, in the course's own frame."""
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    own = [course.corner.seen(x, y) for _, x, y, _ in poses]
    long, wide = course.area
    fig, ax = plt.subplots(figsize=(10, 10 * wide / long + 1.2))
    ax.add_patch(plt.Rectangle((0, 0), long, wide, fill=False, ec='0.5', lw=1.5))
    for i, g in enumerate(course.gates, 1):
        x, y = course.corner.seen(g.pose.x, g.pose.y)
        yaw = g.pose.yaw - course.corner.yaw
        dx, dy = -math.sin(yaw) * g.width / 2, math.cos(yaw) * g.width / 2
        ax.plot([x - dx, x + dx], [y - dy, y + dy], color='0.6', lw=3)
        ax.annotate(str(i), (x + dx, y + dy), color='0.3', fontsize=12)
    for i, cone in enumerate(course.cones, 1):
        ax.plot(*course.corner.seen(*cone), marker='^', ms=9,
                color='#b5121b' if i in score.touched else '#f28c0d')
    if own:
        ax.plot([x for x, _ in own], [y for _, y in own], color='#1e6fe0', lw=2.5)
    ax.set(aspect='equal', xlim=(-1, long + 1), ylim=(-1, wide + 1), xlabel='m', ylabel='m',
           title=f'{course.name}: {"passed" if score.ok else "not passed"}')
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def drive(course, truth_file):
    """
    Place the cones and drive the gates, on this process's own ROS domain.

    Return (arrived, why not). Every true pose goes into `truth_file` from the first goal on.
    """
    from nav_msgs.msg import Odometry
    import rclpy
    from simulation_interfaces.srv import SpawnEntity
    import virtual_goal

    rclpy.init()
    node = virtual_goal.GoalSender(0)
    rows, on = [], [False]

    def truth(msg):
        if on[0]:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            rows.append((virtual_goal.seconds(msg.header.stamp), p.x, p.y,
                         2.0 * math.atan2(q.z, q.w)))

    node.create_subscription(Odometry, '/vehicle/sim/truth', truth, 50)
    spawn = node.create_client(SpawnEntity, '/vehicle/sim/spawn_entity')
    try:
        if not node.spin_until(spawn.service_is_ready, START_TIME):
            return None, 'the simulator never offered spawn_entity'
        for i, (x, y) in enumerate(course.cones, 1):
            request = SpawnEntity.Request(name=f'course_cone_{i}', uri=str(CONE))
            request.initial_pose.header.frame_id = 'map'
            request.initial_pose.pose.position.x = x
            request.initial_pose.pose.position.y = y
            request.initial_pose.pose.orientation.w = 1.0
            placed = spawn.call_async(request)
            if not node.spin_until(placed.done, 10.0) or placed.result().result.result != 1:
                return None, f'the simulator did not place cone {i}'
        say(f'{len(course.cones)} cones placed; waiting for the car')
        if virtual_goal.wait_ready(node) is not True:
            return None, 'the car never got ready'
        on[0] = True
        progress = virtual_goal.campus_routes.Progress()
        for at, x, y, yaw in course.goals():
            goal = virtual_goal.campus_routes.Waypoint(x, y, yaw, at)
            ok, why, took = virtual_goal.drive_leg(node, goal, progress)
            say(f'{"REACHED" if ok else "FAIL"} {at} after {took:.0f} s{"" if ok else ": " + why}')
            if not ok:
                return False, f'{at}: {why}'
        return True, ''
    finally:
        with open(truth_file, 'w', newline='') as f:
            out = csv.writer(f)
            out.writerow(('s', 'x', 'y', 'yaw'))
            out.writerows(rows)
        node.destroy_node()
        rclpy.try_shutdown()


def read_truth(path):
    """Return the poses `drive` kept: (s, x, y, yaw) each."""
    with open(path, newline='') as f:
        return [tuple(float(r[k]) for k in ('s', 'x', 'y', 'yaw')) for r in csv.DictReader(f)]


def run(course, follower, cameras, out):
    """Start the car, drive the course, stop the car; return (score or None, why not)."""
    from aav_io_mux.domains import free_domain
    template = virtual_cars.CAR_FILE.read_text()
    allowed = yaml.safe_load(template)['slots']['follower']['allowed']

    def free(domain):
        try:
            free_domain(domain, domain)
            return True
        except RuntimeError:
            return False

    domain, = virtual_cars.pick_domains(1, free)
    start = course.start
    car, = virtual_cars.plan([follower], [domain], allowed,
                             tours=[(('', 0), (start.x, start.y, start.yaw))])
    car_file, log = out / 'car.yaml', out / 'course.log'
    car_file.write_text(virtual_cars.car_file_text(template, car))
    say(f'{course.name} on lot {course.lot}: {car.name} on domain {domain}, its page '
        f'http://127.0.0.1:{car.web_port}; the run in {out}')
    os.environ['ROS_DOMAIN_ID'] = str(domain)
    with log.open('w') as f:
        launch = subprocess.Popen(
            virtual_cars.command(car, car_file, 'campus', cameras,
                                 [f'sim_speed:={course.speed}']),
            cwd=ROOT, start_new_session=True, stdout=f, stderr=subprocess.STDOUT)
    try:
        # A node on the domain before the launch's own check makes it refuse the domain.
        end = time.monotonic() + START_TIME
        while not virtual_cars.launched(log.read_text(errors='replace')):
            if launch.poll() is not None or time.monotonic() > end:
                return None, f'the car did not start: {log}'
            time.sleep(1.0)
        arrived, why = drive(course, out / 'truth.csv')
        if arrived is None:
            return None, why
        return courses.score(course, read_truth(out / 'truth.csv'), arrived), why
    finally:
        virtual_cars.stop([launch])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.strip().split('\n\n')[0])
    parser.add_argument('course', nargs='?', help='a course of tools/courses, or a file')
    parser.add_argument('--follower', default='mppi_lag', help='the car (mppi_lag)')
    parser.add_argument('--cameras', action='store_true', help='with the cameras (slower)')
    parser.add_argument('--in-the-way', action='store_true',
                        help='one more cone, half way to the first gate')
    parser.add_argument('--blocked', action='store_true',
                        help='a fence of cones across the area there: it must not pass')
    parser.add_argument('--out', type=Path, help="the run's folder")
    args = parser.parse_args(argv)
    if not args.course:
        for name in courses.names():
            c = courses.load(name)
            print(f'{name}: {c.about}, on lot {c.lot} ({len(c.gates)} gates, '
                  f'{len(c.cones)} cones, {c.speed:g} m/s at most)')
        return 0
    try:
        course = courses.load(args.course)
    except courses.BadCourse as e:
        print(f'course: {e}', file=sys.stderr)
        return CAN_NOT
    out = args.out or RESULTS / f'{time.strftime("%Y-%m-%d-%H%M%S")}-{course.name}'
    out.mkdir(parents=True, exist_ok=True)

    def interrupted(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupted)
    if args.in_the_way:
        course = with_cones(course, [in_the_way(course)])
    if args.blocked:
        course = with_cones(course, fence(course))
    try:
        score, why = run(course, args.follower, args.cameras, out)
    except KeyboardInterrupt:
        say('stopped: no score')
        return 130
    except (RuntimeError, ValueError) as e:
        score, why = None, str(e)
    if score is None:
        say(f'NO SCORE: {why}')
        return CAN_NOT
    (out / 'result.yaml').write_text(
        yaml.safe_dump(result(course, score, args.follower, why), sort_keys=False))
    picture(course, read_truth(out / 'truth.csv'), score, out / 'path.png')
    say(f'{course.name}: {"PASSED" if score.ok else "NOT PASSED"}{": " + why if why else ""}')
    print('\n'.join(table(score)))
    return 0 if score.ok else 1


if __name__ == '__main__':
    sys.exit(main())
