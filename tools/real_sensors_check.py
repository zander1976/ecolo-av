#!/usr/bin/env python3
"""
Check a real lidar and camera on a virtual car, without either: does it stop for me.

    pixi run real-sensors-check --person person.jpg --alone --sign sign.jpg

It starts the virtual car on the test road with lidar:=real cameras:=real, fed by a pretend
Velodyne (fake_vlp16.py: the stock driver reads its UDP packets as the real one's) and a
picture file as the camera. Each run, on this computer only:

  1. nobody there: the car sets off for its goal;
  2. a person steps in front of both: a thing named person, and the car stops for them;
     a stop sign, to the camera alone: the car stops for the sign, not for a thing;
     with --alone, the person to the camera alone too: one sensor is enough (TODO A68);
  3. the person stays: the car stays; they leave, or the sign's wait is over: it goes on;
  4. the lidar unplugged: the car stops.

With --approach 12, one run more: the person stands still 12 m from the camera, which alone
sees them. The picture grows as the car comes nearer, as theirs would: the car must slow
first, then stop short of them.

--person and --sign are pictures through a 1.5 rad lens, the thing in the middle. One run
for each given. The real sensors are tried by hand: docs/real-sensors.md.
"""

import argparse
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
VIEW = 2.0 * math.atan(320.0 / 343.0)     # rad: the virtual camera's own
PORT = 2369
STEP = 0.25     # m: how often --approach shows the picture from nearer


def start(cmd, log):
    """Start a command in its own process group, its words in `log`."""
    return subprocess.Popen(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                            start_new_session=True)


def stop(proc):
    """Stop a process group: Ctrl-C, then a kill."""
    for sig, wait in ((signal.SIGINT, 20), (signal.SIGTERM, 5), (signal.SIGKILL, 5)):
        try:
            os.killpg(proc.pid, sig)
            proc.wait(wait)
        except (ProcessLookupError, PermissionError):   # gone (a Mac says the second)
            return
        except subprocess.TimeoutExpired:
            continue


def film(picture, path, seconds=10, hz=10, scale=1.0):
    """
    Write the picture (None: grey) as a video with grain: a still one is a frozen camera.

    `scale` grows it about its middle, the horizon of a level camera: what stood at d m then
    stands at d / scale.
    """
    import cv2
    import numpy
    still = (numpy.full((360, 640, 3), 125, numpy.uint8) if picture is None
             else cv2.imread(os.path.abspath(picture)))
    if still is None:
        raise SystemExit(f'{picture}: not a picture')
    if scale != 1.0:
        h, w = still.shape[:2]
        grow = numpy.float32([[scale, 0.0, w / 2 * (1.0 - scale)],
                              [0.0, scale, h / 2 * (1.0 - scale)]])
        still = cv2.warpAffine(still, grow, (w, h), flags=cv2.INTER_AREA,
                               borderValue=(125, 125, 125))
    rng = numpy.random.default_rng(1)
    out = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*'MJPG'), hz, still.shape[1::-1])
    for _ in range(seconds * hz):
        grain = rng.normal(0.0, 4.0, still.shape)
        out.write(numpy.clip(still + grain, 0, 255).astype(numpy.uint8))
    out.release()
    return path


class Room:
    """The pretend lidar's room: empty, or somebody `ahead` m in front."""

    def __init__(self, log):
        self.log, self.proc = log, None
        self.show(None)

    def show(self, ahead):
        # Empty: a post too thin to hit, and the walls outside the box.
        self.close()
        post = ['--ahead', '20', '--width', '0.01'] if ahead is None else [
            '--ahead', str(ahead), '--width', '0.5']
        self.proc = start([sys.executable, 'tools/fake_vlp16.py', '--port', str(PORT),
                           '--ring', '9', *post], self.log)

    def close(self):
        if self.proc:
            stop(self.proc)


def show(probe, client, path):
    """Swap what the camera's driver plays (image_publisher takes a new file live)."""
    from rcl_interfaces.srv import SetParameters
    from rclpy.parameter import Parameter
    asked = client.call_async(SetParameters.Request(
        parameters=[Parameter('filename', value=path).to_parameter_msg()]))
    probe.spin_for(5.0, asked.done)
    return asked.done() and asked.result().results[0].successful


def run(name, picture, args, alone=False):
    """
    One run; return its results as (ok, words).

    A person: seen by both, so the lidar's thing gets the camera's name. A stop sign: by the
    camera alone, so nothing but the sign can be why the car stops.
    """
    from aav_interfaces.msg import Thing, Things
    from rcl_interfaces.srv import SetParameters
    import rclpy
    from sim_check import Probe
    from vision_msgs.msg import Detection2DArray
    sign = name == 'stop sign'
    both = not sign and not alone
    slug = name.replace(' ', '-') + ('-alone' if alone else '')
    film_of = {'empty': film(None, f'/tmp/real-sensors-{slug}-empty.avi'),
               'there': film(picture, f'/tmp/real-sensors-{slug}.avi')}
    results = []

    def say(ok, words):
        results.append((ok, words))
        print(f"  {'PASS' if ok else 'FAIL'}  {slug}: {words}", flush=True)

    with open(f'/tmp/real-sensors-{slug}.log', 'w') as log:
        room = Room(log)
        car = start(['ros2', 'launch', 'aav_bringup', 'sim.launch.py', 'setup:=car',
                     'world:=road', 'lidar:=real', 'cameras:=real',
                     'real_lidar_ip:=127.0.0.1', f'real_lidar_port:={PORT}',
                     f"real_camera:={film_of['empty']}",
                     f'real_camera_view:={VIEW:.4f}', *args.launch], log)
        rclpy.init()
        probe = Probe()
        seen, boxes = set(), set()
        probe.create_subscription(
            Things, '/world/things', lambda m: seen.update(
                t.named if t.named != Thing.UNKNOWN else t.kind for t in m.things), 10)
        probe.create_subscription(
            Detection2DArray, '/perception/detections', lambda m: boxes.update(
                r.hypothesis.class_id for d in m.detections for r in d.results), 10)
        driver = probe.create_client(SetParameters, '/real_camera_driver/set_parameters')

        def x():
            return probe.xy(probe.truth)[0]
        try:
            ready = probe.spin_for(120.0, lambda: probe.truth and probe.glob
                                   and probe.output_mux.startswith('OPEN'))
            say(ready, f"the car is ready (output mux {probe.output_mux or 'silent'})")
            if not ready:
                return results
            probe.spin_for(5.0)
            x0 = x()
            going = probe.go_to(x0 + args.goal, 0.0, 0.0)
            say(going is not None, f'a goal {args.goal:.0f} m ahead is taken')
            moved = probe.spin_for(40.0, lambda: x() - x0 > 4.0)
            say(moved, f'nobody there: it drives ({x() - x0:.1f} m, {probe.speed():.2f} m/s)')
            say(name not in boxes | seen, f'and sees no {name}: {sorted(boxes)}')
            seen.clear()
            boxes.clear()
            probe.behaviour.clear()
            say(show(probe, driver, film_of['there']), 'the camera shows it')
            if both:
                room.show(args.ahead)
            wall = time.monotonic()
            stopped = probe.spin_for(20.0, lambda: probe.speed() < 0.05)
            say(stopped, f'it stops ({time.monotonic() - wall:.1f} s, {probe.speed():.2f} m/s)')
            at = x()
            probe.spin_for(2.0)
            named = boxes if sign else seen
            say(name in named, f"its name from {'both' if both else 'the camera'}: "
                               f'{sorted(named)}')
            reasons = sorted({str(b[2]) for b in probe.behaviour})
            why = name.replace(' ', '_')
            say(not probe.lock and any(why in r for r in reasons),
                f'that is why it stands: {reasons}, sensors {probe.state}')
            if args.debug:
                print('   ', probe.behaviour[-1:])
            if not sign:
                probe.spin_for(8.0)
                say(abs(x() - at) < 0.3, f'they stay: it stays ({x() - at:+.2f} m in 10 s)')
                show(probe, driver, film_of['empty'])
                room.show(None)
            here = x()
            on = probe.spin_for(40.0, lambda: x() - here > 2.0)
            say(on, f"{'then' if sign else 'they leave:'} it goes on ({x() - here:.1f} m)")
            say(not probe.contacts, f'nothing touched ({probe.contacts[:2]})')
            if both:
                # The real lidar unplugged: the car must not drive on without it.
                room.close()
                stood = probe.spin_for(20.0, lambda: probe.speed() < 0.05 and probe.lock)
                say(stood, f'the lidar unplugged: it stops ({probe.state})')
        finally:
            probe.destroy_node()
            rclpy.shutdown()
            stop(car)
            room.close()
    return results


def approach(picture, args):
    """
    Drive at a person who stands still and only the camera sees; return (ok, words) each.

    The room stays empty for the lidar. The camera's picture is swapped every STEP m, for the
    one from there.
    """
    from aav_interfaces.msg import Things
    from rcl_interfaces.srv import SetParameters
    import rclpy
    from sim_check import Probe             # puts our packages on the path
    from aav_description import vehicle  # noqa: I100
    car_is = vehicle.load()
    body = car_is['vehicle']['body']
    camera_x = car_is['sensors']['camera_left_link']['xyz'][0]
    nose = body['length'] - body['rear_overhang'] - camera_x    # m, camera to bumper
    far = [args.approach - STEP * i for i in range(int((args.approach - 1.5) / STEP) + 1)]
    films = [film(picture, f'/tmp/real-sensors-approach-{i}.avi', scale=args.picture_at / d)
             for i, d in enumerate(far)]
    empty = film(None, '/tmp/real-sensors-approach-empty.avi')
    results = []

    def say(ok, words):
        results.append((ok, words))
        print(f"  {'PASS' if ok else 'FAIL'}  approach: {words}", flush=True)

    with open('/tmp/real-sensors-approach.log', 'w') as log:
        room = Room(log)
        car = start(['ros2', 'launch', 'aav_bringup', 'sim.launch.py', 'setup:=car',
                     'world:=road', 'lidar:=real', 'cameras:=real',
                     'real_lidar_ip:=127.0.0.1', f'real_lidar_port:={PORT}',
                     f'real_camera:={empty}', f'real_camera_view:={VIEW:.4f}',
                     *args.launch], log)
        rclpy.init()
        probe = Probe()
        first = []

        def heard(msg):
            people = ('person' in (t.named, t.kind) for t in msg.things)
            if not first and shown and any(people):
                first.append(left())
        shown = []
        probe.create_subscription(Things, '/world/things', heard, 10)
        driver = probe.create_client(SetParameters, '/real_camera_driver/set_parameters')
        stands = [0.0]

        def x():
            return probe.xy(probe.truth)[0]

        def left():
            """Return how far the person is from the camera (m)."""
            return stands[0] - x() - camera_x
        try:
            ready = probe.spin_for(120.0, lambda: probe.truth and probe.glob
                                   and probe.output_mux.startswith('OPEN'))
            say(ready, f"the car is ready (output mux {probe.output_mux or 'silent'})")
            if not ready:
                return results
            probe.spin_for(5.0)
            x0 = x()
            probe.go_to(x0 + args.goal, 0.0, 0.0)
            moved = probe.spin_for(40.0, lambda: x() - x0 > 4.0)
            cruise = probe.speed()
            say(moved, f'nobody there: it drives ({cruise:.2f} m/s)')
            probe.behaviour.clear()
            stands[0] = x() + camera_x + args.approach
            drove, wall, still = [], time.monotonic(), None
            while time.monotonic() - wall < 60.0:
                i = min(len(far) - 1, max(0, round((args.approach - left()) / STEP)))
                if shown[-1:] != [i]:
                    shown.append(i)
                    show(probe, driver, films[i])
                probe.spin_for(0.05)
                drove.append((left(), probe.speed()))
                if probe.speed() >= 0.05:
                    still = None
                elif still is None:
                    still = time.monotonic()
                elif time.monotonic() - still > 10.0:
                    break
            for d in range(int(args.approach), 0, -1):
                near = [v for at, v in drove if d - 0.5 <= at < d + 0.5]
                if near:
                    print(f'        {d:2d} m away: {min(near):.2f} to {max(near):.2f} m/s')
            say(bool(first), 'the car lists them '
                + (f'{first[0]:.1f} m from the camera' if first else ': never'))
            gap = left() - nose
            say(still is not None and gap > 0.5,
                f'it stops, and stays 10 s: {gap:.1f} m from its bumper to them')
            slow = [at for at, v in drove if v < 0.75 * cruise]
            say(bool(slow) and slow[0] - left() > 0.5,
                'it slows first: under three quarters of its speed '
                + (f'{slow[0] - left():.1f} m before it stands' if slow else ': never'))
            reasons = sorted({str(b[2]) for b in probe.behaviour})
            say(not probe.lock and any('person' in r for r in reasons),
                f'that is why it stands: {reasons}, sensors {probe.state}')
            show(probe, driver, empty)
            here = x()
            on = probe.spin_for(40.0, lambda: x() - here > 2.0)
            say(on, f'they leave: it goes on ({x() - here:.1f} m)')
        finally:
            probe.destroy_node()
            rclpy.shutdown()
            stop(car)
            room.close()
            for path in films:
                os.remove(path)
    return results


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--person', help='a picture with a person in the middle')
    ap.add_argument('--alone', action='store_true',
                    help='with --person: once more, to the camera alone')
    ap.add_argument('--approach', type=float, default=0.0, metavar='M',
                    help='with --person: they stand still M m from the camera, seen by it alone')
    ap.add_argument('--picture-at', type=float, default=5.0,
                    help='m: how far off the person in the picture is, for --approach')
    ap.add_argument('--sign', help='a picture with a stop sign in the middle')
    ap.add_argument('--ahead', type=float, default=2.8,
                    help='m ahead of the lidar: 1.6 m from the bumper')
    ap.add_argument('--goal', type=float, default=40.0, help='m ahead: where it drives')
    ap.add_argument('--debug', action='store_true', help='say more')
    ap.add_argument('launch', nargs='*', help='name:=value for sim.launch.py')
    args = ap.parse_args()
    runs = [(n, p, alone) for n, p, alone in (
        ('person', args.person, False),
        ('person', args.person if args.alone else '', True),
        ('stop sign', args.sign, False)) if p]
    if not runs:
        ap.error('give --person or --sign (or both)')
    results = [r for name, picture, alone in runs for r in run(name, picture, args, alone)]
    if args.person and args.approach:
        results += approach(args.person, args)
    failed = [w for ok, w in results if not ok]
    print(f'{len(results) - len(failed)} passed, {len(failed)} failed')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
