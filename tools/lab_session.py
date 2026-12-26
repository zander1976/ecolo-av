#!/usr/bin/env python3
"""
A whole Lab session in Ravensim, through the web page, as a person would run it on stands.

The Lab's checklist (docs/car-day.md, the Lab), top to bottom, on the virtual car on its
stands (`on_stands:=true`), its steering slower than vehicle.yaml says (`actuators:=`, the
hidden numbers, as RUN ALL's) and its IMU the measured Yahboom's (`sensor_noise:=measured`):

| Step | Here |
|---|---|
| 1-3 | safety, sensors: ticked as a person would (no RC here); WHEELS IN THE AIR pressed |
| 4 | the room: RECORD 30 s twice, BAKE |
| 5 | the steering's ends: skipped (no Rust ESP32 uplink here), ticked so |
| 6-7 | ACCELERATE held 2.5 s, then at once BRAKE held 2 s; HOLD BRAKE 2 s |
| 8 | STEERING STEPS held to the end, three times; each recorded and fitted by the page |
| 9 | IMU STANDING STILL for `--minutes` (3), fitted against Betsi's |
| 10 | walkers: ticked as not done (no walker here) |
| 11 | Process: the page ticks it once both fits are in |

Prints the checklist, the IMU's verdict against Betsi's numbers, and the steering's lag
and dead time found against the hidden ones.

    pixi run lab-sim                         the session, the steering lag hidden at 0.25 s
    pixi run lab-sim --minutes 10 --hidden steer_lag=0.12,steer_dead_time=0.02
    pixi run lab-sim --launch level_body:=true body_springs:=true   Watch's IMU and body lines

Its own Ravensim on a free ROS domain (`--domain`, 172), this computer only (tools/ros.sh
--local), the web page on `--port` (8795); everything stopped by its process group. The
Lab's folder and the log go in ~/aav-tests/lab-sim/<time>/; the recordings in bags/.
Only the page's own buttons move the virtual car; nothing here reaches a real one.
"""

import argparse
import itertools
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
import urllib.request

from _source_tree import ROOT

HIDDEN = 'steer_lag=0.25,steer_dead_time=0.04'


def say(text):
    print(f'lab_sim ({time.strftime("%H:%M:%S")}): {text}', flush=True)


class Page:
    """The web page's API, as the browser uses it."""

    def __init__(self, port):
        self.base = f'http://127.0.0.1:{port}'

    def snapshot(self):
        try:
            with urllib.request.urlopen(self.base + '/api/snapshot', timeout=5) as r:
                return json.loads(r.read())
        except (OSError, ValueError):
            return None

    def post(self, path):
        # The page refuses a write with no Origin (23 Dec): name it, as a browser does.
        req = urllib.request.Request(self.base + path, method='POST', data=b'',
                                     headers={'Origin': self.base})
        try:
            with urllib.request.urlopen(req, timeout=5) as r:
                return r.status
        except OSError as e:
            return str(e)

    def lab(self, what):
        return self.post('/api/lab?do=' + what)

    def places(self, what):
        return self.post('/api/places?do=' + what)

    def hold(self, what, seconds):
        """Hold a Lab button: its heartbeat every 50 ms, then let go."""
        # Each press its own number, each beat one higher, as the page sends them (holds.rs).
        press, beats = f'session{time.time_ns()}', itertools.count(1)
        end = time.time() + seconds
        while time.time() < end:
            if self.lab(f'{what}&hold={press}&n={next(beats)}') != 200:
                say(f'   {what}: the page let go (a beat over 0.2 s late, or another page holds)')
                break
            time.sleep(0.05)
        self.lab(f'up&hold={press}')

    def wait(self, test, timeout, every=1.0):
        """Wait for test(snapshot) to be true; the last snapshot, or None on a timeout."""
        end = time.time() + timeout
        while time.time() < end:
            s = self.snapshot()
            if s is not None and test(s):
                return s
            time.sleep(every)
        return None


def lab_runs(s):
    return ((s or {}).get('places') or {}).get('lab_runs') or {}


def hidden_numbers(text):
    """`steer_lag=0.25,steer_dead_time=0.04` as a dict of floats."""
    out = {}
    for part in filter(None, text.split(',')):
        k, _, v = part.partition('=')
        out[k.strip()] = float(v)
    return out


def found_numbers(lines):
    """`steer_lag:` and `steer_dead_time:` from a fit's lines."""
    out = {}
    for line in lines:
        for key in ('steer_lag', 'steer_dead_time'):
            if line.startswith(key + ':'):
                out[key] = float(line.split(':')[1].split('#')[0])
    return out


def session(page, args, out):
    s = page.wait(lambda s: s.get('lab') and s.get('places') and any(
        r.get('name') == 'throttle' and r.get('health') == 'OK' for r in s.get('rows', [])),
        timeout=240, every=2)
    if s is None:
        sys.exit(f'the page never showed the Lab with a fresh throttle: {out / "sim.log"}')
    say('the page is up: the Lab, the Places pages, the throttle OK')
    page.lab('new_session')
    for step in ('safety', 'sensors'):
        page.lab(f'tick&step={step}&done=1')
    page.lab('tick&step=steering_ends&done=1')      # no Rust ESP32 uplink here: skipped
    page.lab('wheels_up')
    say('4: the room, two passes of 30 s, then BAKE')
    for n in (1, 2):
        page.lab('record')
        time.sleep(32)
        say(f'   pass {n}: {(page.snapshot() or {}).get("lab", {}).get("room_said")}')
    page.lab('bake')
    time.sleep(2)
    say(f'   {(page.snapshot() or {}).get("lab", {}).get("room_said")}')
    say('6-7: ACCELERATE 2.5 s, then BRAKE 2 s')
    page.hold('accelerate', 2.5)
    # BRAKE at once, while the wheels still turn: the brake's rise is in its trace.
    page.hold('brake', 2.0)
    time.sleep(4)
    page.hold('hold_brake', 2.0)
    time.sleep(4)
    trace = (page.snapshot() or {}).get('lab', {}).get('trace')
    keys = ('pedal', 'throttle_peak', 'brake_travel')
    say(f'   the last trace: {trace and {k: trace[k] for k in keys}}')
    for run in (1, 2, 3):
        before = len(lab_runs(page.snapshot()).get('steer', []))
        say(f'8: STEERING STEPS, run {run} of 3 (held 21 s)')
        page.hold('steer_steps', 21.0)
        s = page.wait(lambda s: len(lab_runs(s).get('steer', [])) > before, timeout=300, every=2)
        if s is None:
            sys.exit(f'run {run}: no fit came: {lab_runs(page.snapshot()).get("said")}')
        say(f'   {lab_runs(s)["steer"][-1]["verdict"]}')
        time.sleep(3)
    say(f'9: IMU STANDING STILL for {args.minutes} min')
    page.places(f'imu_still&minutes={args.minutes}')
    s = imu_still(page, args.minutes)
    if s is None:
        sys.exit(f'no IMU fit: {lab_runs(page.snapshot()).get("said")}')
    page.lab('tick&step=walkers&done=0')
    time.sleep(2)
    return page.snapshot()


def imu_still(page, minutes, every=20.0):
    """Wait for the IMU's fit, saying the time left every `every` s (the showcase's caption)."""
    start, said = time.time(), 0.0
    end = start + minutes * 60 * 3 + 600
    while time.time() < end:
        s = page.snapshot()
        if s is not None and lab_runs(s).get('imu') is not None:
            return s
        gone = time.time() - start
        if gone - said >= every:
            said = gone
            left = minutes * 60 - gone
            say(f'9: IMU STANDING STILL, {int(left) // 60}:{int(left) % 60:02d} left' if left > 0
                else '9: IMU STANDING STILL, done: the fit')
        time.sleep(5)
    return None


def report(s, args, out):
    runs = lab_runs(s)
    print('\n== The checklist ==')
    c = s['lab']['checklist']
    for r in c['rows']:
        t = r.get('tick') or {}
        mark = '✓' if t.get('done') else '☐'
        print(f' {r["n"]:>2} {mark} {r["title"]}: {t.get("by", "-")}, {t.get("note", "")}')
    print(f' {c["done"]} of {len(c["rows"])} done; saved in {c["file"]}')
    print("\n== The IMU standing still, against Betsi's ==")
    print('\n'.join(runs['imu']['lines']))
    print('\n== The steering steps ==')
    hidden = hidden_numbers(args.hidden)
    for o in runs['steer']:
        f = found_numbers(o['lines'])
        print(f' {o["bag"]}: lag {f.get("steer_lag")} s (hidden {hidden.get("steer_lag")}), '
              f'dead time {f.get("steer_dead_time")} s (hidden {hidden.get("steer_dead_time")})')
        print(f'   {o["verdict"]}')
    take = [ln for ln in runs['steer'][-1]['lines'] if ln.startswith('# to take it')]
    print('\n'.join(take))
    checklist = s.get('lab', {}).get('checklist')
    (out / 'session.json').write_text(json.dumps(checklist, indent=1) + '\n')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--minutes', type=int, default=3, help='the IMU standing still (3)')
    ap.add_argument('--hidden', default=HIDDEN, help=f"the car's own steering ({HIDDEN})")
    ap.add_argument('--domain', type=int, default=172)
    ap.add_argument('--port', type=int, default=8795)
    ap.add_argument('--launch', nargs='+', default=[], metavar='NAME:=VALUE',
                    help='more sim.launch.py arguments (the showcase: level_body:=true '
                         'body_springs:=true, for Watch)')
    args = ap.parse_args()
    if any(':=' not in a for a in args.launch):
        sys.exit('--launch: NAME:=VALUE')
    if not 0 < args.domain <= 232:
        sys.exit('--domain: 1 to 232')
    out = Path.home() / 'aav-tests' / 'lab-sim' / time.strftime('%Y-%m-%d_%H%M%S')
    (out / 'lab').mkdir(parents=True)
    env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain),
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    say(f'Ravensim on domain {args.domain}, on stands, steering {args.hidden}; in {out}')
    with (out / 'sim.log').open('w') as log:
        sim = subprocess.Popen(
            ['tools/ros.sh', '--local', 'ros2', 'launch', 'aav_bringup', 'sim.launch.py',
             'world:=road', 'obstacle:=true', 'cameras:=false', 'on_stands:=true',
             'things:=true', 'places:=true', f'lab:={out / "lab"}', 'web:=true',
             f'web_port:={args.port}', 'sensor_noise:=measured', f'actuators:={args.hidden}',
             *args.launch],
            cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        stopped = threading.Event()

        def stop(*_):
            if not stopped.is_set():
                stopped.set()
                try:
                    os.killpg(sim.pid, signal.SIGINT)
                    sim.wait(30)
                except (ProcessLookupError, subprocess.TimeoutExpired):
                    try:
                        os.killpg(sim.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
        signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))
        try:
            s = session(Page(args.port), args, out)
            report(s, args, out)
        finally:
            stop()
    return 0


if __name__ == '__main__':
    sys.exit(main())
