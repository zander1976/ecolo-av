#!/usr/bin/env python3
"""
The nightly driving scores: the same drives every night, one row a run, a graph of them all.

    pixi run nightly                  # s-course, s-course-walker, the parked car, 3x each
    pixi run nightly --runs 1         # once each
    pixi run nightly --tests parked-car
    pixi run nightly --graph          # only the graph again, from the rows there are
    pixi run nightly --no-extras      # the drives only: no benchmark, no weekly profile

After the drives (Ben, 21 Dec, R8 of the results website): the benchmarks every night
(`tools/benchmark.sh`, no ROS) and, on Sundays, the profile of the s-course
(`tools/profile_run.py`, the simulator); each adds its own run to the one store of results.

Scores, not gates (Ben, 19 Nov): it never fails a build, and it ends 0 whatever the drives
did (2 only when it could not start: a wrong test's name). Each run starts once the
computer's 1-minute load is under `--max-load` (6), one after the other, so the scores are
taken on a quiet computer; a run waits at most 30 min for that, then goes ahead, its load
written beside it.

| Test | Runs | Its score |
|---|---|---|
| `s-course` | `tools/course_run.py s-course` | gates, time, the closest cone |
| `s-course-walker` | `tools/course_run.py s-course-walker` | the same, a person crossing |
| `parked-car` | `tools/sim_check.py --parked-car-only` | named, the clearance, round it, its box |

Each runs as its own task does (`tools/ros.sh --local`: this computer only, a free ROS domain
of its own), in its own process group, stopped by that group if it overruns (20 min).
Into `--out` (~/aav-tests/nightly): `scores.csv` (a row a run, added to; columns:
`nightly_scores.py`), `scores.png` (the graph), and `<date>/` (each run's own folder and
print). Schedule it on a Mac with launchd: docs/nightly.md.
"""

import argparse
from dataclasses import asdict
import datetime
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

import nightly_scores as scores
import results
import results_import
import yaml

ROOT = Path(__file__).resolve().parent.parent
OUT = Path.home() / 'aav-tests' / 'nightly'
OVERRUN = 20 * 60           # s: a run longer than this is stopped
LOAD_WAIT = 30 * 60         # s: the longest wait for a quiet computer
SAMPLE = 5.0                # s between looks at the run's CPU and memory


def say(what):
    """Print one line, with the time."""
    print(f'nightly ({time.strftime("%H:%M:%S")}): {what}', flush=True)


def commit():
    """Return the commit checked out (short), `+` if the tree has changes."""
    def git(*args):
        return subprocess.run(['git', '-C', str(ROOT), *args], capture_output=True,
                              text=True).stdout.strip()
    head = git('rev-parse', '--short', 'HEAD') or 'unknown'
    return head + ('+' if git('status', '--porcelain', '--untracked-files=no') else '')


def wait_for_quiet(max_load):
    """Wait until the 1-minute load is under `max_load` (at most LOAD_WAIT); return it."""
    end = time.monotonic() + LOAD_WAIT
    load = os.getloadavg()[0]
    while load >= max_load and time.monotonic() < end:
        say(f'load {load:.1f}: waiting for under {max_load:g}')
        time.sleep(30.0)
        load = os.getloadavg()[0]
    return load


class Usage(threading.Thread):
    """Samples the CPU and memory of this workspace's programs while a run goes."""

    def __init__(self):
        super().__init__(daemon=True)
        self.stop, self.cpu, self.peak = threading.Event(), [], 0.0

    def run(self):
        while not self.stop.wait(SAMPLE):
            out = subprocess.run(['ps', '-Aww', '-o', '%cpu=,rss=,command='],
                                 capture_output=True, text=True).stdout
            cpu = mem = 0.0
            for line in out.splitlines():
                parts = line.split(None, 2)
                if len(parts) == 3 and str(ROOT) in parts[2] and 'nightly.py' not in parts[2]:
                    cpu += float(parts[0])
                    mem += float(parts[1]) / 1024.0
            if cpu or mem:
                self.cpu.append(cpu)
                self.peak = max(self.peak, mem)

    def numbers(self):
        """Return (mean % of a core, peak MB) as CSV text."""
        mean = sum(self.cpu) / len(self.cpu) if self.cpu else None
        return scores.number(mean, 0), scores.number(self.peak or None, 0)


def command(test, folder):
    """Return the run's command line (each as its own pixi task runs it)."""
    local = [str(ROOT / 'tools/ros.sh'), '--local', 'python3']
    if test == 'parked-car':
        return local + [str(ROOT / 'tools/sim_check.py'), '--parked-car-only']
    return local + [str(ROOT / 'tools/course_run.py'), test, '--out', str(folder)]


def one_run(test, n, night, max_load):
    """Make one run and return its Row."""
    load = wait_for_quiet(max_load)
    folder = night / f'{time.strftime("%H%M%S")}-{test}-{n}'
    folder.mkdir(parents=True, exist_ok=True)
    row = scores.Row(date=time.strftime('%Y-%m-%d %H:%M'), commit=commit(), test=test,
                     run=n, load=f'{load:.1f}')
    say(f'{test} run {n} (load {load:.1f})')
    usage = Usage()
    usage.start()
    began = time.monotonic()
    with (folder / 'print.log').open('w') as log:
        proc = subprocess.Popen(command(test, folder), cwd=ROOT, stdout=log,
                                stderr=subprocess.STDOUT, start_new_session=True)
        try:
            proc.wait(timeout=OVERRUN)
        except subprocess.TimeoutExpired:
            row.note = f'overran {OVERRUN // 60} min: stopped'
        finally:
            # Its own process group only: never another run's programs.
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=30)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
    usage.stop.set()
    row.wall_s = f'{time.monotonic() - began:.0f}'
    row.cpu_pct, row.mem_mb = usage.numbers()
    printed = (folder / 'print.log').read_text(errors='replace')
    if test == 'parked-car':
        row.passed, row.gates, row.closest_m, row.box_m, note = scores.from_parked(printed)
    else:
        result = folder / 'result.yaml'
        found = yaml.safe_load(result.read_text()) if result.exists() else None
        row.passed, row.gates, row.time_s, row.closest_m, note = scores.from_course(found)
    row.note = row.note or note
    return row


def extras(day):
    """Return [(name, command)] to run after the drives on `day` (Sundays: the profile too)."""
    out = [('benchmark', [str(ROOT / 'tools/benchmark.sh')])]
    if day.weekday() == 6:
        out.append(('profile', [str(ROOT / 'tools/ros.sh'), '--local', 'python3',
                                str(ROOT / 'tools/profile_run.py')]))
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.strip().split('\n\n')[0])
    parser.add_argument('--runs', type=int, default=3, help='runs of each test (3)')
    parser.add_argument('--tests', default=','.join(scores.TESTS),
                        help=f'which, by name ({",".join(scores.TESTS)})')
    parser.add_argument('--max-load', type=float, default=6.0,
                        help='start a run only under this 1-minute load (6)')
    parser.add_argument('--out', type=Path, default=OUT, help=f'the folder ({OUT})')
    parser.add_argument('--graph', action='store_true',
                        help='only draw the graph again from the rows there are')
    parser.add_argument('--no-extras', action='store_true',
                        help='no benchmark after the drives, no Sunday profile')
    args = parser.parse_args(argv)
    tests = [t for t in args.tests.split(',') if t]
    wrong = [t for t in tests if t not in scores.TESTS]
    if wrong:
        print(f'nightly: no test {", ".join(wrong)}: {", ".join(scores.TESTS)}',
              file=sys.stderr)
        return 2
    table, picture = args.out / 'scores.csv', args.out / 'scores.png'
    started = time.strftime('%Y-%m-%d %H:%M')
    if not args.graph:
        night = args.out / time.strftime('%Y-%m-%d')
        say(f'{len(tests)} tests x {args.runs}, on {commit()}; rows into {table}')
        try:
            for test in tests:
                for n in range(1, args.runs + 1):
                    row = one_run(test, n, night, args.max_load)
                    scores.append(table, row)
                    results.keep(results_import.nightly_record, asdict(row), night)
                    verdict = {'1': 'PASS', '0': 'FAIL'}.get(row.passed, 'no score')
                    say(f'{test} run {n}: {verdict} {row.gates} {row.note}')
            if not args.no_extras:
                for name, cmd in extras(datetime.date.today()):
                    wait_for_quiet(args.max_load)
                    say(f'{name}: {" ".join(cmd)}')
                    ended = subprocess.run(cmd, cwd=ROOT).returncode
                    say(f'{name}: ended {ended} (its runs are in the results store)')
        except KeyboardInterrupt:
            say('stopped: the rows so far are kept')
    rows = scores.read(table)
    if scores.draw(rows, picture):
        say(f'the graph: {picture}')
    for line in scores.summary(rows, started):
        print('  ' + line)
    return 0


if __name__ == '__main__':
    sys.exit(main())
