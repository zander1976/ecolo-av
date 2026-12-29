#!/usr/bin/env python3
"""
Recording always on (TODO A63): the last minutes of the car, kept when a person says so.

car.launch.py starts it on the computer with the web page (the Orin). No ROS of its own:
it runs `tools/record.sh --rolling`, which writes a new file every minute, and deletes the
old ones. It only listens to the car.

    bags/.rolling/
      status.json      what it does now, twice a second (the page's KEEP card reads it)
      settings.json    what a person picked on the page: kept over a restart
      asks/            the page's presses, one JSON file each
      <start>/         a recorder's files, a minute each, and about.yaml: the commit, the
                       computer, the launch and its arguments
    bags/<time>_kept-<place>/   KEEP: the last minutes, never deleted by this

| Rule | |
|---|---|
| How much | the last `minutes`, and never more than MAX_GB |
| The disk | under FLOOR free: the oldest go, then it pauses, before REC's own 20 GB floor |
| KEEP | hard links: no second copy. It waits for the minute being written to end |
| Light | every topic a drive records but the lidar's cloud and the pictures |
| `lidar` | those too, about 9 MB/s: then MAX_GB is about 7 minutes |
| A real recording runs | light goes on beside it; `lidar` drops to light meanwhile |

No new names: `pixi run car` starts it; the page changes it.
"""

import argparse
import datetime
import json
import os
from pathlib import Path
import re
import shutil
import signal
import socket
import subprocess
import sys
import time

GB = 1_000_000_000
MAX_GB = 4.0
FLOOR = 25 * GB          # above REC's 20 GB (record.rs FLOOR): this gives way first
AGAIN = 2 * GB           # free above the floor before a paused one starts again
WHATS = ('off', 'light', 'lidar')
MINUTES = (5, 15, 30, 60)
SPLIT = 60               # s a file (record.sh --rolling)
KEEP_WAIT = SPLIT + 20   # s at most for the minute being written to end
LOOK = 0.5               # s between looks
STAMP = '%Y-%m-%d_%H%M%S'


def settings_of(said, default):
    """Return (what, minutes) from a settings mapping, each one checked."""
    said = said if isinstance(said, dict) else {}
    what, minutes = said.get('what'), said.get('minutes')
    return (what if what in WHATS else default[0],
            minutes if minutes in MINUTES else default[1])


def to_delete(files, now, minutes, max_bytes, free, floor=FLOOR, writing=None):
    """
    Return the files to delete, oldest first; the one being written never.

    files: (path, bytes, when it was last written), any order.
    """
    files = sorted(files, key=lambda f: f[2])
    total = sum(f[1] for f in files)
    out = []
    for path, size, when in files:
        if path == writing:
            continue
        # One more minute than asked: the oldest is whole.
        if (now - when > (minutes + 1) * 60 or total > max_bytes
                or (free is not None and free < floor)):
            out.append(path)
            total -= size
            if free is not None:
                free += size
    return out


def to_keep(files, pressed, minutes):
    """Return the files with anything from the last `minutes` before `pressed`, in order."""
    return [f[0] for f in sorted(files, key=lambda f: f[2])
            if f[1] > 0 and f[2] >= pressed - minutes * 60]


def number(path):
    """Return a file's number in its recording: <start>_12.mcap is 12."""
    last = path.stem.rpartition('_')[2]
    return int(last) if last.isdigit() else -1


def may_run(free, running, floor=FLOOR):
    """Is there room? Unknown is no; a paused one waits for AGAIN more."""
    return free is not None and free >= floor + (0 if running else AGAIN)


def plain(text, most=80):
    """Return a person's words on one line."""
    return ' '.join(re.sub(r'[\x00-\x1f\x7f]', ' ', str(text)).split())[:most]


def commit_of(repo):
    """Return the commit that runs: git's, else the release folder's name (car_install.sh)."""
    said = subprocess.run(['git', '-C', str(repo), 'describe', '--always', '--dirty',
                           '--abbrev=12'], capture_output=True, text=True, check=False)
    if said.returncode == 0:
        return said.stdout.strip()
    parts = Path(repo).resolve().parts
    return parts[parts.index('releases') + 1] if 'releases' in parts[:-1] else 'unknown'


def others(folder):
    """Return True while a real recording runs: record.sh leaves its process number here."""
    for note in folder.glob('*'):
        if not note.name.isdigit():
            continue
        said = subprocess.run(['ps', '-o', 'command=', '-p', note.name],
                              capture_output=True, text=True, check=False).stdout
        print('SEE', note.name, repr(said), flush=True)
        if 'record' in said:
            return True
        note.unlink(missing_ok=True)
    return False


def write(path, data):
    """Write JSON whole or not at all: the page may be reading."""
    new = path.with_name(path.name + '.new')
    new.write_text(json.dumps(data))
    os.replace(new, path)


def read(path):
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return None


class Rolling:
    """The recorder, its files, and the presses."""

    def __init__(self, repo, default, about, command=None, bags=None):
        self.repo = Path(repo)
        self.bags = Path(bags) if bags else self.repo / 'bags'
        self.home = self.bags / '.rolling'
        self.asks = self.home / 'asks'
        self.asks.mkdir(parents=True, exist_ok=True)
        self.what, self.minutes = settings_of(read(self.home / 'settings.json'), default)
        self.about = about
        self.command = command or (lambda what, folder: [
            'tools/record.sh', '--rolling', what, str(folder)])
        self.proc = None
        self.doing = None          # what the recorder that runs records
        self.folder = None
        self.pending = []          # KEEPs waiting for their minute to end
        self.said = ''
        self.last = None
        self.failed = 0.0          # when a recorder last ended by itself

    def files(self):
        out = []
        for path in self.home.glob('*/*.mcap'):
            try:
                s = path.stat()
            except OSError:
                continue
            out.append((path, s.st_size, s.st_mtime))
        return out

    def free(self):
        try:
            return shutil.disk_usage(self.bags).free
        except OSError:
            return None

    # --- the recorder -------------------------------------------------------------------

    def start(self, what):
        stamp = datetime.datetime.now().strftime(STAMP)
        self.folder = self.home / stamp
        log = open(self.home / 'recorder.log', 'w')
        try:
            self.proc = subprocess.Popen(self.command(what, self.folder), cwd=self.repo,
                                         stdin=subprocess.DEVNULL, stdout=log,
                                         stderr=subprocess.STDOUT, start_new_session=True,
                                         # Started where Ctrl-C is ignored (a shell's &), it
                                         # would never close its file.
                                         preexec_fn=lambda: signal.signal(signal.SIGINT,
                                                                          signal.SIG_DFL))
        except OSError as e:
            self.said, self.failed = f'the recorder did not start: {e}', time.monotonic()
            return
        finally:
            log.close()
        self.doing = what
        print(f'rolling: {what}, the last {self.minutes} min, into {self.folder}', flush=True)

    def stop(self):
        """Ctrl-C to its group, as record.sh wants: the file is closed."""
        if self.proc is None:
            return
        try:
            os.killpg(self.proc.pid, signal.SIGINT)
            self.proc.wait(timeout=10)
        except (ProcessLookupError, PermissionError):
            pass
        except subprocess.TimeoutExpired:
            os.killpg(self.proc.pid, signal.SIGKILL)
            self.proc.wait()
        self.proc, self.doing = None, None

    def wanted(self, free):
        if self.what == 'off':
            return None
        if not may_run(free, self.proc is not None):
            self.said = 'paused: the disk is nearly full. Copy the bags off'
            return None
        if self.what == 'lidar' and others(self.bags / '.recording'):
            return 'light'
        return self.what

    # --- the page's presses -------------------------------------------------------------

    def press(self, ask, now):
        if ask.get('do') == 'set':
            self.what, self.minutes = settings_of(ask, (self.what, self.minutes))
            write(self.home / 'settings.json', {'what': self.what, 'minutes': self.minutes})
            self.said = ''
        elif ask.get('do') == 'keep':
            place = ask.get('place') if ask.get('place') in (
                'lab', 'hall', 'test_track', 'campus') else 'lab'
            self.pending.append({'pressed': now, 'place': place,
                                 'words': plain(ask.get('words', '')),
                                 'writing': self.newest()})
            self.said = 'keeping: it waits for this minute to end'

    def newest(self):
        files = [f for f in self.files() if self.folder and f[0].parent == self.folder]
        # By its number: the last one is written again as it closes, after this one opens.
        return max(files, key=lambda f: number(f[0]))[0] if files and self.proc else None

    def keep_ready(self, now):
        """Each KEEP whose minute has ended (a newer file is there, or its recorder ended)."""
        for ask in list(self.pending):
            over = (ask['writing'] is None or self.newest() != ask['writing']
                    or now - ask['pressed'] > KEEP_WAIT)
            if over:
                self.pending.remove(ask)
                self.keep(ask)

    def keep(self, ask):
        files = to_keep([f for f in self.files() if f[0] != self.newest()], ask['pressed'],
                        self.minutes)
        if not files:
            self.said = 'nothing to keep yet'
            return
        when = datetime.datetime.fromtimestamp(ask['pressed'])
        bag = self.bags / f'{when.strftime(STAMP)}_kept-{ask["place"].replace("_", "-")}'
        bag.mkdir(parents=True, exist_ok=True)
        for path in files:
            to = bag / f'{path.parent.name}-{path.name}'
            try:
                os.link(path, to)
            except FileExistsError:
                pass
            except OSError:          # a disk with no hard links
                shutil.copy2(path, to)
        self.index(bag)      # first: reindex takes a folder of bag files only
        for folder in {p.parent for p in files}:
            if (folder / 'about.yaml').exists():
                shutil.copy2(folder / 'about.yaml', bag / f'about-{folder.name}.yaml')
        first = min(p.stat().st_mtime for p in files) - SPLIT
        utc = datetime.datetime.fromtimestamp(first, datetime.timezone.utc)
        words = json.dumps(ask['words'] or 'KEEP')
        # As the record strip's own (record.rs recording_yaml), so ⑤ Process lists it.
        (bag / 'recording.yaml').write_text(
            '# Kept from the recording that is always on (tools/rolling_record.py).\n'
            f'place: {ask["place"]}\nstep: test\nstarted: "{utc:%Y-%m-%dT%H:%M:%SZ}"\n'
            f'seconds: {max(0.0, ask["pressed"] - first):.1f}\nstopped_by_person: true\n'
            f'marks:\n  - {{at: {max(0.0, ask["pressed"] - first):.1f}, text: {words}}}\n'
            'before: []\n')
        self.last = bag.name
        self.said = f'kept {bag.name}: {len(files)} files'
        print(f'rolling: {self.said}', flush=True)

    def index(self, bag):
        """Write its metadata.yaml, so ros2 bag play takes the folder."""
        said = subprocess.run(['ros2', 'bag', 'reindex', '-s', 'mcap', str(bag)],
                              capture_output=True, text=True, check=False)
        if said.returncode != 0:
            print(f'rolling: no metadata.yaml for {bag.name}: {said.stderr[-300:]}',
                  flush=True)

    # --- each look ----------------------------------------------------------------------

    def look(self):
        now, free = time.time(), self.free()
        for path in sorted(self.asks.glob('*.json')):
            ask = read(path)
            path.unlink(missing_ok=True)
            if isinstance(ask, dict):
                self.press(ask, now)
        if self.proc is not None and self.proc.poll() is not None:
            self.said = f'the recorder ended by itself ({self.proc.returncode}): again soon'
            self.proc, self.doing, self.failed = None, None, time.monotonic()
        want = self.wanted(free)
        if getattr(self, 'dbg', None) != (want, self.doing, self.what):
            self.dbg = (want, self.doing, self.what)
            print('LOOK want, doing, what', self.dbg, str(self.bags), sorted((self.bags / '.recording').glob('*')), flush=True)
        if want != self.doing:
            self.stop()
            # One that can't start (no ROS yet) isn't started twice a second.
            if want and (not self.failed or time.monotonic() - self.failed > 10):
                self.start(want)
        if self.folder and self.folder.is_dir() and not (self.folder / 'about.yaml').exists():
            (self.folder / 'about.yaml').write_text(self.about)
        self.keep_ready(now)
        # A KEEP that waits holds what it asked for.
        if not self.pending:
            for path in to_delete(self.files(), now, self.minutes, MAX_GB * GB, free,
                                  writing=self.newest()):
                path.unlink(missing_ok=True)
            for folder in self.home.glob('2*'):
                if folder != self.folder and not list(folder.glob('*.mcap')):
                    shutil.rmtree(folder, ignore_errors=True)
        self.status(now, free)

    def status(self, now, free):
        files = self.files()
        since = min((f[2] for f in files), default=now) - (SPLIT if files else 0)
        write(self.home / 'status.json', {
            'at': now, 'what': self.what, 'minutes': self.minutes, 'doing': self.doing,
            'have': round(max(0.0, min(now - since, self.minutes * 60))),
            'bytes': sum(f[1] for f in files), 'free': free, 'waiting': len(self.pending),
            'said': self.said, 'last': self.last})


def about_yaml(repo, launch, arguments):
    """Return about.yaml: enough to know which car, which code and which switches."""
    lines = [f'commit: {json.dumps(commit_of(repo))}',
             f'computer: {json.dumps(socket.gethostname())}',
             f'launch: {json.dumps(launch)}', 'arguments:']
    lines += [f'  {k}: {json.dumps(str(v))}' for k, v in sorted(arguments.items())]
    return '\n'.join(lines) + ('\n' if arguments else ' {}\n')


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    p.add_argument('--repo', default=str(Path(__file__).resolve().parent.parent))
    p.add_argument('--what', choices=WHATS, default='light')
    p.add_argument('--minutes', type=int, choices=MINUTES, default=30)
    p.add_argument('--launch', default='', help="the launch's name, for about.yaml")
    p.add_argument('--arguments', default='{}', help="the launch's arguments, as JSON")
    a = p.parse_args(argv)
    rolling = Rolling(a.repo, (a.what, a.minutes),
                      about_yaml(a.repo, a.launch, json.loads(a.arguments)))

    def end(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, end)
    try:
        while True:
            try:
                rolling.look()
            except OSError as e:     # a full disk, say: the car drives on without it
                print(f'rolling: {e}', flush=True)
            time.sleep(LOOK)
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        rolling.stop()
        for ask in rolling.pending:
            rolling.keep(ask)
        (rolling.home / 'status.json').unlink(missing_ok=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
