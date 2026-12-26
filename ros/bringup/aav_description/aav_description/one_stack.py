"""
One stack on a computer: a second launch of the same part is refused. No ROS imports.

The boot service (aav-car) starts the car; then somebody starts it again by hand: two muxes,
two bridges on one serial port, two of everything (the audit of 23 Dec, 5.3). The output mux
latches when it hears the second one; this says no before anything starts, and says why.

Each driving part a launch starts holds a lock file for as long as the launch lives (flock:
the kernel lets go when it ends, however it ends). Parts, not whole launches: a laptop may
run the Orin's parts and the dash's in two terminals. By domain: a simulator beside the car
isn't the car. Two computers: the output mux's own check.
"""

import fcntl
import os
import sys
import tempfile
from typing import IO, List, Optional, Sequence

# The parts that decide, command or say where the car is: never twice.
PARTS = ('mux', 'ego', 'teleop', 'localization', 'navigation', 'spine', 'legacy_uart')


class AlreadyRuns(RuntimeError):
    """A part of this launch already runs on this computer."""


def claim(parts: Sequence[str], domain: int, what: str = '',
          folder: Optional[str] = None) -> List[IO[str]]:
    """
    Hold each of `parts` that is in PARTS; return the open files (keep them: they hold it).

    `what`: said to whoever is refused later. AlreadyRuns: one of them is held.
    """
    folder = folder or tempfile.gettempdir()
    what = what or ' '.join(os.path.basename(a) for a in sys.argv[:4])
    held: List[IO[str]] = []
    for part in (p for p in PARTS if p in parts):
        path = os.path.join(folder, f'aav-{part}-domain-{domain}.lock')
        # Anybody on this computer may hold it next: the file outlives its first owner.
        fd = os.open(path, os.O_RDWR | os.O_CREAT, 0o666)
        lock = os.fdopen(fd, 'r+')
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            who = lock.read().strip() or 'another launch'
            lock.close()
            for h in held:
                h.close()
            raise AlreadyRuns(
                f'{part} already runs on this computer, domain {domain} ({who}). One stack '
                'at a time: stop that one first. The one from boot: systemctl --user stop '
                'aav-car') from None
        held.append(lock)
        lock.seek(0)
        lock.truncate()
        lock.write(f'pid {os.getpid()}: {what}\n')
        lock.flush()
    return held
