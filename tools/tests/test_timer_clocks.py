"""
A Rust node's timers never follow the car's wall clock.

The wall clock can jump back (chrony, a GPS fix, a person setting the date), and a timer on
it stays silent until the time comes round again. On 28 Dec a 20 s jump left the bridge
silent for 20 s, the ESP32 holding its last throttle. `car_time` (aav_watch's `car-timer`)
is the steady clock, or the simulator's with use_sim_time; a bare `Duration` is steady in
rclrs 0.8 but the node's clock in the next release (their #735), so it is refused too.
"""

from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[2]
CREATES = re.compile(r'\.create_timer_(?:repeating|oneshot|inert)\(\s*([^|{]*)')
SAFE = re.compile(r'\.(car_time|steady_time)\(')


def timers():
    """Return (file, the timer's first arguments) for every rclrs timer in our nodes."""
    found = []
    for path in sorted(ROOT.glob('ros/**/*.rs')):
        if {'target', 'build', 'install'} & set(path.parts):
            continue
        code = re.sub(r'^\s*//.*$', '', path.read_text(), flags=re.M)
        for match in CREATES.finditer(code):
            found.append((path.relative_to(ROOT).as_posix(), match.group(1).strip()))
    return found


def test_every_timer_says_a_clock_that_cannot_jump():
    found = timers()
    assert len(found) > 50, 'the search no longer finds our timers'
    wrong = [f'{path}: {args[:60]!r}' for path, args in found
             if not SAFE.search(args)]
    assert not wrong, 'use .car_time(&node) or .steady_time():\n' + '\n'.join(wrong)
