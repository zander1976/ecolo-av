"""
Every timer in our Rust nodes says which clock it runs on.

rclrs changed its default from the steady clock to the node's (ros2_rust #735, Nov 2026). A
timer that names no clock would have changed with it: a watchdog that waits on a paused
simulator's clock never fires.
"""

import pathlib
import re

ROOT = pathlib.Path(__file__).resolve().parents[2]
MADE = re.compile(r'create_timer(?:_repeating|_oneshot|_inert)?\(')
CLOCK = re.compile(r'\.(steady_time|car_time|node_time|system_time|clock)\(')


def timers(text):
    """Yield each timer's line number and its first argument's words."""
    for made in MADE.finditer(text):
        line = text[text.rfind('\n', 0, made.start()) + 1:made.start()]
        if line.lstrip().startswith('//'):
            continue
        yield text.count('\n', 0, made.start()) + 1, text[made.end():made.end() + 120]


def test_every_timer_names_its_clock():
    seen, bare = 0, []
    for path in sorted((ROOT / 'ros').rglob('*.rs')):
        if 'target' in path.parts:
            continue
        for line, words in timers(path.read_text(encoding='utf-8')):
            seen += 1
            if not CLOCK.search(words):
                bare.append(f'{path.relative_to(ROOT)}:{line}')
    assert seen > 40, 'the search found too few timers: has the call been renamed?'
    assert not bare, f'say which clock (.steady_time() or .car_time(node)): {bare}'


def test_a_bare_timer_is_caught():
    found = list(timers('let t = node.create_timer_repeating(period, move || {});'))
    assert len(found) == 1 and not CLOCK.search(found[0][1])
