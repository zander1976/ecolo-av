"""One stack on a computer: a second launch of the same part is refused (no ROS)."""

import subprocess
import sys

from aav_description import one_stack
import pytest


def test_the_same_part_twice_is_refused_and_says_who(tmp_path):
    held = one_stack.claim(['mux', 'web', 'ego'], 42, 'car orin', str(tmp_path))
    assert len(held) == 2                                   # the web page isn't a driving part
    with pytest.raises(one_stack.AlreadyRuns, match='ego already runs.*car orin.*aav-car'):
        one_stack.claim(['ego'], 42, 'by hand', str(tmp_path))
    # Another part, or another domain: fine.
    assert one_stack.claim(['legacy_uart'], 42, folder=str(tmp_path))
    assert one_stack.claim(['ego'], 61, folder=str(tmp_path))
    for h in held:
        h.close()
    assert one_stack.claim(['ego'], 42, folder=str(tmp_path))


def test_a_refused_launch_holds_nothing(tmp_path):
    ego = one_stack.claim(['ego'], 42, folder=str(tmp_path))
    with pytest.raises(one_stack.AlreadyRuns):
        one_stack.claim(['mux', 'ego'], 42, folder=str(tmp_path))
    assert one_stack.claim(['mux'], 42, folder=str(tmp_path)) and ego


def test_a_launch_that_was_killed_lets_go(tmp_path):
    code = ('import sys, time; from aav_description import one_stack; '
            f'h = one_stack.claim(["mux"], 42, "x", {str(tmp_path)!r}); '
            'print("held", flush=True); time.sleep(60)')
    other = subprocess.Popen([sys.executable, '-c', code], stdout=subprocess.PIPE, text=True)
    assert other.stdout.readline().strip() == 'held'
    with pytest.raises(one_stack.AlreadyRuns):
        one_stack.claim(['mux'], 42, folder=str(tmp_path))
    other.kill()
    other.wait()
    assert one_stack.claim(['mux'], 42, folder=str(tmp_path))
