"""tools/go_there.py: the place on the map, and the words it takes. No ROS."""

import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import go_there  # noqa: E402, I100


def test_ahead_and_left_are_the_cars():
    # The car at (10, 20) facing north: ahead is +y, left is -x.
    args = go_there.parse(['--ahead', '30', '--left', '5'])
    x, y, yaw = go_there.place((10.0, 20.0, math.pi / 2), args)
    assert (x, y) == pytest.approx((5.0, 50.0))
    assert yaw == pytest.approx(math.atan2(30, -5))


def test_a_place_on_the_map_is_kept():
    args = go_there.parse(['--x', '1', '--y', '-2'])
    assert go_there.place((0.0, 0.0, 1.0), args)[:2] == (1.0, -2.0)


@pytest.mark.parametrize('words', [[], ['--x', '1'], ['--ahead', '3', '--x', '1', '--y', '2'],
                                   ['--ahead', 'nan'], ['--ahead', 'far']])
def test_half_a_place_is_refused(words):
    with pytest.raises(SystemExit):
        go_there.parse(words)
