"""The stand-stills in a drive, and the stop lines' (tools/stand_stills.py)."""

import math
import os

import pytest

from stand_stills import (at_stop_line, longest, stand_stills, StandStill,
                          stop_lines, StopLine)

ROAD_LANES = os.path.join(os.path.dirname(__file__), '..', '..', 'ros', 'sim',
                          'aav_sim_models', 'worlds', 'road.lanes.yaml')


def drive(*legs, dt=0.1):
    """
    Return a straight drive east, sampled every dt: legs of (samples, speed m/s).

    Samples (t, x, y, yaw, v); n still samples span (n - 1) dt.
    """
    out, t, x = [], 0.0, 0.0
    for n, v in legs:
        for _ in range(n):
            out.append((t, x, 0.0, 0.0, v))
            t, x = t + dt, x + v * dt
    return out


def test_standing_before_the_drive_starts_is_not_a_stand_still():
    spells = stand_stills(drive((50, 0.0), (50, 1.0)))
    assert spells == []


def test_each_spell_has_its_length_and_place():
    spells = stand_stills(drive((20, 1.0), (11, 0.0), (20, 1.0), (31, 0.0)))
    assert [round(s.seconds, 6) for s in spells] == [1.0, 3.0]
    assert spells[0].x == pytest.approx(2.0)
    assert spells[1].x == pytest.approx(4.0)


def test_slow_is_not_still():
    assert stand_stills(drive((20, 1.0), (50, 0.05))) == []


def test_the_front_bumper_at_the_line_of_its_own_way():
    line = [StopLine(25.0, 0.0, 0.0)]
    # base_link 23.3 m, the bumper 1.7 m ahead: on the line.
    assert at_stop_line(StandStill(0.0, 3.0, 23.3, 0.27, 0.0), line, front=1.7)
    # 1.5 m short of it, or over it by as much: still at it (the planner's `near`).
    assert at_stop_line(StandStill(0.0, 3.0, 21.9, 0.0, 0.0), line, front=1.7)
    assert at_stop_line(StandStill(0.0, 3.0, 24.7, 0.0, 0.0), line, front=1.7)
    # By the box, 11 m short: not at it.
    assert not at_stop_line(StandStill(0.0, 3.0, 12.2, -2.5, 0.0), line, front=1.7)
    # Facing the other way: the other way's traffic doesn't stop there.
    assert not at_stop_line(StandStill(0.0, 3.0, 26.7, 0.0, math.pi), line, front=1.7)
    # Beside the road, past off_path.
    assert not at_stop_line(StandStill(0.0, 3.0, 23.3, 5.0, 0.0), line, front=1.7)
    assert not at_stop_line(StandStill(0.0, 3.0, 23.3, 0.0, 0.0), [], front=1.7)


def test_the_stop_lines_dwell_is_not_a_hesitation():
    # A 0.6 s pause by the box (base_link 12 m), then 3 s at the line (bumper on 25 m):
    # 1 s past the line's 2 s dwell.
    track = drive((120, 1.0), (7, 0.0), (113, 1.0), (31, 0.0), (20, 1.0))
    other, at_line = longest(track, [StopLine(25.0, 0.0, 0.0)], front=1.7)
    assert other == pytest.approx(1.0)
    assert at_line == pytest.approx(3.0)
    track = drive((120, 1.0), (13, 0.0), (113, 1.0), (31, 0.0), (20, 1.0))
    assert longest(track, [StopLine(25.0, 0.0, 0.0)], front=1.7)[0] == pytest.approx(1.2)
    # With no stop lines every stand-still counts, as stood_still did.
    assert longest(track) == (pytest.approx(3.0), 0.0)


def test_a_stand_still_away_from_the_line_counts_whole():
    track = drive((50, 1.0), (101, 0.0), (50, 1.0))
    other, at_line = longest(track, [StopLine(25.0, 0.0, 0.0)], front=1.7)
    assert other == pytest.approx(10.0) and at_line == 0.0


def test_a_car_held_long_at_the_line_is_caught():
    # 10 s at the line (bumper on 25 m): 8 s past its dwell.
    track = drive((233, 1.0), (101, 0.0), (20, 1.0))
    other, at_line = longest(track, [StopLine(25.0, 0.0, 0.0)], front=1.7)
    assert other == pytest.approx(8.0) and at_line == pytest.approx(10.0)


def test_the_road_worlds_stop_line():
    yaml = pytest.importorskip('yaml')
    with open(ROAD_LANES) as f:
        lines = stop_lines(yaml.safe_load(f))
    assert lines == [StopLine(25.0, 0.0, 0.0)]
    assert stop_lines({}) == [] and stop_lines(None) == []
