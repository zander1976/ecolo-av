"""The tight-turn check's maths (tools/tight_turn.py, sim_check.py --tight-turn)."""

import math
import os

from aav_description import vehicle
import pytest
from tight_turn import (files_body, judge, path_curvature, ROOT, TURN_CURVATURE,
                        TURN_SPEED, turn_speed)


VEHICLE = os.path.join(ROOT, 'ros', 'bringup', 'aav_description', 'config', 'vehicle.yaml')


def circle(speed, curvature, seconds=10.0, rate=50.0, start_speed=None):
    """Return a truth track on a circle: (t, x, y, yaw, v); the speed ramps from start_speed."""
    out, x, y, yaw = [], 0.0, 0.0, 0.0
    for i in range(int(seconds * rate)):
        t = i / rate
        v = speed if start_speed is None else min(speed, start_speed + t)
        out.append((t, x, y, yaw, v))
        x += v * math.cos(yaw) / rate
        y += v * math.sin(yaw) / rate
        turned = yaw + v * curvature / rate
        yaw = math.atan2(math.sin(turned), math.cos(turned))
    return out


def test_the_files_turn_speed_is_under_what_the_check_asks():
    # Otherwise ego never needs to slow the car and the check tests nothing.
    speed = turn_speed(files_body())
    assert 1.0 < speed < TURN_SPEED
    # v^2 k is the sideways limit, by construction.
    assert speed ** 2 * TURN_CURVATURE == pytest.approx(
        min(files_body().max_lateral_accel, files_body().tyre_grip * 9.81 / 2.0,
            9.81 * files_body().track / 2.0 / files_body().cg_height / 2.0))


def test_the_curve_is_inside_full_lock():
    v = vehicle.load(VEHICLE)['vehicle']
    assert 1.0 / TURN_CURVATURE > vehicle.min_turning_radius(v)


def test_path_curvature_reads_a_circle():
    assert path_curvature(circle(2.0, 0.3)) == pytest.approx(0.3, rel=1e-3)
    assert path_curvature(circle(2.0, -0.3)) == pytest.approx(-0.3, rel=1e-3)
    assert path_curvature(circle(0.0, 0.3)) is None


def test_a_car_held_at_the_turn_speed_passes():
    verdict = judge(circle(2.5, 0.3, start_speed=0.0), 2.5)
    assert verdict.ok is True
    assert 'steady 2.50 m/s' in verdict.detail and 'computed 2.50' in verdict.detail


def test_a_car_that_never_slowed_fails():
    assert judge(circle(3.0, 0.3, start_speed=0.0), 2.5).ok is False


def test_a_car_slowed_too_much_fails():
    assert judge(circle(2.0, 0.3, start_speed=0.0), 2.5).ok is False


def test_an_overshoot_past_the_band_fails_even_if_it_settles():
    track = circle(2.5, 0.3)
    track[10] = track[10][:4] + (2.8,)
    assert judge(track, 2.5).ok is False


def test_no_verdict_when_the_turn_allows_what_was_asked_or_too_few_samples():
    assert judge(circle(3.0, 0.3), 3.2).ok is None
    assert judge(circle(2.5, 0.3, seconds=0.2), 2.5).ok is None


def test_with_ego_s_commands_the_verdict_is_on_ego():
    track = circle(2.4, 0.3, start_speed=0.0)      # the simulated car runs under its command
    held = [(t, min(2.58, t)) for t, *_ in track]  # ego asks the turn's speed
    verdict = judge(track, 2.58, commands=held)
    assert verdict.ok is True
    assert 'ego asked 2.58 m/s' in verdict.detail and 'the car: steady 2.40' in verdict.detail
    assert judge(track, 2.58, commands=[(t, 3.0) for t, *_ in track]).ok is False
    assert judge(track, 2.58, commands=[]).ok is None
