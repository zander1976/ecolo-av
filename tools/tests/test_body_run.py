"""body_run.py's plans and verdicts (no ROS)."""

import math

import body_run
import pytest


def test_the_plan_runs_in_order_then_ends():
    plan = ((1.0, 0.5, 0.0), (2.0, 0.0, 1.0))
    assert body_run.plan_at(plan, 0.5) == (0.5, 0.0)
    assert body_run.plan_at(plan, 2.9) == (0.0, 1.0)
    assert body_run.plan_at(plan, 3.1) is None


def test_the_robot_plan_ends_standing_still():
    total = sum(length for length, _, _ in body_run.ROBOT_PLAN)
    assert body_run.plan_at(body_run.ROBOT_PLAN, total - 0.1) == (0.0, 0.0)


def test_a_drive_that_went_turned_and_stopped_passes():
    poses = [(t * 0.1, min(t, 40) * 0.1, 0.0, 0.0, min(t, 40) * math.pi / 80)
             for t in range(60)]
    passed, why = body_run.judge_robot(poses)
    assert passed, why


def test_a_robot_that_never_moved_fails():
    poses = [(t * 0.1, 0.0, 0.0, 0.0, 0.0) for t in range(60)]
    assert not body_run.judge_robot(poses)[0]
    assert body_run.judge_robot([])[1] == 'no truth heard'


def flight(top, end_x, end_z):
    up = [(t * 0.1, 0.0, 0.0, top * t / 30, 0.0) for t in range(31)]
    return up + [(3.1, end_x, 0.0, end_z, 0.0)]


def test_a_drone_that_rose_flew_and_landed_passes():
    passed, why = body_run.judge_drone(flight(3.0, 15.0, 0.0))
    assert passed, why
    assert body_run.landed_at_goal(flight(3.0, 15.0, 0.0))


def test_a_drone_too_low_or_short_or_still_up_fails():
    assert not body_run.judge_drone(flight(2.0, 15.0, 0.0))[0]
    assert not body_run.judge_drone(flight(3.0, 12.0, 0.0))[0]
    assert not body_run.judge_drone(flight(3.0, 15.0, 1.0))[0]
    assert not body_run.landed_at_goal(flight(3.0, 15.0, 1.0))


def landing(x, y, z=0.0, top=8.0):
    return [(0.0, 0.0, 0.0, 0.0, 0.0), (9.0, 11.0, 1.0, top, 0.0), (40.0, x, y, z, 0.7)]


def test_a_landing_on_the_marker_passes_and_wind_gets_more_room():
    passed, why = body_run.judge_landing(landing(10.1, 2.0), False)
    assert passed, why
    assert not body_run.judge_landing(landing(10.3, 2.0), False)[0]
    assert body_run.judge_landing(landing(10.3, 2.0), True)[0]


def test_a_landing_beside_it_still_up_or_never_flown_fails_and_says_why():
    assert not body_run.judge_landing(landing(11.0, 1.0), True)[0]
    passed, why = body_run.judge_landing(landing(10.0, 2.0, 12.0), False, 'no marker')
    assert not passed and 'no marker' in why
    assert not body_run.judge_landing(landing(10.0, 2.0, top=0.0), False)[0]


def test_the_wind_is_three_numbers():
    assert body_run.air('4,0,-1') == [4.0, 0.0, -1.0]
    for wrong in ('4', '4,0,nan', '99,0,0', 'a,b,c'):
        with pytest.raises(ValueError):
            body_run.air(wrong)


def test_the_mission_names_the_height_and_goal():
    assert body_run.MISSION.startswith('takeoff 3;')
    assert 'goto 15 0' in body_run.MISSION


ROVER_LINKS = {'base_link', 'left_wheel', 'right_wheel', 'caster', 'lidar_link', 'imu_link',
               'gps_link'}


def test_the_rovers_namespace_and_links_come_from_its_files():
    space, links = body_run.urdf_links(str(body_run.ROVER))
    assert space == 'rover_1'
    assert links == ROVER_LINKS


def test_a_robot_with_its_sensors_and_whole_tree_passes():
    below = {('base_link', link) for link in ROVER_LINKS if link != 'base_link'}
    frames = {('odom', 'base_link')} | below
    passed, why = body_run.judge_parts({'imu': 300, 'lidar': 30, 'frames': frames},
                                       ROVER_LINKS)
    assert passed, why
    assert why == 'IMU 300 readings, lidar 30 clouds, 7 of 7 links in its TF tree'


def test_a_robot_missing_a_sensor_or_a_link_fails_and_says_which():
    frames = {('odom', 'base_link'), ('base_link', 'lidar_link')}
    passed, why = body_run.judge_parts({'imu': 0, 'lidar': 30, 'frames': frames},
                                       ROVER_LINKS)
    assert not passed and 'IMU 0 readings' in why and 'missing caster' in why
    passed, why = body_run.judge_parts(
        {'imu': 1, 'lidar': 1, 'frames': {('base_link', link) for link in ROVER_LINKS}},
        ROVER_LINKS)
    assert not passed and why.endswith('no odom')
