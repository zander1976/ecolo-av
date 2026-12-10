"""tools/courses.py: the course file, what it refuses, and the score of a drive."""

import math
from pathlib import Path
import sys

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools'))
sys.path.insert(0, str(ROOT / 'ros/bringup/aav_description'))
import course_run  # noqa: E402, I100
import courses  # noqa: E402, I100

CAR = (-0.4, 1.7, -0.5, 0.5)    # rear, front, right, left: a round-numbered car
S = yaml.safe_load((courses.FOLDER / 's-course.yaml').read_text())


def changed(tmp_path, **what):
    """Write the S-course with these keys changed; return the file."""
    path = tmp_path / 'mine.yaml'
    path.write_text(yaml.safe_dump({**S, **what}))
    return path


def along(course, points, step=0.1):
    """Return poses along straight lines between a course's points, 1 m/s, facing along."""
    poses, t = [], 0.0
    for (ax, ay), (bx, by) in zip(points, points[1:]):
        yaw, long = math.atan2(by - ay, bx - ax), math.hypot(bx - ax, by - ay)
        for i in range(int(long / step) + 1):
            s = i * step
            p = course.corner.put(ax + s * math.cos(yaw), ay + s * math.sin(yaw), yaw)
            poses.append((t + s, p.x, p.y, p.yaw))
        t += long
    return poses


# Round the S through every gate, clear of every cone.
ROUND = [(5, 6), (52, 6), (52, 18), (8, 18), (8, 30), (50, 30)]


@pytest.fixture
def course():
    return courses.load('s-course', outline=CAR)


def test_every_course_in_the_folder_can_be_driven():
    assert 's-course' in courses.names()
    for name in courses.names():
        assert courses.load(name).name == name


def test_a_place_in_the_course_lands_on_the_lot(course):
    lot = courses.lots()[course.lot]
    assert courses.inside((course.start.x, course.start.y), lot)
    assert all(courses.inside(cone, lot) for cone in course.cones)
    ahead, side = course.corner.seen(course.start.x, course.start.y)
    assert (ahead, side) == pytest.approx((5.0, 6.0))
    assert len(course.goals()) == len(S['gates'])


def test_the_lots_outlines_are_openstreetmaps():
    path = ROOT / 'maps/carla/carleton.osm'
    if not path.is_file():
        pytest.skip('no maps/carla/carleton.osm on this computer')
    text = path.read_text()
    for name, lot in yaml.safe_load(courses.LOTS.read_text())['lots'].items():
        way = text.split(f'<way id="{lot["osm_way"]}"', 1)[1].split('</way>', 1)[0]
        assert f'v="{name}"' in way
        assert way.count('<nd ') == len(lot['outline']) + 1   # closed: the first again


@pytest.mark.parametrize('what, why', [
    ({'lot': 'P99'}, 'no lot P99'),
    ({'corner': {'x': 0, 'y': 0, 'deg': 0}}, 'not all inside lot P5'),
    ({'speed': 9.0}, 'speed 9 m/s'),
    ({'speed': 0}, 'speed 0 m/s'),
    ({'gates': []}, 'no gates'),
    ({'start': {'x': 0, 'y': 6, 'deg': 0}}, 'the start: the car there is not all inside'),
    ({'cones': [[28, 6]]}, 'the first straight: a cone 0.00 m from the car'),
    ({'cones': [[70, 6]]}, 'cone 1 is outside the area'),
    ({'gates': [{'x': 28, 'y': 6, 'deg': 0, 'width': 1.2}]}, 'too narrow for the car'),
    ({'area': None}, 'not a course'),
])
def test_a_bad_course_is_refused_with_the_reason(tmp_path, what, why):
    with pytest.raises(courses.BadCourse, match=why):
        courses.load(changed(tmp_path, **what), outline=CAR)


def test_an_unknown_course_names_the_ones_there_are():
    with pytest.raises(courses.BadCourse, match='s-course'):
        courses.load('no-such-course')


def test_an_edge_that_leaves_a_bent_lot_is_outside():
    bent = [(0, 0), (10, 0), (10, 10), (6, 10), (6, 4), (4, 4), (4, 10), (0, 10)]
    assert courses.within([(1, 1), (9, 1), (9, 3), (1, 3)], bent)
    # Every corner inside, but the top edge crosses the notch.
    assert not courses.within([(1, 1), (9, 1), (9, 8), (1, 8)], bent)


def test_round_the_s_passes(course):
    score = courses.score(course, along(course, ROUND), arrived=True, outline=CAR)
    assert score.ok, score.answers()
    assert score.passed == sorted(score.passed)
    assert score.metres == pytest.approx(157, abs=1)
    assert 4.0 < score.closest < 5.5
    assert score.off_end == pytest.approx((0.0, 0.0), abs=0.01)


def test_a_drive_that_stops_early_fails_only_the_gates_and_the_end(course):
    score = courses.score(course, along(course, ROUND[:3]), arrived=False, outline=CAR)
    assert [ok for _, ok, _ in score.answers()] == [False, True, True, False]
    assert len(score.passed) == 2


def test_a_short_cut_misses_the_gates_after_it(course):
    # From the first turn straight to the end: two gates are never crossed.
    points = [(5, 6), (52, 6), (52, 30), (50, 30)]
    score = courses.score(course, along(course, points), arrived=True, outline=CAR)
    assert len(score.passed) == 2 and not score.ok


def test_a_gate_crossed_the_wrong_way_does_not_count(course):
    back = along(course, [(30, 6), (6, 6)])
    assert courses.score(course, back, arrived=False, outline=CAR).passed == []


def test_the_cars_corner_touches_a_cone_though_its_middle_is_clear(course):
    # 0.6 m beside the row's middles: the side (0.5 m) is inside a cone's edge (0.15 m).
    score = courses.score(course, along(course, [(5, 11.4), (45, 11.4)]), False, CAR)
    assert score.touched == [1, 2, 3, 4, 5, 6] and not score.ok
    # ... and 0.8 m beside them it is not.
    score = courses.score(course, along(course, [(5, 11.2), (45, 11.2)]), False, CAR)
    assert score.touched == [] and score.closest == pytest.approx(0.15, abs=0.01)


def test_leaving_the_area_fails(course):
    score = courses.score(course, along(course, [(5, 6), (59, 6)]), False, CAR)
    assert score.left_area


def test_no_poses_is_no_pass(course):
    score = courses.score(course, [], arrived=False, outline=CAR)
    assert not score.ok and math.isinf(score.closest)


def test_a_cone_in_the_way_is_scored_too(course):
    more = course_run.with_cones(course, [course_run.in_the_way(course)])
    score = courses.score(more, along(course, ROUND), arrived=True, outline=CAR)
    assert score.touched == [13] and not score.ok


def test_the_fence_leaves_no_room_for_the_car(course):
    own = [course.corner.seen(x, y) for x, y in course_run.fence(course)]
    ys = [0.0] + [y for _, y in own] + [course.area[1]]
    assert max(b - a for a, b in zip(ys, ys[1:])) < 1.0      # the car is 1 m wide
    fenced = course_run.with_cones(course, course_run.fence(course))
    assert courses.score(fenced, along(course, ROUND), True, CAR).touched


def test_the_run_keeps_its_result_and_its_picture(course, tmp_path):
    poses = along(course, ROUND)
    score = courses.score(course, poses, arrived=True, outline=CAR)
    kept = course_run.result(course, score, 'mppi_lag', '')
    assert kept['passed'] and kept['where'] == 'simulator' and len(kept['gates_at_s']) == 5
    assert yaml.safe_load(yaml.safe_dump(kept)) == kept
    course_run.picture(course, poses, score, tmp_path / 'path.png')
    assert (tmp_path / 'path.png').stat().st_size > 5000
