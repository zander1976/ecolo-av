"""tools/campus_routes.py: the routes, each car's route and start, the tour, stuck, the numbers."""

import math

import campus_routes as cr
import pytest

FENCE = 600.0   # m: the campus's geofence round where a car starts (sim.launch.py)


def small(tmp_path, text):
    path = tmp_path / 'routes.yaml'
    path.write_text(text)
    return path


LOOP = """
routes:
  square:
    about: a test
    starts: [0, 2]
    waypoints:
      - {at: a, x: 0, y: 0, deg: 0}
      - {at: b, x: 10, y: 0, deg: 90}
      - {at: c, x: 10, y: 10, deg: 180}
      - {at: d, x: 0, y: 10, deg: -90}
  line:
    waypoints:
      - {at: e, x: 0, y: 0, deg: 0}
      - {at: f, x: 5, y: 0, deg: 180}
"""


def test_the_campus_routes_load_and_each_start_is_inside_the_fence():
    routes = cr.load()
    assert 2 <= len(routes) <= 4
    for route in routes.values():
        assert len(route.waypoints) >= 3, route.name
        for k in route.starts:
            sx, sy, _ = cr.start_pose(route, k)
            far = max(math.hypot(w.x - sx, w.y - sy) for w in route.waypoints)
            assert far < FENCE - 50, f'{route.name} from goal {k}: {far:.0f} m'
        # Goals far enough apart to be legs, not a stop in the middle of one.
        for a, b in zip(route.waypoints, route.waypoints[1:] + route.waypoints[:1]):
            assert math.hypot(a.x - b.x, a.y - b.y) > 40.0, (route.name, a.at, b.at)


def test_a_bad_routes_file_is_refused(tmp_path):
    with pytest.raises(ValueError, match='no routes'):
        cr.load(small(tmp_path, 'routes: {}\n'))
    with pytest.raises(ValueError, match='at least two'):
        cr.load(small(tmp_path, 'routes:\n  a:\n    waypoints:\n'
                                '      - {x: 0, y: 0, deg: 0}\n'))
    with pytest.raises(ValueError, match='each start'):
        cr.load(small(tmp_path, LOOP.replace('starts: [0, 2]', 'starts: [4]')))


def test_cars_take_the_routes_in_turn_each_next_on_a_route_at_its_next_start(tmp_path):
    routes = cr.load(small(tmp_path, LOOP))
    assert cr.assign(4, routes) == [('square', 0), ('line', 0), ('square', 2), ('line', 0)]
    assert cr.assign(2, routes, ['line']) == [('line', 0), ('line', 0)]
    with pytest.raises(ValueError, match='pick one of'):
        cr.assign(1, routes, ['nowhere'])
    x, y, yaw = cr.start_pose(routes['square'], 2)
    assert (x, y, yaw) == pytest.approx((10.0, 10.0, math.pi))


def test_a_tour_goes_round_and_counts_its_laps(tmp_path):
    route = cr.load(small(tmp_path, LOOP))['square']
    tour = cr.Tour(route, start=2, now=0.0)
    seen = []
    for t in range(1, 9):
        seen.append(tour.goal.at)
        tour.sent()
        assert tour.result(True, now=10.0 * t) == 'next'
        assert tour.lapped == (t in (4, 8))
    assert seen == ['d', 'a', 'b', 'c', 'd', 'a', 'b', 'c']
    assert tour.laps == 2 and tour.reached == 8
    assert tour.last_lap == (40.0, 4, 0)


def test_a_failed_goal_is_sent_once_more_then_skipped(tmp_path):
    route = cr.load(small(tmp_path, LOOP))['square']
    tour = cr.Tour(route, start=0)
    tour.sent()
    assert tour.result(False, 1.0) == 'again'
    assert tour.goal.at == 'b'
    tour.sent()
    assert tour.result(False, 2.0) == 'skip'
    assert tour.goal.at == 'c'
    tour.sent()
    assert tour.result(False, 3.0) == 'again'
    tour.sent()
    assert tour.result(True, 4.0) == 'next'
    assert (tour.failed, tour.skipped, tour.reached) == (3, 1, 1)
    assert tour.label() == 'goal 4/4 (d)'
    tour.sent()
    tour.result(True, 5.0)
    assert not tour.lapped and tour.goal.at == 'a'
    tour.sent()
    tour.result(True, 6.0)
    assert tour.lapped and tour.last_lap == (6.0, 3, 1)


def test_stuck_is_under_a_metre_in_60_s_said_once_a_spell():
    p = cr.Progress()
    assert p.update(0.0, 0.0, 0.0) is None
    assert p.update(59.0, 0.5, 0.0) is None
    assert p.update(60.0, 0.5, 0.0) == 'stuck'
    assert p.update(90.0, 0.6, 0.0) is None
    assert p.update(95.0, 3.0, 0.0) == 'moving'
    assert p.update(120.0, 30.0, 0.0) is None
    assert p.spells == 1
    # Without a goal the clock starts again: standing between goals isn't stuck.
    assert p.update(200.0, 30.0, 0.0, driving=False) is None
    assert p.update(250.0, 30.0, 0.0) is None


def test_the_numbers_come_from_the_logs():
    goal_log = '\n'.join([
        'virtual_goal (domain 61): waiting: no map -> odom yet',
        'virtual_goal (domain 61): ready: round ring (9 goals) from goal 1, until stopped',
        'virtual_goal (domain 61): REACHED goal 2/9 (x) in 60 s',
        'virtual_goal (domain 61): FAIL goal 3/9 (y) after 5 s: no path; sending it once more',
        'virtual_goal (domain 61): FAIL goal 3/9 (y) after 5 s: no path',
        'virtual_goal (domain 61): SKIP goal 3/9 (y): failed twice, on to the next',
        'virtual_goal (domain 61): STUCK: moved under 1 m in 60 s, at (1.0, 2.0) odom',
        'virtual_goal (domain 61): MOVING again',
        'virtual_goal (domain 61): LAP 1 of ring in 700 s: 8 reached, 1 skipped',
    ])
    car_log = ('[behaviour-9] [INFO] [1.2] [behaviour]: WAIT: moving (cap 0.30 m/s, left 4.0 m)\n'
               '[behaviour-9] [INFO] [1.9] [behaviour]: GO (cap 0.30 m/s, left inf m)\n'
               '[behaviour-9] [INFO] [5.0] [behaviour]: WAIT: moving (cap 0.30 m/s, left 6.0 m)\n'
               '[behaviour-9] [INFO] [7.0] [behaviour]: WAIT: stop_line (cap 0.30 m/s)\n')
    assert cr.summary(goal_log, car_log) == {
        'reached': 1, 'failed': 2, 'skipped': 1, 'laps': 1, 'stuck': 1, 'waits': 2}
