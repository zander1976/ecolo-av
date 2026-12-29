"""Where a person and the computer differed (tools/would_have.py), without ROS."""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import would_have as wh  # noqa: E402


def line(v, w=0.0, start=0.0, seconds=10.0, step=0.1):
    """Return the same speed and turn, ten times a second."""
    return [(start + i * step, v, w) for i in range(int(seconds / step))]


def test_agreeing_is_no_difference():
    assert wh.moments(line(0.5), line(0.55)) == []
    assert wh.moments(line(0.0), line(0.0)) == []


def test_it_would_have_gone_while_the_person_waited():
    found = wh.moments(line(0.0), line(0.5), [(0.0, 3.0, 4.0)])
    assert [m.what for m in found] == ['it would have gone']
    assert (found[0].x, found[0].y) == (3.0, 4.0)
    assert abs(found[0].computer - 0.5) < 1e-9


def test_it_would_have_stopped_is_the_one_to_look_at():
    drove = line(0.5)
    would = line(0.5, seconds=4) + line(0.0, start=4, seconds=3) + line(0.5, start=7, seconds=3)
    found = wh.moments(drove, would)
    assert [m.what for m in found] == ['it would have stopped']
    assert 3.8 < found[0].start < 4.2 and 2.7 < found[0].end - found[0].start < 3.2


def test_a_reaction_time_is_not_a_difference():
    would = line(0.5, seconds=4) + line(0.0, start=4, seconds=0.6) + line(0.5, start=4.6,
                                                                          seconds=5.4)
    assert wh.moments(line(0.5), would) == []


def test_which_way_it_would_have_turned():
    assert wh.moments(line(0.5), line(0.5, 0.3))[0].what.endswith('left')
    assert wh.moments(line(0.5), line(0.5, -0.3))[0].what.endswith('right')
    assert wh.moments(line(0.3), line(0.9))[0].what.endswith('faster')
    assert wh.moments(line(0.9), line(0.3))[0].what.endswith('slower')


def test_a_computer_with_no_goal_said_nothing():
    drove, would = line(0.5, seconds=20), line(0.5, seconds=5)
    assert wh.moments(drove, would) == []
    assert 5.0 < wh.compared(drove, would) < 6.2


def test_only_while_it_only_talked():
    talks = [(i * 0.1, i >= 50) for i in range(100)]
    found = wh.moments(line(0.0), line(0.5), (), talks)
    assert len(found) == 1 and found[0].start >= 5.0
    assert 4.5 < wh.compared(line(0.0), line(0.5), talks) < 5.1


def test_the_report_leaves_the_judging_to_people():
    found = wh.moments(line(0.0), line(0.5))
    text = wh.report('road', found, 9.9, 0.0, True)
    assert 'Who was right?' in text and '| ____ |' in text and 'not known' in text
    assert 'ONLY TALKS was not recorded' in wh.report('road', found, 9.9, 0.0, False)
