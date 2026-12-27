"""Drawn people: the same for a seed, inside their spread, walking into the car's lane."""

import xml.etree.ElementTree as ET

import drawn_people as dp
import people_measures as pm
import pytest


def test_a_seed_gives_the_same_people_whatever_the_count():
    assert dp.draw(7, 6)[:3] == dp.draw(7, 3)
    assert dp.draw(7, 3) != dp.draw(8, 3)


def test_everyone_is_inside_the_spread_and_crosses_the_lane():
    people = dp.draw(1, 300)
    for p in people:
        assert dp.HEIGHT[0] <= p.height <= dp.HEIGHT[1]
        assert 0.3 < p.width < 0.55
        assert p.side * p.side_v < 0.0, 'towards the lane'
        # Where they reach the lane's middle is still ahead of the car.
        assert p.ahead + p.along_v * abs(p.side / p.side_v) > 5.0
    hidden = sum(p.hidden for p in people) / len(people)
    assert 0.3 < hidden < 0.5
    assert {p.side > 0 for p in people} == {True, False}


def test_what_hides_them_stands_between_them_and_the_car():
    for p in (q for q in dp.draw(3, 50) if q.hidden):
        ahead, side = p.box()
        assert ahead < p.ahead and side * p.side > 0.0
        assert abs(side) - 0.5 > 1.0, 'off the lane'


def test_the_model_is_a_post_of_their_size(tmp_path):
    p = dp.draw(5, 1)[0]
    root = ET.parse(dp.write(p, str(tmp_path))).getroot()
    sizes = {s.text for s in root.iter('size')}
    assert sizes == {f'{p.width} {p.width} {p.height}'}


def test_the_words_ask_for_them(capsys):
    assert dp.seed_from(['--people-only']) == (0, None)
    assert dp.seed_from(['--people-drawn', '4', '--people-seed', '812']) == (4, 812)
    assert '--people-seed 812' in capsys.readouterr().out
    assert dp.seed_from(['--people-drawn', '2'], lambda a, b: 9) == (2, 9)
    for bad in (['--people-drawn'], ['--people-drawn', 'x'],
                ['--people-drawn', '2', '--people-seed', 'x']):
        with pytest.raises(SystemExit):
            dp.seed_from(bad)


def run(**over):
    """Return a drawn case: the car drives 10 m up to x = 10 m, the person far aside."""
    case = {'case': 'drawn-1', 'start': [15.0, -5.0], 'velocity': [0.0, 0.0], 'placed': 0.0,
            'walks': 0.0, 'size': 0.4, 'front': 1.8, 'width': 1.0, 'goal': [10.0, 0.0],
            'reached': True, 'things': [], 'states': [],
            'track': [[t / 10.0, t / 10.0, 0.0, 0.0, 1.0] for t in range(100)]}
    case.update(over)
    return case


def test_a_drawn_person_is_judged_on_clearance_and_the_goal():
    assert pm.judge(run()).passed
    near = pm.judge(run(start=[9.0, -0.8]))
    assert not near.passed and '0.3 m clear' in near.words
    assert not pm.judge(run(reached=False)).passed
