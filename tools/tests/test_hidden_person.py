"""The hidden person demo's own sums: who is hidden, and what passes."""

import math

import hidden_person as hp
import pytest


def drive(**over):
    d = {'warned': 1.0, 'off_by': [0.2, 0.4, 0.3], 'saw': 9.0, 'last_warned': 9.4}
    return hp.Drive(**{**d, **over})


def test_the_truck_hides_them_until_the_car_is_nearly_past_it():
    assert all(hp.hidden((x, 0.0)) for x in range(-12, 11))
    assert not hp.hidden((15.0, 0.0))
    assert not hp.hidden(hp.VAN[:2]), 'the van must see them'


def test_a_thing_goes_onto_the_map():
    x, y = hp.on_map((5.0, 0.0), (2.0, 0.0, 0.0), (10.0, 20.0, math.pi / 2))
    assert (x, y) == (pytest.approx(10.0), pytest.approx(23.0))


@pytest.mark.parametrize(('over', 'good'), [
    ({}, True),
    ({'warned': None}, False),
    ({'saw': None}, False),
    ({'warned': 8.5}, False),            # half a second is no help
    ({'off_by': [0.2, 1.4, 0.3]}, False),
    ({'last_warned': 12.0}, False),      # its own eyes must win
    ({'faded': [5.0]}, False),           # somebody is there: it may not fade
])
def test_what_passes(over, good):
    assert hp.judge(drive(**over))[0] is good


def test_told_again_only_while_its_own_eyes_are_closed():
    d = drive()
    assert not d.eyes_closed(5.0), 'it has not seen them yet: every warning counts'
    for i in range(20):
        d.sight(10.0 + 0.1 * i)
    assert not d.eyes_closed(12.0)
    assert d.eyes_closed(12.6)          # a stalled computer
    d.sight(12.7)
    assert d.eyes_closed(12.8)          # the warning made meanwhile arrives just after
    for i in range(12):
        d.sight(12.8 + 0.1 * i)
    assert not d.eyes_closed(13.95)


def test_a_van_that_is_wrong_is_measured_not_judged():
    d = drive(off_by=[1.9, 2.1], shown_in_vain=[8.0, 9.0, 12.5])
    lines = hp.measure(d, 2.0, False)
    assert '1.9 to 2.1 m' in lines[0]
    assert '4.5 s with the real person in plain view' in lines[1]
    assert '8.0 s before its own sensors' in lines[2]
    assert 'nobody was there: shown for no time' in hp.measure(drive(), 0.0, True)[1]
    assert hp.measure(drive(warned=None), 2.0, False) == ['INFO  the car was never warned']


def test_a_wrong_warning_fades_once_its_place_is_in_view():
    d = drive(shown_in_vain=[8.0, 20.0], faded=[10.5, 20.0], faintest=0.15)
    lines = hp.measure(d, 0.0, True)
    assert 'faded +2.5 s' in lines[2]
    assert '0.15' in lines[2]
    assert not any('WRONG' in line for line in lines)
    assert not any('too soon' in line for line in lines)
    d.faded_early = [3.0, 9.0]
    assert any('6.0 s too soon' in line for line in hp.measure(d, 5.0, False))
    d.faded_hidden = 2
    assert any('WRONG: faded 2 times' in line for line in hp.measure(d, 0.0, True))


def test_without_hints_a_warning_is_a_fault():
    assert hp.judge(drive(warned=None), hints=False)[0]
    assert not hp.judge(drive(), hints=False)[0]
