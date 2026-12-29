from aav_spine.estop_view import EstopView


def test_without_the_keeper_it_is_the_raw_topic_as_before():
    e = EstopView()
    assert not e.pressed(0.0)
    e.raw(1.0, True)
    assert e.pressed(10.0)
    e.raw(11.0, False)
    assert not e.pressed(11.0)


def test_once_the_keeper_speaks_a_stray_false_clears_nothing():
    e = EstopView()
    e.state(0.0, False)
    e.raw(0.1, True)
    assert e.pressed(0.1)
    e.state(0.15, False)
    e.raw(0.2, False)
    assert e.pressed(0.3)
    e.state(0.3, True)
    e.state(1.0, True)
    assert e.pressed(1.0)
    e.state(5.0, False)
    assert not e.pressed(5.0)


def test_a_silent_keeper_is_a_press():
    e = EstopView()
    e.state(0.0, False)
    assert not e.pressed(0.4)
    assert e.pressed(0.6)
