"""frames_ready: when the league's runner may send its first goal (2 Dec)."""


import frames_ready


def test_nothing_heard_names_every_part():
    heard = frames_ready.FramesHeard()
    assert heard.missing(10.0) == [
        'no map -> odom yet', 'no odom -> base_link yet',
        'no odometry on /localization/odom/local yet']


def test_ready_once_each_is_heard_and_fresh():
    heard = frames_ready.FramesHeard()
    heard.transform('odom', 'base_link', 9.9)
    heard.odom(9.95)
    # The 2 Dec failure: the local EKF up, the global one not yet.
    assert heard.missing(10.0) == ['no map -> odom yet']
    heard.transform('/map', 'odom', 9.8)
    assert heard.missing(10.0) == []


def test_too_old_is_missing_and_other_frames_are_ignored():
    heard = frames_ready.FramesHeard()
    heard.transform('map', 'odom', 5.0)
    heard.transform('odom', 'base_link', 10.0)
    heard.transform('base_link', 'lidar', 10.0)
    heard.odom(10.0)
    assert heard.missing(10.0) == ['map -> odom is 5.0 s old']
    # An older stamp arriving late never makes it look older.
    heard.transform('map', 'odom', 9.0)
    heard.transform('map', 'odom', 8.0)
    assert heard.missing(10.0) == []
    assert heard.missing(10.0 + frames_ready.MAX_AGE + 0.1)[0].startswith('map -> odom is')


def test_a_goal_refused_for_map_to_odom_before_moving_is_sent_again():
    race = 'FollowPath refused: no map -> odom yet (error 102)'
    assert frames_ready.refused_before_ready(race, 0.1, 0.0, 0)
    assert frames_ready.refused_before_ready('error 102', 1.0, 0.05, 4)
    # Too late, moved, too many tries, or another failure: the run's own.
    assert not frames_ready.refused_before_ready(race, 3.0, 0.0, 0)
    assert not frames_ready.refused_before_ready(race, 0.1, 1.0, 0)
    assert not frames_ready.refused_before_ready(race, 0.1, 0.0, frames_ready.RETRIES)
    assert not frames_ready.refused_before_ready('no valid path (error 204)', 0.1, 0.0, 0)


def test_a_car_is_ready_once_frames_watchdog_and_navigator_have_held():
    car = frames_ready.CarReady(settle=5.0)
    assert 'no navigator yet' in car.missing(1.0)
    assert 'no word from the sensor watchdog yet' in car.missing(1.0)
    car.frames.transform('map', 'odom', 10.0)
    car.frames.transform('odom', 'base_link', 10.0)
    car.frames.odom(10.0)
    car.navigator, car.lock = True, True
    assert car.missing(10.0) == ['the sensor watchdog holds the car']
    car.lock = False
    assert car.missing(10.0) == ['ready 0.0 s of 5']
    for t in (11.0, 12.0, 13.0, 14.0):
        car.frames.transform('map', 'odom', t)
        car.frames.transform('odom', 'base_link', t)
        car.frames.odom(t)
    car.lock = True                        # held again: the wait starts over
    assert car.missing(14.0) == ['the sensor watchdog holds the car']
    car.lock = False
    assert car.missing(14.0) == ['ready 0.0 s of 5']
    for t in (15.0, 16.0, 17.0, 18.0, 19.0):
        car.frames.transform('map', 'odom', t)
        car.frames.transform('odom', 'base_link', t)
        car.frames.odom(t)
    assert car.missing(19.0) == []


def test_a_car_among_others_waits_for_their_bodies():
    car = frames_ready.CarReady(settle=0.0, others=1)
    car.frames.transform('map', 'odom', 10.0)
    car.frames.transform('odom', 'base_link', 10.0)
    car.frames.odom(10.0)
    car.navigator, car.lock = True, False
    assert car.missing(10.0) == ['0 of 1 other cars placed (pixi run world)']
    car.placed = 1
    assert car.missing(10.0) == []


def test_with_the_gate_a_car_waits_for_its_output_mux_and_says_when_it_latched():
    # 5 Dec: a car's output mux opened, then latched STOP (discovery late under load);
    # the car was "ready" and took goals it could never drive.
    car = frames_ready.CarReady(settle=0.0, gate=True)
    car.frames.transform('map', 'odom', 10.0)
    car.frames.transform('odom', 'base_link', 10.0)
    car.frames.odom(10.0)
    car.navigator, car.lock = True, False
    assert car.missing(10.0) == ['no word from the output mux yet']
    car.gate_state = 'WAIT - sim: unsure: sim_gps publishes /system/source'
    assert car.missing(10.0) == ['the output mux says WAIT']
    assert car.latched is None
    car.gate_state = 'OPEN - sim: every source SIM'
    assert car.missing(10.0) == []
    stop = ('STOP - target sim needs SIM - _NODE_NAME_UNKNOWN_ publishes /system/source, '
            'its announcement not heard yet - latched: /safety/output_mux/clear')
    car.gate_state = stop
    assert car.missing(10.0) == ['the output mux says STOP']
    assert car.latched == stop
    # Without the gate, as before: the output mux isn't asked.
    plain = frames_ready.CarReady(settle=0.0)
    plain.frames, plain.navigator, plain.lock = car.frames, True, False
    plain.gate_state = stop
    assert plain.missing(10.0) == [] and plain.latched is None
