"""The sensor mux's and the output mux's rules (provenance.py): no ROS needed."""

from aav_io_mux import provenance as p
from aav_io_mux.provenance import BENCH, Entry, Gate, REAL, REPLAY, Report, SIM
import pytest

IMU = '/sensors/imu/data_raw'
GPS = '/sensors/gps/fix'
CAMERA = '/sensors/camera/front_left/image_raw'


def gazebo(*topics, kind=SIM):
    return [Entry('sim_adapter', t.split('/')[-2], t, kind) for t in topics]


# --- sources and targets ---

def test_each_target_needs_its_own_source_and_topic():
    assert p.target_of('car') == REAL
    assert p.target_of('sim') == p.target_of('turtle') == SIM
    assert p.target_of('bench') == BENCH
    assert p.command_topic('car') == '/control/car/actuator_cmd'
    assert p.command_topic('sim') == '/control/sim/actuator_cmd'


@pytest.mark.parametrize('bad', ['', 'real', 'Car', 'gazebo'])
def test_an_unknown_target_is_refused(bad):
    with pytest.raises(ValueError, match='target:='):
        p.command_topic(bad)


def test_a_launch_takes_the_targets_own_source_and_no_other():
    assert p.choose('car', '') == ('car', 'real')
    assert p.choose('sim', 'sim') == ('sim', 'sim')
    assert p.choose('bench', '') == ('bench', 'bench')
    assert p.choose('', 'replay') == ('', 'replay')
    with pytest.raises(ValueError, match='target:=car needs source:=real, not sim'):
        p.choose('car', 'sim')
    with pytest.raises(ValueError, match='target:=sim needs source:=sim, not real'):
        p.choose('sim', 'real')
    with pytest.raises(ValueError, match='give target'):
        p.choose('', '')


def test_sources_by_name():
    assert [p.source_of(s) for s in ('real', 'sim', 'bench', 'replay')] == [
        REAL, SIM, BENCH, REPLAY]
    with pytest.raises(ValueError, match='source:='):
        p.source_of('gazebo')


def test_an_unknown_number_is_never_real():
    assert p.kind_name(7) == 'UNKNOWN(7)'
    assert p.foreign([Entry('new_node', 'imu', IMU, 7)], REAL) == ['imu is UNKNOWN(7) (new_node)']


# --- announcements ---

def heard(*announcements, now=0.0):
    a = p.Announcers()
    for entries in announcements:
        a.hear(entries[0].announcer, entries, now)
    return a


LEGACY = [Entry('legacy_uart_bridge', 'actuators', '', REAL)]


def test_an_announcement_is_forgotten_once_its_announcer_has_gone():
    a = heard(gazebo(IMU), LEGACY)
    both = {'sim_adapter', 'legacy_uart_bridge'}
    assert {e.announcer for e in a.entries(both, 1.0)} == both
    # Gazebo stops: its SIM entries stop counting, so a stop can be cleared.
    assert [e.announcer for e in a.entries({'legacy_uart_bridge'}, 2.0)] == [
        'legacy_uart_bridge']
    assert a.entries(set(), 3.0) == []


def test_an_announcement_counts_before_the_graph_shows_its_announcer():
    # The message can come first (24 Oct): ignoring it would let a SIM source through.
    a = heard(gazebo(IMU), now=10.0)
    assert [e.announcer for e in a.entries(set(), 10.2)] == ['sim_adapter']
    assert p.foreign(a.entries(set(), 10.2), REAL) == ['imu is SIM (sim_adapter)']
    # Never in the graph at all: forgotten after the grace (a short-lived publisher).
    assert a.entries(set(), 10.0 + a.grace) == []


def test_an_announcer_heard_again_is_fresh():
    a = heard(gazebo(IMU), now=0.0)
    a.entries({'sim_adapter'}, 1.0)          # seen in the graph
    a.hear('sim_adapter', gazebo(IMU), 50.0)   # Gazebo started again
    assert len(a.entries(set(), 50.1)) == 1      # counts before the graph shows it again


def test_an_announcer_in_the_graph_not_heard_yet_is_a_doubt():
    # The graph can come first, by up to 30 ms across processes (24 Oct): wait for its
    # announcement, which may say SIM.
    a = heard(LEGACY)
    alive = {'legacy_uart_bridge', 'sim_adapter'}
    assert a.unheard(alive) == [
        'sim_adapter publishes /system/source, its announcement not heard yet']
    check = p.check_sensors(REAL, a.entries(alive, 0.0), {}, unheard=a.unheard(alive))
    assert not check.ok and not check.problems and len(check.doubts) == 1
    a.hear('sim_adapter', gazebo(IMU), 0.1)
    assert a.unheard(alive) == []


def test_foreign_lists_what_isnt_the_source_asked_for():
    entries = gazebo(IMU) + [Entry('spine_bridge', 'odometry', '/vehicle/odom', REAL)]
    assert p.foreign(entries, REAL) == ['imu is SIM (sim_adapter)']
    assert p.foreign(entries, SIM) == ['odometry is REAL (spine_bridge)']


# --- the sensor mux ---

def test_the_car_with_its_stock_drivers_is_all_real():
    # ublox_gps and the IMU driver announce nothing; legacy_uart_bridge says REAL.
    check = p.check_sensors(REAL, [Entry('legacy_uart_bridge', 'actuators', '', REAL)],
                            {IMU: ['imu_yahboom'], GPS: ['ublox_gps_node']})
    assert check.ok and check.problems == ()
    assert [(s.name, s.kind) for s in check.sensors] == [('imu', REAL), ('gps', REAL)]


def test_gazebo_on_the_cars_network_is_caught():
    check = p.check_sensors(REAL, gazebo(IMU), {IMU: ['sim_imu']})
    assert not check.ok
    assert check.problems == ('imu is SIM (sim_adapter)',)
    assert check.sensors[0].kind == SIM


def test_a_stand_in_that_announces_anything_is_caught_even_without_a_sensor():
    # mock_battery says BENCH, and no watched topic has a publisher yet.
    check = p.check_sensors(REAL, [Entry('mock_battery', 'battery', '/vehicle/battery', BENCH)],
                            {})
    assert not check.ok and 'battery is BENCH (mock_battery)' in check.problems


TWO = ('imu: 2 publishers on /sensors/imu/data_raw (imu_yahboom, rosbag2_player): two '
       'sources at once')


def test_two_publishers_on_one_sensor_are_two_sources():
    # A bag playing beside the real driver: the bag announces nothing.
    check = p.check_sensors(REAL, [], {IMU: ['imu_yahboom', 'rosbag2_player']})
    assert not check.ok
    assert check.problems == () and check.doubts == (TWO,)


def test_two_nodes_with_one_name_are_two_publishers():
    # The boot service's stack and one started by hand: the same node names (9 gate 1).
    check = p.check_sensors(REAL, [], {IMU: ['imu_yahboom', 'imu_yahboom']})
    assert not check.ok
    assert check.doubts == ('imu: 2 publishers on /sensors/imu/data_raw (imu_yahboom, '
                            'imu_yahboom): two sources at once',)


def test_a_doubt_becomes_a_problem_once_it_lasts():
    hold = p.Hold(hold=5.0)
    two = p.check_sensors(REAL, [], {IMU: ['imu_yahboom', 'rosbag2_player']})
    assert hold.judge(0.0, two).doubts == (TWO,)
    assert hold.judge(4.9, two).problems == ()
    late = hold.judge(5.0, two)
    assert late.problems == (TWO,) and late.doubts == () and not late.ok


def test_a_doubt_that_goes_away_starts_again():
    # Discovery: a publisher seen before its announcement, for a moment.
    hold = p.Hold(hold=5.0)
    unknown = p.check_sensors(SIM, [], {IMU: ['_NODE_NAME_UNKNOWN_']})
    known = p.check_sensors(SIM, gazebo(IMU), {IMU: ['sim_imu']})
    assert hold.judge(0.0, unknown).doubts
    assert hold.judge(3.0, known).ok
    assert hold.judge(4.0, unknown).doubts and hold.judge(8.9, unknown).problems == ()
    # An announcement of another source never waits.
    assert hold.judge(9.0, p.check_sensors(REAL, gazebo(IMU), {IMU: ['sim_imu']})).problems


# --- start-up order (TODO 234): sensors seen before the announcement of what they are ---

GRACE = 30.0


def tick(hold, gate, now, expected, entries, publishers, unheard=()):
    """One sensor mux tick, its report to the output mux; return whether the gate opens."""
    check = hold.judge(now, p.check_sensors(expected, entries, publishers, unheard=unheard))
    gate.report = Report(now, check.source, check.ok, check.problems, check.doubts)
    return gate.is_open(now)


def test_announcement_first_opens_after_settle():
    hold, gate = p.Hold(5.0, grace_until=GRACE), Gate('sim', settle=2.0)
    assert not tick(hold, gate, 0.0, SIM, gazebo(GPS), {GPS: ['sim_gps']})
    assert tick(hold, gate, 2.0, SIM, gazebo(GPS), {GPS: ['sim_gps']})


def test_sensor_first_then_its_announcement_within_the_grace_drives():
    # A busy computer: sim_gps seen 10 s before sim_adapter (17 Nov's sessions latched).
    hold, gate = p.Hold(5.0, grace_until=GRACE), Gate('sim', settle=2.0)
    for now in range(0, 11):
        assert not tick(hold, gate, float(now), SIM, [], {GPS: ['sim_gps']})
        assert gate.latched == ()
        assert gate.state(float(now)).startswith('WAIT - sim: unsure: gps:')
    assert not tick(hold, gate, 11.0, SIM, gazebo(GPS), {GPS: ['sim_gps']})
    assert tick(hold, gate, 13.0, SIM, gazebo(GPS), {GPS: ['sim_gps']})


def test_an_announcer_heard_late_within_the_grace_drives():
    unheard = ['sim_adapter publishes /system/source, its announcement not heard yet']
    hold, gate = p.Hold(5.0, grace_until=GRACE), Gate('sim', settle=0.0)
    assert not tick(hold, gate, 0.0, SIM, [], {}, unheard)
    assert not tick(hold, gate, 9.0, SIM, [], {}, unheard) and gate.latched == ()
    assert tick(hold, gate, 9.5, SIM, gazebo(GPS), {GPS: ['sim_gps']})


def test_no_announcement_holds_wait_then_latches_after_the_grace():
    hold, gate = p.Hold(5.0, grace_until=GRACE), Gate('sim', settle=0.0)
    for now in (0.0, 5.0, 29.9):
        assert not tick(hold, gate, now, SIM, [], {GPS: ['gps_driver']})
        assert gate.latched == ()
    assert not tick(hold, gate, GRACE, SIM, [], {GPS: ['gps_driver']})
    assert gate.latched and 'nobody announces' in gate.latched[0]
    # A late announcement no longer reopens it: only a person's clear.
    assert not tick(hold, gate, 31.0, SIM, gazebo(GPS), {GPS: ['gps_driver']})


def test_after_the_grace_a_new_unannounced_sensor_counts_after_hold():
    hold = p.Hold(5.0, grace_until=GRACE)
    late = p.check_sensors(SIM, [], {GPS: ['gps_driver']})
    assert hold.judge(40.0, late).doubts
    assert hold.judge(44.9, late).problems == ()
    assert hold.judge(45.0, late).problems


def test_a_sim_source_on_the_car_latches_at_once_even_in_the_grace():
    hold, gate = p.Hold(5.0, grace_until=GRACE), Gate('car', settle=0.0)
    assert not tick(hold, gate, 0.0, REAL, gazebo(GPS), {GPS: ['sim_gps']})
    assert gate.latched == ('gps is SIM (sim_adapter)',)


def test_the_grace_never_lets_an_unannounced_sim_pass_on_the_car():
    # On the car an unannounced publisher counts as REAL (stock drivers can't announce).
    # A simulator beside the real driver is two publishers: not pending, so no grace.
    hold, gate = p.Hold(5.0, grace_until=GRACE), Gate('car', settle=0.0)
    pubs = {GPS: ['ublox_gps', 'sim_gps']}
    assert p.check_sensors(REAL, [], pubs).pending == ()
    assert not tick(hold, gate, 0.0, REAL, [], pubs) and gate.latched == ()
    assert not tick(hold, gate, 5.0, REAL, [], pubs)
    assert gate.latched and 'two sources at once' in gate.latched[0]


def test_gazebo_in_gazebo_is_fine_and_absent_sensors_are_not_faults():
    check = p.check_sensors(SIM, gazebo(IMU, GPS, CAMERA),
                            {IMU: ['sim_imu'], GPS: ['sim_gps']})
    assert check.ok
    assert [s.name for s in check.sensors] == ['imu', 'gps']


def test_an_unannounced_sensor_in_a_simulator_is_a_real_one():
    check = p.check_sensors(SIM, gazebo(IMU), {IMU: ['sim_imu'], GPS: ['ublox_gps_node']})
    assert not check.ok
    assert check.doubts == ('gps: /sensors/gps/fix from ublox_gps_node, which nobody '
                            'announces on /system/source: a real driver?',)


def test_a_real_actuator_in_a_simulator_is_caught():
    check = p.check_sensors(SIM, gazebo(IMU) + [Entry('legacy_uart_bridge', 'actuators', '',
                                                      REAL)], {IMU: ['sim_imu']})
    assert check.problems == ('actuators is REAL (legacy_uart_bridge)',)


def test_the_bench_and_a_replay():
    bench = [Entry('mock_imu', 'imu', IMU, BENCH)]
    assert p.check_sensors(BENCH, bench, {IMU: ['mock_imu']}).ok
    replay = [Entry('replay_source', 'imu', IMU, REPLAY)]
    assert p.check_sensors(REPLAY, replay, {IMU: ['rosbag2_player']}).ok
    assert not p.check_sensors(BENCH, replay, {IMU: ['rosbag2_player']}).ok


# --- the output mux ---

def ok(t, source=REAL):
    return Report(time=t, source=source, ok=True)


def test_the_car_opens_only_after_settling_with_all_real():
    gate = Gate('car')
    assert not gate.is_open(0.0)
    assert gate.state(0.0) == ('WAIT - car: waiting for the sensor mux '
                               '(/system/sensor_mux/state)')
    gate.report = ok(0.5)
    assert not gate.is_open(0.5)
    assert gate.state(1.0).startswith('WAIT - car: all REAL, settling')
    gate.report = ok(2.4)
    assert gate.is_open(2.5)
    assert gate.state(2.5) == 'OPEN - car: every source REAL'


def test_waiting_for_the_sensor_mux_never_latches():
    gate = Gate('car')
    for t in range(10):
        assert not gate.is_open(float(t))
    assert gate.latched == ()


def test_a_simulated_source_cant_drive_the_real_car_and_the_stop_latches():
    gate = Gate('car')
    gate.report = ok(0.0)
    assert not gate.is_open(0.0)
    gate.report = ok(2.0)
    assert gate.is_open(2.0)
    # Gazebo starts somewhere on the car's network.
    gate.entries = gazebo(CAMERA)
    assert not gate.is_open(2.1)
    assert gate.state(2.1) == ('STOP - target car needs REAL - front_left is SIM '
                               '(sim_adapter) - latched: /safety/output_mux/clear')
    # Gazebo goes away: still stopped, until a person clears it.
    gate.entries = []
    gate.report = ok(3.0)
    assert not gate.is_open(3.0)
    assert gate.clear(3.0)[0]
    assert not gate.is_open(4.0)          # settling again
    gate.report = ok(5.0)
    assert gate.is_open(5.0)


def test_clearing_is_refused_while_anything_is_wrong():
    gate = Gate('car')
    gate.report = ok(0.0)
    gate.update(0.0)
    gate.entries = gazebo(IMU)
    gate.update(0.1)
    done, why = gate.clear(0.2)
    assert not done and why == 'still wrong: imu is SIM (sim_adapter)'
    assert gate.latched


def test_the_sensor_mux_saying_no_latches_with_its_reasons():
    gate = Gate('car')
    gate.report = Report(0.0, REAL, False, problems=('imu: 2 publishers',))
    assert not gate.is_open(0.0)
    assert gate.latched == ('imu: 2 publishers',)


def test_a_sensor_mux_checking_for_the_wrong_source_latches():
    gate = Gate('car')
    gate.report = ok(0.0, source=SIM)
    assert not gate.is_open(0.0)
    assert gate.latched == ('the sensor mux checks for SIM, target car needs REAL',)


def test_a_silent_sensor_mux_stops_the_car_until_it_speaks_again():
    gate = Gate('car', settle=1.0)
    gate.report = ok(0.0)
    gate.update(0.0)
    assert gate.is_open(2.5)
    assert not gate.is_open(3.1)
    assert gate.state(3.1) == 'WAIT - car: the sensor mux is quiet (3.1 s)'
    assert gate.latched == ()           # no evidence of a wrong source: only waits
    gate.report = ok(4.0)
    gate.update(4.0)                    # as the node does when a report arrives
    assert not gate.is_open(4.5)        # settling again
    assert gate.is_open(5.0)


def test_the_sensor_mux_unsure_holds_the_gate_without_latching():
    gate = Gate('car', settle=0.0)
    gate.report = Report(0.0, REAL, False, doubts=(TWO,))
    assert not gate.is_open(0.0)
    assert gate.latched == ()
    assert gate.state(0.0) == 'WAIT - car: unsure: ' + TWO
    gate.report = ok(1.0)
    assert gate.is_open(1.0)
    # The doubt lasted: the sensor mux says problem, and the stop latches.
    gate.report = Report(6.0, REAL, False, problems=(TWO,))
    assert not gate.is_open(6.0)
    assert gate.latched == (TWO,)


def test_an_announcer_not_heard_yet_holds_the_gate_and_its_sim_latches():
    unheard = 'sim_adapter publishes /system/source, its announcement not heard yet'
    gate = Gate('car', settle=0.0)
    gate.report = ok(0.0)
    assert gate.is_open(0.0)
    gate.unheard = [unheard]
    assert not gate.is_open(0.1) and gate.latched == ()
    assert gate.state(0.1) == f'WAIT - car: {unheard}'
    # Its announcement arrives: SIM, a stop.
    gate.unheard, gate.entries = [], gazebo(CAMERA)
    assert not gate.is_open(0.2)
    assert gate.latched == ('front_left is SIM (sim_adapter)',)


def test_gazebo_refuses_a_real_backend_in_its_graph():
    gate = Gate('sim', settle=0.0)
    gate.report = ok(0.0, source=SIM)
    gate.entries = gazebo(IMU)
    assert gate.is_open(0.0)
    gate.entries.append(Entry('legacy_uart_bridge', 'actuators', '', REAL))
    assert not gate.is_open(0.1)
    assert gate.latched == ('actuators is REAL (legacy_uart_bridge)',)


def test_the_bench_needs_bench_sources():
    gate = Gate('bench', settle=0.0)
    gate.report = ok(0.0, source=BENCH)
    gate.entries = [Entry('mock_imu', 'imu', IMU, BENCH)]
    assert gate.is_open(0.0)
    gate.entries.append(Entry('sim_adapter', 'gps', GPS, SIM))
    assert not gate.is_open(0.1)


def open_gate(**args):
    gate = Gate('sim', settle=0.0, **args)
    gate.report = Report(0.0, SIM, True, (), ())
    return gate


def test_commands_wait_for_the_screens_they_need():
    gate = open_gate(screens=('dev_window',))
    assert not gate.is_open(0.5), 'not heard yet'
    gate.beat('dev_window', 0.5)
    gate.update(0.5)
    assert gate.is_open(0.6)
    assert not gate.is_open(1.7), 'quiet for over a second'
    assert not gate.latched, 'a quiet screen only waits'
    gate.report = Report(1.8, SIM, True, (), ())
    gate.beat('dev_window', 1.8)
    gate.update(1.8)
    assert gate.is_open(1.9), 'and comes back'


def test_every_screen_named_must_beat():
    gate = open_gate(screens=('dev_window', 'hw_panel'))
    gate.beat('dev_window', 0.5)
    gate.update(0.5)
    assert not gate.is_open(0.6)
    gate.beat('hw_panel', 0.6)
    gate.update(0.6)
    assert gate.is_open(0.7)


def test_no_screens_named_changes_nothing():
    assert open_gate().is_open(0.1)


def test_the_real_car_refuses_the_screens_rule():
    with pytest.raises(ValueError, match='takes no screens'):
        Gate('car', screens=('dev_window',))


# --- the real car on its stands: target:=stands (the digital twin, step 6) ---

STANDS_TOPICS = (IMU, GPS, '/sensors/lidar/points')


def twin(*topics):
    return [Entry('stands_twin', t.split('/')[-2], t, p.STANDS) for t in topics]


def stands_gate(publisher='interlock', topics=STANDS_TOPICS):
    gate = Gate('stands', settle=0.0, stands_topics=topics, stands_publisher=publisher)
    gate.report = Report(0.0, REAL, True, (), ())
    return gate


def beat(gate, now, value=True, graph=('interlock',)):
    gate.stands_graph = tuple(graph)
    gate.hear_stands(now, value)
    gate.update(now)


def test_stands_accepts_real_and_stands_and_sends_to_the_car():
    assert p.accepted_of('stands') == {REAL, p.STANDS}
    assert p.accepted_of('car') == {REAL}
    assert p.accepted_of('sim') == {SIM}
    assert p.target_of('stands') == REAL, 'the sensor mux checks for REAL, plus its topics'
    assert p.command_topic('stands') == '/control/car/actuator_cmd'
    assert p.choose('stands', '') == ('stands', 'real')
    with pytest.raises(ValueError, match='target:=stands needs source:=real, not sim'):
        p.choose('stands', 'sim')
    assert p.kind_name(p.STANDS) == 'STANDS'


def test_stands_waits_before_the_heartbeat_and_opens_with_it():
    gate = stands_gate()
    assert not gate.is_open(0.1)
    assert gate.latched == ()
    assert 'waiting for the stands interlock' in gate.state(0.1)
    beat(gate, 0.2)
    assert gate.is_open(0.25)
    assert gate.state(0.25) == 'OPEN - stands: every source REAL or STANDS'


def test_a_beat_counts_only_while_the_named_node_alone_publishes_it():
    gate = stands_gate()
    beat(gate, 0.1, graph=())   # discovery not caught up: not counted, still waiting
    assert not gate.is_open(0.15) and gate.latched == ()


@pytest.mark.parametrize('silence', [0.3, 0.31, 1.0])
def test_a_silent_heartbeat_latches(silence):
    gate = stands_gate()
    beat(gate, 1.0)
    assert gate.is_open(1.0 + 0.29)
    assert not gate.is_open(1.0 + silence)
    assert 'the stands interlock is silent' in gate.latched[0]
    assert 'STANDS data while off the stands' in gate.latched[0]
    beat(gate, 2.5)
    assert not gate.is_open(2.6), 'latched until a person clears it'
    assert gate.clear(2.6)[0]
    assert gate.is_open(2.6)


def test_a_false_heartbeat_latches_and_clear_is_refused_while_false():
    gate = stands_gate()
    beat(gate, 0.1)
    assert gate.is_open(0.15)
    beat(gate, 0.2, value=False)
    assert not gate.is_open(0.21)
    assert 'says false' in gate.latched[0]
    ok, why = gate.clear(0.22)
    assert not ok and 'says false' in why
    beat(gate, 0.3)
    assert gate.clear(0.31)[0]


def test_false_at_the_first_hearing_is_a_stop_not_a_wait():
    gate = stands_gate()
    beat(gate, 0.1, value=False)
    assert gate.latched


def test_a_second_publisher_on_the_interlock_latches():
    gate = stands_gate()
    beat(gate, 0.1)
    assert gate.is_open(0.12)
    beat(gate, 0.15, graph=('interlock', '_ros2cli_42'))
    assert not gate.is_open(0.16)
    assert '/safety/stands has another publisher (_ros2cli_42)' in gate.latched[0]
    ok, _ = gate.clear(0.17)
    assert not ok, 'still two'


def test_an_interlock_not_named_yet_waits_and_never_latches():
    # While discovery settles the graph lists a publisher before its node's name (28 Dec,
    # a slow GitHub runner: it latched on the interlock itself).
    gate = stands_gate()
    beat(gate, 0.1, graph=('_NODE_NAME_UNKNOWN_',))
    assert not gate.is_open(0.12)
    assert gate.latched == ()
    assert gate.stands_beat is None, 'a beat from nobody we know is not trusted'
    beat(gate, 0.2)
    assert gate.is_open(0.22)
    # Its name turns out to be another's: that latches.
    beat(gate, 0.25, graph=('_NODE_NAME_UNKNOWN_', 'interlock'))
    assert not gate.is_open(0.26)
    assert gate.latched == ()
    beat(gate, 0.3, graph=('_ros2cli_42', 'interlock'))
    assert gate.latched


def test_a_second_node_named_as_the_interlock_latches():
    gate = stands_gate()
    beat(gate, 0.1)
    assert gate.is_open(0.12)
    beat(gate, 0.15, graph=('interlock', 'interlock'))
    assert not gate.is_open(0.16)
    assert any('2 nodes named interlock publish /safety/stands' in why for why in gate.latched)


def test_a_second_publisher_before_the_first_beat_latches():
    gate = stands_gate()
    gate.stands_graph = ('someone',)
    gate.update(0.1)
    assert gate.latched


def test_no_publisher_named_waits_for_ever():
    gate = stands_gate(publisher='')
    for now in (0.1, 0.2, 5.0):
        beat(gate, now)
        assert not gate.is_open(now)
    assert gate.latched == ()
    assert 'no stands_publisher named' in gate.state(5.0)


def test_a_sim_entry_on_stands_latches():
    gate = stands_gate()
    beat(gate, 0.1)
    gate.entries = gazebo(IMU)
    assert not gate.is_open(0.15)
    assert gate.latched == ('imu is SIM (sim_adapter)',)


def test_stands_on_a_topic_not_in_stands_topics_latches():
    gate = stands_gate()
    beat(gate, 0.1)
    gate.entries = twin(IMU, '/vehicle/odom')
    assert not gate.is_open(0.15)
    assert gate.latched == ('vehicle is STANDS (stands_twin), not on a stands topic',)


def test_stands_on_its_topics_and_an_unannounced_driver_pass():
    gate = stands_gate()
    beat(gate, 0.1)
    gate.entries = twin(IMU, GPS) + [Entry('spine_bridge', 'odometry', '/vehicle/odom', REAL)]
    assert gate.is_open(0.15)
    check = p.check_sensors(REAL, gate.entries, {IMU: ['sim_imu'], CAMERA: ['usb_cam']},
                            stands_topics=STANDS_TOPICS)
    assert check.ok, check
    assert {s.name: p.kind_name(s.kind) for s in check.sensors} == {
        'imu': 'STANDS', 'camera_front_left': 'REAL'}


def test_stands_beside_real_on_one_topic_shows_stands():
    entries = twin(IMU) + [Entry('imu_driver', 'imu', IMU, REAL)]
    check = p.check_sensors(REAL, entries, {IMU: ['sim_imu']}, stands_topics=STANDS_TOPICS)
    assert [p.kind_name(s.kind) for s in check.sensors] == ['STANDS']


def test_no_stands_topics_means_stands_nowhere():
    gate = stands_gate(topics=())
    beat(gate, 0.1)
    gate.entries = twin(IMU)
    assert not gate.is_open(0.15)
    assert p.check_sensors(REAL, twin(IMU), {}).problems == ('imu is STANDS (stands_twin)',)


def test_the_car_and_sim_never_take_stands_and_never_ask_for_the_interlock():
    for target, kind in (('car', REAL), ('sim', SIM)):
        gate = Gate(target, settle=0.0, stands_topics=STANDS_TOPICS,
                    stands_publisher='interlock')
        gate.report = Report(0.0, kind, True, (), ())
        assert gate.is_open(0.1), 'no heartbeat needed'
        gate.entries = twin(IMU)
        assert not gate.is_open(0.2)
        assert gate.latched == ('imu is STANDS (stands_twin)',)
    assert p.foreign(twin(IMU), REAL) == ['imu is STANDS (stands_twin)']


def test_stands_takes_no_screens():
    with pytest.raises(ValueError, match='takes no screens'):
        Gate('stands', screens=('dev_window',))


def test_the_heartbeat_topic_of_stands_is_the_cars():
    from aav_io_mux.heartbeat import heartbeat_topic
    assert heartbeat_topic('stands') == '/control/car/heartbeat'
    assert heartbeat_topic('sim') == '/control/sim/heartbeat'
