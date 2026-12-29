"""tools/virtualcar.py (the Garage, step 1): run it again for another car."""

import math

import pytest
import virtualcar as v
import yaml


def test_the_first_car_is_as_it_was_and_shares_where_it_is():
    cmd = v.first_command(['world:=road'])
    assert cmd[:5] == ['ros2', 'launch', 'aav_bringup', 'sim.launch.py', 'setup:=car']
    assert cmd[-1] == 'world:=road'
    assert {'world_peer:=true', 'world_range:=LOCALHOST', 'clock_hz:=200',
            'pads:=true'} <= set(cmd)
    assert not any(a.startswith(('car_file', 'web_port', 'start_x')) for a in cmd)
    # What is given by hand is never overruled.
    cmd = v.first_command(['world_peer:=false', 'world_range:=SUBNET'])
    assert 'world_peer:=true' not in cmd and 'world_range:=LOCALHOST' not in cmd


def test_each_run_takes_the_next_number_and_gives_it_back(tmp_path):
    def all_free(port):
        return True
    one, held1 = v.pick(tmp_path, False, all_free)
    two, held2 = v.pick(tmp_path, True, all_free)
    three, held3 = v.pick(tmp_path, True, all_free)
    four, held4 = v.pick(tmp_path, True, all_free)
    assert (one, two, three, four) == (1, 2, 3, 4)
    with pytest.raises(RuntimeError, match='Stop one'):
        v.pick(tmp_path, True, all_free)
    held3.close()   # that car ended, however it ended
    again, held = v.pick(tmp_path, True, all_free)
    assert again == 3
    for h in (held1, held2, held4, held):
        h.close()


def test_two_started_at_once_never_take_the_same_number(tmp_path):
    # The first has not answered yet when the second looks: its number is held all the same.
    one, held1 = v.pick(tmp_path, False, lambda port: True)
    two, held2 = v.pick(tmp_path, False, lambda port: True)
    assert (one, two) == (1, 2)
    held1.close()
    held2.close()


def test_a_page_somebody_else_serves_is_passed_over(tmp_path):
    number, held = v.pick(tmp_path, True, lambda port: port != 8782)
    assert number == 3
    held.close()


def test_a_next_car_has_its_own_name_room_page_and_place(tmp_path):
    car = v.next_car(2, 61, 'campus', (10.0, 20.0, 0.0))
    assert (car.name, car.domain, car.web_port, car.esp32_port) == ('red', 61, 8782, 8768)
    assert car.start == pytest.approx((10.0, 25.0, 0.0))     # 5 m to the left
    text = yaml.safe_load(v.vc.car_file_text(v.vc.CAR_FILE.read_text(), car))
    assert (text['name'], text['colour']) == ('red', '#e6194b')
    cmd = v.next_command(car, tmp_path / 'red.yaml', 'campus', ['cameras:=false'])
    assert cmd[:4] == ['ros2', 'launch', 'aav_bringup', 'sim.launch.py']
    assert {'web_port:=8782', 'world:=campus', 'world_peer:=true',
            'world_range:=LOCALHOST', 'cameras:=false'} <= set(cmd)
    # Its page has what the first car's has (the Places tab, the controllers), each said once.
    assert set(v.HERE) <= set(v.given(cmd))
    names = [a.split(':=')[0] for a in cmd if ':=' in a]
    assert len(names) == len(set(names))


def test_what_is_given_by_hand_wins_on_a_next_car(tmp_path):
    car = v.next_car(2, 61, 'campus', (0.0, 0.0, 0.0))
    cmd = v.next_command(car, tmp_path / 'red.yaml', 'campus', ['web_port:=9000'])
    assert [a for a in cmd if a.startswith('web_port')] == ['web_port:=9000']


def test_on_the_road_the_next_car_waits_behind_not_in_the_oncoming_lane():
    assert v.start_of((0.0, 0.0, 0.0), 2, 'road') == pytest.approx((-8.0, 0.0, 0.0))
    x, y, yaw = v.start_of((5.0, 5.0, math.pi / 2), 3, 'road')
    assert (x, y, yaw) == pytest.approx((5.0, -11.0, math.pi / 2))


def test_the_next_car_drives_in_the_first_ones_world():
    assert v.world_named('/x/share/aav_sim_models/worlds/road.sdf') == 'road'
    assert v.world_named('/repo/maps/campus/campus.sdf') == 'campus'
    assert v.world_named('/repo/maps/lot-a/world.sdf') == '/repo/maps/lot-a/world.sdf'
    assert v.world_named('') == 'campus'


def test_the_names_go_with_the_colours():
    assert len(v.NAMES) == v.vc.MOST == len(set(v.NAMES))


def test_check_looks_for_a_stand_in_on_this_computer_and_the_car_on_the_network():
    text = (v.vc.ROOT / 'tools/check.sh').read_text()
    network = [line for line in text.splitlines() if 'exec tools/ros.sh python3' in line]
    assert len(network) == 1 and network[0].strip().startswith('car)')
    assert 'exec tools/ros.sh --local python3' in text
