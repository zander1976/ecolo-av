"""The place picked on the page: its maps, all of them, and never another place's."""

import json

from aav_description import place
import pytest


def made(maps, *files):
    for f in files:
        path = maps / f
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text('x')
    return maps


def test_the_hall_gets_its_maps_and_none_of_the_campuss(tmp_path):
    made(tmp_path, 'scenes/hall/ndt/ndt.pcd', 'scenes/hall/ndt/map2d.yaml', 'campus/lanes.yaml')
    got = place.arguments('hall', tmp_path)
    assert got['ndt'] == 'true' and got['ndt_map'].endswith('scenes/hall/ndt/ndt.pcd')
    assert got['map'].endswith('hall/ndt/map2d.yaml') and got['amcl_map'] == got['map']
    # Not '' : the car's default for an empty lane_map is the campus's.
    assert got['lane_map'] == 'none' and got['ndt_chunks'] == 'off'


def test_the_campus_takes_its_tiles(tmp_path):
    made(tmp_path, 'campus/chunks/ndt/0_0.pcd', 'campus/campus.yaml', 'campus/lanes.yaml',
         'ndt/campus.pcd')
    got = place.arguments('campus', tmp_path)
    assert got['ndt_chunks'].endswith('campus/chunks/ndt')
    assert got['ndt_map'].endswith('ndt/campus.pcd') and got['lane_map'].endswith('lanes.yaml')
    assert got['amcl'] == 'false'
    # An area with both: the whole map.
    made(tmp_path, 'lot/ndt.pcd', 'lot/chunks/ndt/0_0.pcd')
    assert place.arguments('lot', tmp_path)['ndt_chunks'] == 'off'


def test_a_place_with_no_map_says_which_job_makes_it(tmp_path):
    lot = next(p for p in place.listing(tmp_path) if p['id'] == 'lot')
    assert not lot['can'] and [m['job'] for m in lot['missing']] == ['P2', 'P2']
    assert place.arguments('lot', tmp_path)['ndt'] == 'false'


def test_every_mapped_area_is_a_place_but_not_the_other_folders(tmp_path):
    made(tmp_path, 'mackenzie/ndt.pcd', 'ndt/ndt.pcd', 'streets/x', 'empty/x',
         'campus-before-27dec/ndt.pcd')
    ids = [p['id'] for p in place.listing(tmp_path)]
    assert ids == ['lab', 'hall', 'lot', 'campus', 'mackenzie']
    assert [p['id'] for p in place.listing(tmp_path / 'none')] == list(place.ORDER)


def test_a_map_typed_by_hand_wins_and_is_said(tmp_path):
    made(tmp_path, 'lot/ndt.pcd')
    changes, by_hand = place.apply(
        {**place.UNSET, 'ndt_map': '/tmp/other.pcd', 'start_x': '3'}, 'lot', tmp_path)
    assert 'ndt_map' not in changes and changes['ndt'] == 'true'
    assert by_hand == ['ndt_map:=/tmp/other.pcd', 'start_x:=3']


def test_the_pick_is_read_with_where_the_car_stands(tmp_path):
    made(tmp_path, 'lot/ndt.pcd')
    pick = tmp_path / 'place.json'
    assert place.chosen('page', {}, tmp_path, str(pick)) == ('', {}, [])
    pick.write_text(json.dumps({'place': 'lot', 'start': [1, 2, 0.5]}))
    name, changes, by_hand = place.chosen('page', {}, tmp_path, str(pick))
    assert name == 'lot' and changes['start_x'] == '1.0' and changes['start_yaw'] == '0.5'
    assert not by_hand
    assert place.chosen('none', {}, tmp_path, str(pick))[0] == ''


@pytest.mark.parametrize('text', ['', '{}', '{"place": "../etc"}', '[]',
                                  '{"place": "lot", "start": [1]}',
                                  '{"place": "lot", "start": [1, 2, NaN]}'])
def test_a_pick_that_cannot_be_read_stops_the_start(tmp_path, text):
    pick = tmp_path / 'place.json'
    pick.write_text(text)
    with pytest.raises(ValueError, match='cannot be read'):
        place.read_pick(str(pick))


def test_a_power_cycle_forgets_the_pick():
    # The run folder is in memory, emptied at every start of the computer.
    assert place.pick_file({'XDG_RUNTIME_DIR': '/run/user/1000'}) == \
        '/run/user/1000/aav/place.json'
    assert place.pick_file({}) == ''
