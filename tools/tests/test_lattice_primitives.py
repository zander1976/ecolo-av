"""lattice_primitives: the committed primitives still fit the car and Nav2's maps."""

import copy
import json
import math

import lattice_primitives as lp

V = lp.vehicle.load(lp.VEHICLE)['vehicle']


def committed():
    with open(lp.OUT) as f:
        return json.load(f)


def test_the_committed_file_fits_vehicle_yaml_and_the_maps():
    # Fails after a change to the wheelbase, the steering lock or a map's cells:
    # run pixi run python3 tools/lattice_primitives.py and commit what it writes.
    lattice = committed()
    assert lp.problems(lattice, V, lp.nav2_resolution()) == []
    assert lattice['lattice_metadata']['num_of_headings'] == lp.HEADINGS


def test_no_primitive_turns_tighter_than_the_planners_radius():
    lattice = committed()
    radius = lattice['lattice_metadata']['turning_radius']
    arcs = [p['trajectory_radius'] for p in lattice['primitives'] if p['trajectory_radius']]
    assert arcs and min(arcs) >= radius - lp.TOLERANCE
    # ... and so wider than the car's own full lock, which the follower then has to spare.
    assert min(arcs) > lp.vehicle.min_turning_radius(V)


def test_every_heading_has_moves_forward_and_a_turn():
    lattice = committed()
    every = set(range(lattice['lattice_metadata']['num_of_headings']))
    starts = {p['start_angle_index'] for p in lattice['primitives']}
    turns = {p['start_angle_index'] for p in lattice['primitives']
             if p['end_angle_index'] != p['start_angle_index']}
    assert starts == every and turns == every


def test_a_heading_with_no_turn_is_caught():
    # As the 32-heading set was from east, north, west and south (30 Oct).
    lattice = copy.deepcopy(committed())
    lattice['primitives'] = [p for p in lattice['primitives']
                             if p['start_angle_index'] != 0
                             or p['end_angle_index'] == 0]
    found = lp.problems(lattice, V, 0.25)
    assert len(found) == 1 and 'no turn from heading(s) [0]' in found[0]


def test_a_stale_radius_or_resolution_is_caught():
    lattice = copy.deepcopy(committed())
    lattice['lattice_metadata']['turning_radius'] = 1.0
    lattice['lattice_metadata']['grid_resolution'] = 0.05
    found = lp.problems(lattice, V, 0.25)
    assert len(found) == 2 and 'turning radius' in found[0] and 'cells' in found[1]


def test_the_config_is_the_planners_radius_on_the_maps_cells():
    cfg = lp.config(V, 0.25)
    assert cfg['motion_model'] == 'ackermann' and cfg['grid_resolution'] == 0.25
    assert math.isclose(cfg['turning_radius'], lp.vehicle.plan_turning_radius(V), abs_tol=1e-3)
    assert (cfg['num_of_headings'], cfg['stopping_threshold']) == (16, 5)
