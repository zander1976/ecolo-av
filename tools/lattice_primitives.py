#!/usr/bin/env python3
"""
Make the car's motion primitives for our State Lattice planner, by Nav2's generator.

The planner is ours (planner:=own).

Run it with pixi run python3 tools/lattice_primitives.py [option] (no pixi task):

    (no option)       writes the file below, and its picture
    --check           are the committed files still right for the car?

SmacPlannerLattice joins short car-shaped moves ("primitives") into a path. Nav2 ships
primitives only for small robots (0.5 m and 1 m turning radius at 5 cm cells); ours turns
no tighter than vehicle.plan_turning_radius (3.59 m today) and Nav2's map has 25 cm
cells. So this runs Nav2's own generator (vendor/ros2-src/.../nav2_smac_planner/
lattice_primitives, Apache-2.0, at the commit in vendor/ros2-src.repos) with:

  motion_model        ackermann: forward moves; Nav2 adds the same moves backwards only
                      when allow_reverse_expansion is true (reversing:=true)
  turning_radius      vehicle.plan_turning_radius: the car's full lock, PLAN_TURN_MARGIN
                      wider, the same radius the Hybrid planner plans with
  grid_resolution     the maps' resolution (aav_navigation/maps/*.yaml: all 0.25 m). The
                      planner needs it equal to the global costmap's
  num_of_headings     16, the generator's own advice. 32 was tried (30 Oct: slower plans,
                      no better path) and taken out on 29 Dec
  stopping_threshold  5, the same. (32 headings needed 10: at 5 they had no turn at all
                      from east, north, west and south)

Out: ros/plan/aav_navigation/config/lattice_ackermann.json (the planner's file) and
docs/img/lattice-primitives.png (every primitive, from the generator's own picture).

Reverse moves are not in the file: the generator's ackermann model writes forward moves
only, and Nav2 adds each one backwards when allow_reverse_expansion is true, which the
launch sets with reversing:=true (vehicle.nav2_tuned).

The generator needs numpy, matplotlib and Rtree. Rtree isn't in our environment, so it
runs in a throwaway one: `pixi exec` (nothing changes in pixi.lock). It needs
`pixi run get vendor` first, for the generator's source.
--check needs neither: it compares the committed file's turning radius and cells with
vehicle.yaml and the maps (tools/tests/test_lattice_primitives.py runs it).
"""

import argparse
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time

from _source_tree import ROOT
from aav_description import vehicle
import yaml

GENERATOR = os.path.join(ROOT, 'vendor', 'ros2-src', 'ecosystem', 'navigation2',
                         'nav2_smac_planner', 'lattice_primitives')
VEHICLE = os.path.join(ROOT, 'ros', 'bringup', 'aav_description', 'config', 'vehicle.yaml')
MAPS = os.path.join(ROOT, 'ros', 'plan', 'aav_navigation', 'maps')
CONFIG = os.path.join(ROOT, 'ros', 'plan', 'aav_navigation', 'config')
HEADINGS = vehicle.LATTICE_HEADINGS
OUT = os.path.join(CONFIG, vehicle.LATTICE_FILE)
PICTURE = os.path.join(ROOT, 'docs', 'img', 'lattice-primitives.png')
STOPPING = 5            # the generator's stopping_threshold (above)
# The throwaway environment's packages (conda-forge), for `pixi exec`.
SPECS = ('python=3.12', 'numpy', 'matplotlib-base', 'rtree')
# AMCL's own map is finer (5 cm), but only AMCL reads it, never Nav2's planner.
NOT_NAV2 = ('example_lot_amcl.yaml',)
TOLERANCE = vehicle.LATTICE_TOLERANCE   # m: the file's radius against vehicle.yaml's


def nav2_resolution(maps=MAPS):
    """Return the one resolution (m) of every map Nav2 plans on; raise if they differ."""
    found = {}
    for name in sorted(os.listdir(maps)):
        if name.endswith('.yaml') and not name.endswith('.spec.yaml') and name not in NOT_NAV2:
            with open(os.path.join(maps, name)) as f:
                found[name] = float(yaml.safe_load(f)['resolution'])
    if len(set(found.values())) != 1:
        raise ValueError(f'the maps differ in resolution ({found}): the lattice needs one')
    return next(iter(found.values()))


def config(v, resolution):
    """Return the generator's config.json for the car `v` (vehicle.yaml's vehicle)."""
    return {'motion_model': 'ackermann',
            'turning_radius': round(vehicle.plan_turning_radius(v), 3),
            'grid_resolution': resolution,
            'stopping_threshold': STOPPING,
            'num_of_headings': HEADINGS}


def problems(lattice, v, resolution):
    """Return what is wrong with a primitives file (loaded) for this car and these maps."""
    # The same check navigation.launch.py makes before it starts the lattice planner.
    out = vehicle.lattice_problems(lattice['lattice_metadata'], v, resolution)
    if not lattice.get('primitives'):
        out.append('no primitives')
    # A heading with only a straight move is a dead end: the car could never turn off it.
    turns = {p['start_angle_index'] for p in lattice.get('primitives', [])
             if p['end_angle_index'] != p['start_angle_index']}
    stuck = sorted(set(range(lattice['lattice_metadata']['num_of_headings'])) - turns)
    if lattice.get('primitives') and stuck:
        out.append(f'no turn from heading(s) {stuck}: raise the stopping threshold')
    return out


def generate(cfg):
    """Run Nav2's generator on `cfg` in a throwaway environment; write its file, picture."""
    if not os.path.isfile(os.path.join(GENERATOR, 'generate_motion_primitives.py')):
        sys.exit(f'No generator at {GENERATOR}: run `pixi run get vendor` first')
    # Its config and pictures in a folder of our own; the source stays read-only.
    work = tempfile.mkdtemp(prefix='lattice_')
    try:
        path = os.path.join(work, 'config.json')
        with open(path, 'w') as f:
            json.dump(cfg, f, indent=2)
        command = ['pixi', 'exec'] + [a for s in SPECS for a in ('--spec', s)] + [
            'python', os.path.join(GENERATOR, 'generate_motion_primitives.py'),
            '--config', path, '--output', OUT,
            '--visualizations', os.path.join(work, 'pictures')]
        print(' '.join(command), flush=True)
        # From the work folder: the generator writes nothing beside its own source.
        started = time.monotonic()
        subprocess.run(command, cwd=work, check=True)
        print(f'The generator took {time.monotonic() - started:.0f} s', flush=True)
        shutil.copyfile(os.path.join(work, 'pictures', 'all_trajectories.png'),
                        PICTURE)
    finally:
        shutil.rmtree(work, ignore_errors=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0].strip())
    parser.add_argument('--check', action='store_true',
                        help='only check the committed file against vehicle.yaml and the maps')
    args = parser.parse_args()
    v = vehicle.load(VEHICLE)['vehicle']
    resolution = nav2_resolution()
    if not args.check:
        generate(config(v, resolution))
    with open(OUT) as f:
        lattice = json.load(f)
    wrong = problems(lattice, v, resolution)
    meta = lattice['lattice_metadata']
    if meta.get('num_of_headings') != HEADINGS:
        wrong.append(f"{meta.get('num_of_headings')} headings, not {HEADINGS}")
    for line in wrong:
        print(f'FAIL  {os.path.relpath(OUT, ROOT)}: {line}. '
              'Run pixi run python3 tools/lattice_primitives.py')
    if not wrong:
        print(f"OK    {os.path.relpath(OUT, ROOT)}: {len(lattice['primitives'])} "
              f"primitives, radius {meta['turning_radius']} m, cells "
              f"{meta['grid_resolution']} m, {meta['num_of_headings']} headings, "
              f'{os.path.getsize(OUT) / 1024:.0f} kB')
    return 1 if wrong else 0


if __name__ == '__main__':
    sys.exit(main())
