"""
Which place the car is in, and which maps that place has (docs/car-day.md, "Pick the place").

One folder of maps (`~/aav/maps` on the Orin, `maps/` in the repository), one place a folder:

| Place | Its folder | Made by |
|---|---|---|
| lab | `scenes/lab/` | the page's Lab, BAKE |
| hall | `scenes/hall/` | the page's Hall, BAKE |
| campus | `campus/` (NDT's whole cloud: `ndt/campus.pcd`) | `pixi run campus`, `--to-orin` |
| lot, and any other area | `<name>/` | `pixi run map-area <name> bags/...` |

The web page writes a person's pick to `pick_file()`, then starts the car's programs again;
`car.launch.py place:=page` reads it and gives every map of that place, and **no map of any
other**: a layer the place doesn't have is off, never the campus's. A map typed by hand still
wins, and is said. The pick is kept in the computer's run folder, so a power cycle forgets it:
after one, nobody has said where the car is.

No ROS here. The page lists the places by running this file: `python3 place.py --page --maps DIR`.
"""

import argparse
import json
import math
import os
from pathlib import Path
import re

MAPS = '~/aav/maps'
NAME = re.compile(r'[A-Za-z0-9][A-Za-z0-9_-]{0,63}')
# The folders in maps/ that are no place of their own.
NOT_PLACES = ('drives', 'ndt', 'osm', 'places', 'scenes', 'streets', 'carla')
WORDS = {'lab': 'the lab', 'hall': 'the hall', 'lot': 'the test track (the lot)',
         'campus': 'the campus'}
ORDER = tuple(WORDS)
# Each layer: its words, and the files that may hold it, best first, in the place's folder.
LAYERS = {
    'ndt': ("the lidar's map (NDT)", ('ndt.pcd', 'ndt/ndt.pcd')),
    'ndt_chunks': ("the lidar's map in tiles", ('chunks/ndt',)),
    'occupancy': ("the planner's map (walls)", ('map2d.yaml', 'ndt/map2d.yaml', 'campus.yaml')),
    'lanes': ('the lanes and stop lines', ('lanes.yaml',)),
    'scene': ('the empty room (what is always there)', ('scene.yaml',)),
}
# What each place can't do without, and the job that makes it (docs/steps-*.md).
NEEDS = {
    'lab': (('scene', 'B6', 'record the empty lab and BAKE it'),),
    'hall': (('ndt', 'H2', 'record the hall (H1), then BAKE it'),
             ('occupancy', 'H2', 'the same BAKE makes it')),
    'lot': (('ndt', 'P2', 'record the lot (P1), then map-area lot'),
            ('occupancy', 'P2', 'the same map-area makes it')),
    'campus': (('ndt', 'R2', 'pixi run campus --to-orin, then our own drives'),
               ('occupancy', 'R2', 'pixi run campus --to-orin'),
               ('lanes', 'R3', 'pixi run campus --to-orin')),
}
ELSEWHERE = (('ndt', 'R2', 'record it (R1), then map-area'),
             ('occupancy', 'R2', 'the same map-area makes it'))
# The launch arguments a place sets, each with the value that means "nobody typed one".
UNSET = {'ndt': 'false', 'ndt_map': '', 'ndt_chunks': '', 'map': '', 'lane_map': '',
         'amcl': 'false', 'amcl_map': ''}


def checked(name):
    """Return `name` if it can be a place's name, or raise ValueError."""
    name = str(name).strip()
    if not NAME.fullmatch(name):
        raise ValueError(f'place {name!r}: letters, digits, - and _ only')
    return name


def folder(maps, name):
    """Return the place's folder."""
    maps = Path(maps).expanduser()
    return maps / 'scenes' / name if name in ('lab', 'hall') else maps / name


def layers(maps, name):
    """Return the layers this place has: {layer: its file or folder}."""
    maps, home = Path(maps).expanduser(), folder(maps, checked(name))
    found = {}
    for layer, (_, names) in LAYERS.items():
        paths = [home / n for n in names]
        if name == 'campus' and layer == 'ndt':
            paths.append(maps / 'ndt' / 'campus.pcd')
        here = next((p for p in paths if p.exists()), None)
        if here is not None:
            found[layer] = str(here)
    return found


def missing(name, has):
    """Return what this place should have and doesn't: [{what, job, how}]."""
    return [{'what': LAYERS[layer][0], 'job': job, 'how': how}
            for layer, job, how in NEEDS.get(name, ELSEWHERE)
            if layer not in has and not (layer == 'ndt' and 'ndt_chunks' in has)]


def listing(maps):
    """Return every place, with what it has and lacks: the four known ones first."""
    maps = Path(maps).expanduser()
    names = list(ORDER)
    for path in sorted(maps.iterdir()) if maps.is_dir() else ():
        # A copy beside the real one (campus-before-27dec) is a map no person picks here.
        if (path.is_dir() and NAME.fullmatch(path.name) and path.name not in NOT_PLACES
                and path.name not in names and '-before-' not in path.name
                and 'ndt' in layers(maps, path.name)):
            names.append(path.name)
    out = []
    for name in names:
        has = layers(maps, name)
        out.append({'id': name, 'words': WORDS.get(name, name.replace('_', ' ')),
                    'has': [LAYERS[k][0] for k in has], 'missing': missing(name, has),
                    # Pickable with anything at all: the rest is off, and said.
                    'can': bool(has)})
    return out


def arguments(name, maps):
    """Return the launch arguments that give the car this place's maps and no other's."""
    has = layers(maps, name)
    ndt = 'ndt' in has or 'ndt_chunks' in has
    amcl = name == 'hall' and 'occupancy' in has and ndt    # AMCL beside NDT, a check only
    return {
        'ndt': 'true' if ndt else 'false',
        'ndt_map': has.get('ndt', ''),
        # A cloud of a whole campus is big: its tiles where there are some.
        'ndt_chunks': (has['ndt_chunks'] if 'ndt_chunks' in has
                       and (name == 'campus' or 'ndt' not in has) else 'off'),
        'map': has.get('occupancy', ''),
        'lane_map': has.get('lanes', 'none'),
        'amcl': 'true' if amcl else 'false',
        'amcl_map': has['occupancy'] if amcl else '',
    }


def apply(given, name, maps, start=(0.0, 0.0, 0.0)):
    """
    Return (the arguments to change, the ones a person typed that win over the place's).

    given: the launch arguments as they are ({name: value}), UNSET's among them.
    """
    changes, by_hand = {}, []
    for key, value in arguments(name, maps).items():
        now = str(given.get(key, UNSET[key])).strip()
        if now.lower() == UNSET[key]:
            changes[key] = value
        elif now != value:
            by_hand.append(f'{key}:={now}')
    for key, value in zip(('start_x', 'start_y', 'start_yaw'), start):
        try:
            untouched = float(given.get(key) or 0.0) == 0.0
        except ValueError:
            untouched = False
        if untouched:
            changes[key] = str(value)
        elif float(given[key]) != value:
            by_hand.append(f'{key}:={given[key]}')
    return changes, by_hand


def pick_file(environ=None):
    """Return where a person's pick is kept: gone after a power cycle ('' if nowhere is)."""
    run = (os.environ if environ is None else environ).get('XDG_RUNTIME_DIR', '')
    return os.path.join(run, 'aav', 'place.json') if run else ''


def read_pick(path):
    """
    Return the pick as (place, (x, y, yaw)), or None with none there.

    A file that can't be read is an error, not "no pick": the car would start on another
    place's maps while a person thinks they picked one.
    """
    if not path or not os.path.exists(path):
        return None
    try:
        pick = json.loads(Path(path).read_text())
        start = tuple(float(v) for v in pick.get('start', (0.0, 0.0, 0.0)))
        if len(start) != 3 or not all(math.isfinite(v) for v in start):
            raise ValueError('start: x, y and the heading')
        return checked(pick['place']), start
    except (OSError, ValueError, KeyError, TypeError, AttributeError) as e:
        raise ValueError(f'the picked place ({path}) cannot be read: {e}. Pick again on the '
                         'page, or delete the file') from e


def chosen(asked, given, maps=MAPS, path=None):
    """
    Return (place, arguments to change, what a person typed that wins) for `place:=asked`.

    asked: `page` (the page's pick, if there is one), `none`, or a place by its name. None
    chosen: ('', {}, []), and the launch's own defaults stand, as before there were picks.
    """
    asked = str(asked).strip()
    if asked in ('', 'none'):
        return '', {}, []
    start = (0.0, 0.0, 0.0)
    if asked == 'page':
        pick = read_pick(pick_file() if path is None else path)
        if pick is None:
            return '', {}, []
        asked, start = pick
    changes, by_hand = apply(given, checked(asked), maps, start)
    return asked, changes, by_hand


def for_the_page(name, how, asked, by_hand=(), restart='', maps=MAPS):
    """
    Return web.launch.py's `place:=`: what this start gave the nodes, as JSON.

    how: `page` (picked there), `hand` (typed), `world` (a virtual car's) or `none`. asked:
    {kind: path}, what the nodes must say they loaded (/system/maps_loaded). restart: how
    the page starts the car's programs again: `systemd`, `garage:<port>:<car>`, or '' (it can't).
    """
    return json.dumps({'id': name, 'how': how, 'by_hand': list(by_hand), 'restart': restart,
                       'maps': str(Path(maps).expanduser()),
                       'asked': {k: str(v) for k, v in asked.items() if v}},
                      separators=(',', ':'))


def main(argv=None):
    """Print the places as JSON, for the web page."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    parser.add_argument('--maps', default=MAPS)
    parser.add_argument('--page', action='store_true', help='JSON, for aav_web')
    args = parser.parse_args(argv)
    places = listing(args.maps)
    if args.page:
        print(json.dumps(places))
        return
    for p in places:
        lacks = '; '.join(f'{m["what"]}: {m["how"]} (job {m["job"]})' for m in p['missing'])
        print(f'{p["id"]:12} {", ".join(p["has"]) or "nothing yet"}'
              + (f'   MISSING {lacks}' if lacks else ''))


if __name__ == '__main__':
    main()
