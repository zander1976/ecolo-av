#!/usr/bin/env python3
"""
Carleton's campus for Ravensim, our costmap and NDT, from OpenStreetMap.

    pixi run campus              download the map if it's missing, then build maps/campus/
    pixi run campus --osm FILE   build from another .osm (tools/get_carla_osm.sh makes one)
    pixi run sim world:=campus   drive on it
    pixi run campus --to-orin [HOST]   copy the world to the Orin's ~/aav/maps/campus/
                                 (the stands model, aav_stands; builds it first if missing)

It makes, in maps/campus/ (not in git; this tool makes it again):

    campus.sdf            the world: pavement, grass, kerbs, buildings, trees
    meshes/, textures/    what the world draws, with bump maps
    campus.pgm, .yaml     one Nav2 map of the whole campus: only roads and lots are free
    place.yaml            where the car starts, what went in, the OpenStreetMap credit
    lanes.yaml            the painted roads' centre lines and widths, to score lane keeping;
                          also the lane map (aav_description lane_map.py); their lanes and
                          centre lines, and each stop line's length, for the pretty
                          pictures' road paint (camera_core::paint); sides: (the unpainted
                          roads, where an edge line breaks) and stalls: (the lots' lines)
    objects.yaml          its buildings, fences and trees: the truth label-drive scores by
    lamps.yaml            its street lamps (OpenStreetMap's highway=street_lamp): drawn by the
                          views only, no body (the lidar and NDT never see them); also
                          chunks/lamps/, one file a chunk
    campus.osm            the roads as a Lanelet2 map (tools/campus_lanelet.py)
    chunks/               RavenTiles: each 64 m chunk's costmap, NDT points, lanes, stop
                          lines and objects (docs/map-tiles.md); cells/, the static 1 m
                          cubes the views draw (tools/map_cells.py)

and maps/ndt/campus.pcd: NDT's map, **a guess** sampled from the same shapes. A real drive
replaces it (pixi run ndt-map build); a drive suggests changes and a person accepts them.

What's measured and what's guessed:

    | From OpenStreetMap            | Guessed here                               |
    |-------------------------------|--------------------------------------------|
    | where everything is, its      | building heights without a tag, road       |
    | shape, most road widths       | widths without a tag, where kerbs run,     |
    |                               | tree sizes, trees inside woods, all looks  |
    |                               | but 49 buildings' (below)                  |

Carleton's own buildings look as photos show them: tools/campus_buildings.yaml (facts read
off Carleton's pages and Wikimedia Commons, keyed by OpenStreetMap way) gives each its wall
material, colour, storeys, roof and windows. Their colour goes in the mesh's corners
(`v x y z r g b`), times a grey picture per material and window pattern; their glass is the
picture's alpha 0 (world_look's facade material draws it with the sky in it).

The campus's shape (Ben, 5 Nov): everything that isn't pavement is a foot up, held in by a
concrete kerb, with grass on top. So a kerb runs along every edge of every road and lot.

The data is (c) OpenStreetMap contributors, under the ODbL: whatever shows it must say so.
No ROS here: tools/tests/test_campus_world.py tests the maths.
"""

import argparse
from dataclasses import dataclass, field
import hashlib
import math
from pathlib import Path
import random
import shutil
import subprocess
import sys
from xml.etree import ElementTree

from _source_tree import ROOT
from aav_carla.frames import geodetic_to_enu
from aav_carla.georef import CARLETON
import campus_lanelet
import cv2
from ndt_map import write_pcd
import numpy as np
from PIL import Image
import yaml

NAVSAT = ROOT / 'ros' / 'localization' / 'aav_localization' / 'config' / 'navsat.yaml'
OSM = ROOT / 'maps' / 'carla' / 'carleton.osm'
# The water round the campus, each shape whole (tools/get_carla_osm.sh --water).
WATER_OSM = ROOT / 'maps' / 'carla' / 'carleton-water.osm'
OUT = ROOT / 'maps' / 'campus'
NDT_OUT = ROOT / 'maps' / 'ndt' / 'campus'

CELL = 0.25            # m: one cell of Nav2's map, the same as the test lot's
KERB_HEIGHT = 0.30     # m: "foot tall" (Ben, 5 Nov)
KERB_TOP = 0.30        # m wide on top, from its face back into the grass
KERB_CHAMFER = 0.04    # m: the face's top edge cut at 45 degrees, as a cast kerb's
KERB_SMOOTH = 0.6      # m: the pavement's 0.25 m cells smoothed along the edge, so a kerb
KERB_TOLERANCE = 0.03  # runs on in one smooth line round a bend, then straightened to this
# The verge: a strip of the grass's own picture laid behind the kerb, out to VERGE_REACH
# from its face (less where the grass is narrower: it stops halfway across), so the grass's
# square cells never meet the kerb; the cells nearer the pavement than GRASS_CLEAR go.
VERGE_REACH = 0.9      # m
GRASS_CLEAR = 0.45     # m
SPECK = 4.0            # m²: a patch of grass or pavement smaller is the other's (drawn only)
NDT_SPACING = 0.33     # m between the guessed map's points: 9 to a square metre of wall
NDT_FLOOR = 0.45       # m: above the grass (aav_sim_models worlds.CAMPUS_NDT_FLOOR)
NDT_CEILING = 16.0     # m: the lidar's top beam (15 degrees) reaches about this at its 45 m
START_LOT = 'P4'       # the car's first home: a lot beside the datum
SIMPLIFY_OVER = 400    # corners: rings longer than this are simplified to SIMPLIFY_TO metres
SIMPLIFY_TO = 1.0
WOOD_TREE_SPACING = 9.0  # m between the trees scattered in a wood
MAX_WOOD_TREES = 5000
ROW_TREE_SPACING = 8.0   # m along a tree row
FLOOR_HEIGHT = 3.6     # m
DEFAULT_FLOORS = 3     # a building with no height in OpenStreetMap
# How Carleton's buildings look, read off photos: material, colour, storeys, roof, windows.
BUILDINGS = ROOT / 'tools' / 'campus_buildings.yaml'

# The heights of the layers, m. The car drives on z = 0; the rest of the campus is a kerb up.
BASE_Z = -0.08                       # the foot of every building
UNDER_Z = -0.05                      # the pavement under everything
LOT_Z, ROAD_Z, PAINT_Z = -0.03, -0.01, -0.005
GRASS_Z, PATH_Z, KERB_TOP_Z = KERB_HEIGHT, KERB_HEIGHT + 0.004, KERB_HEIGHT + 0.006
# What the raised ground is, cell by cell.
PAVEMENT, GRASS, GREEN_AREA, WATER_AREA = 0, 1, 2, 3

# The water (Ben, 5 Dec: "water on either side of the campus ... like a V"): the Rideau
# River and the Rideau Canal, a metre under the road, between upright banks.
WATER_Z = -1.0         # m: the water's surface
BANK_FOOT = -1.5       # m: the banks go on under it, so no gap shows at the waterline
WATER_REACH = 800.0    # m past the box: the water (and the land round it) to the V's point
OUTER_CELL = 1.0       # m: one cell of the land and water past the box
WATER_MAP_CELL = 2.0   # m: one pixel of textures/water_map.png
WATER_MAP_FAR = 127.5  # m: the farthest from a bank the map tells (its red at 255)
# What the water is (the map's green): the pretty pictures freeze each its own way.
WATER_KINDS = {'river': 85, 'canal': 170, 'pond': 255}

# Width of a road with no width tag, m.
ROAD_WIDTHS = {'trunk': 9.0, 'trunk_link': 6.0, 'primary': 9.0, 'primary_link': 6.0,
               'secondary': 8.0, 'secondary_link': 6.0, 'tertiary': 7.0, 'unclassified': 6.0,
               'residential': 6.0, 'service': 5.0}
LANE_WIDTH = 3.5       # m
# A lot's stalls (Ontario's usual: 2.7 m wide, 5.5 m deep), their white lines 10 cm wide.
STALL_EVERY, STALL_DEPTH, STALL_LINE = 2.7, 5.5, 0.10
# Roads with paint: a yellow dashed centre line, and a solid white line along each edge,
# EDGE_INSET in from it, so the lane finder sees both sides of the car's lane.
PAINTED = {'trunk', 'primary', 'secondary', 'tertiary'}
LINE_WIDTH = 0.15      # m: every painted line
EDGE_INSET = 0.5       # m: from the road's edge to its edge line's centre: tarmac each side
PATHS = {'footway', 'path', 'cycleway', 'pedestrian', 'steps'}
PATH_WIDTH = 2.0       # m
GREEN = {'grass', 'meadow', 'park', 'garden', 'pitch', 'playground', 'allotments', 'farmland'}
WOOD = {'forest', 'wood'}
BARRIERS = {'fence': 1.5, 'wall': 2.0, 'retaining_wall': 1.0, 'hedge': 1.5}
# Street lamps (OpenStreetMap's highway=street_lamp, 868 round Carleton): where each stands
# is OpenStreetMap's; its height its `height` tag, else its mount's usual (guessed). A bent
# mast's arm reaches LAMP_ARM over the nearest road. Drawn only, by the views: no body, so
# neither the lidar nor NDT's map sees them. With none in the map, one every LAMP_EVERY m
# along each drivable road, on alternating sides (guessed: tools/campus_world.py says so).
LAMP_HEIGHTS = {'bent_mast': 9.0, 'straight_mast': 6.0, 'wall': 4.0}
LAMP_HEIGHT = 6.0      # m: a lamp with neither a height nor a mount
LAMP_ARM = 1.5         # m: a bent mast's arm
LAMP_ROAD_REACH = 25.0  # m: a road farther than this gets no arm (a lamp in a lot or on a path)
LAMP_EVERY = 30.0      # m, the guess's spacing


@dataclass
class Area:
    """A filled shape: its tags, its outer ring and its holes, in metres."""

    tags: dict
    ring: list
    holes: list = field(default_factory=list)
    key: str = ''


@dataclass
class Line:
    """A line on the map: its tags and its points, in metres."""

    tags: dict
    points: list


@dataclass
class Campus:
    """What the map holds, sorted by what the world does with it."""

    areas: list = field(default_factory=list)
    lines: list = field(default_factory=list)
    trees: list = field(default_factory=list)
    lamps: list = field(default_factory=list)   # (at, tags): highway=street_lamp


def join_rings(ways):
    """Join a relation's ways end to end into closed rings; an open one is dropped."""
    rings, left = [], [list(w) for w in ways if len(w) >= 2]
    while left:
        ring = left.pop()
        grew = True
        while grew and ring[0] != ring[-1]:
            grew = False
            for i, way in enumerate(left):
                if way[0] == ring[-1]:
                    ring += way[1:]
                elif way[-1] == ring[-1]:
                    ring += way[-2::-1]
                elif way[-1] == ring[0]:
                    ring = way[:-1] + ring
                elif way[0] == ring[0]:
                    ring = way[:0:-1] + ring
                else:
                    continue
                left.pop(i)
                grew = True
                break
        if ring[0] == ring[-1] and len(ring) >= 4:
            rings.append(ring)
    return rings


def read_osm(path, project):
    """Read an .osm file into Campus; project(lat, lon) gives metres east and north."""
    root = ElementTree.parse(path).getroot()
    campus, nodes, ways = Campus(), {}, {}

    def tags_of(element):
        return {t.get('k'): t.get('v') for t in element.iter('tag')}

    for node in root.iter('node'):
        at = project(float(node.get('lat')), float(node.get('lon')))
        nodes[node.get('id')] = at
        tags = tags_of(node)
        if tags.get('natural') == 'tree':
            campus.trees.append(at)
        elif tags.get('highway') == 'street_lamp':
            campus.lamps.append((at, tags))
    for way in root.iter('way'):
        points = [nodes[nd.get('ref')] for nd in way.iter('nd') if nd.get('ref') in nodes]
        ways[way.get('id')] = points
        tags = tags_of(way)
        if len(points) >= 4 and points[0] == points[-1] and not is_line(tags):
            campus.areas.append(Area(tags, points, key=f'w{way.get("id")}'))
        elif len(points) >= 2:
            campus.lines.append(Line(tags, points))
    for relation in root.iter('relation'):
        tags = tags_of(relation)
        if tags.get('type') != 'multipolygon':
            continue
        members = list(relation.iter('member'))
        part = [m for m in members if m.get('type') == 'way']
        outers = join_rings(ways.get(m.get('ref'), []) for m in part if m.get('role') == 'outer')
        inners = join_rings(ways.get(m.get('ref'), []) for m in part if m.get('role') == 'inner')
        for number, ring in enumerate(outers):
            campus.areas.append(Area(tags, ring, inners if number == 0 else [],
                                     key=f'r{relation.get("id")}.{number}'))
    return campus


def is_line(tags):
    """Return True for a closed way that's a loop of road, kerb or fence, not a filled shape."""
    if tags.get('area') == 'yes':
        return False
    return 'highway' in tags or 'barrier' in tags or 'railway' in tags


def below_ground(tags):
    """Return True for what OpenStreetMap puts under the ground or indoors: Carleton's tunnels."""
    try:
        layer = int(tags.get('layer', '0'))
    except ValueError:
        layer = 0
    return (layer < 0 or tags.get('tunnel') not in (None, 'no') or tags.get('indoor') == 'yes'
            or tags.get('location') == 'underground' or tags.get('highway') == 'corridor')


def signed_area(ring):
    """Return a ring's area, m^2: positive when it goes anticlockwise."""
    points = open_ring(ring)
    return sum(a[0] * b[1] - b[0] * a[1]
               for a, b in zip(points, points[1:] + points[:1])) / 2.0


def open_ring(ring):
    """Return a ring without its repeated last point."""
    return list(ring[:-1]) if len(ring) > 1 and ring[0] == ring[-1] else list(ring)


def centroid(ring):
    """Return the mean of a ring's corners: good enough to say which box or lot it's in."""
    points = open_ring(ring)
    return (sum(p[0] for p in points) / len(points), sum(p[1] for p in points) / len(points))


def simplify(ring):
    """Return a very long ring (a river's bank) with far fewer corners."""
    if len(ring) <= SIMPLIFY_OVER:
        return ring
    points = np.array(open_ring(ring), dtype=np.float32).reshape(-1, 1, 2)
    fewer = cv2.approxPolyDP(points, SIMPLIFY_TO, True).reshape(-1, 2)
    return [tuple(map(float, p)) for p in fewer] + [tuple(map(float, fewer[0]))]


def triangulate(ring):
    """
    Cut a simple polygon into triangles, by clipping ears: a list of index triples.

    The indices are into open_ring(ring). A polygon that crosses itself (rare, in hand-drawn
    maps) gets the triangles found before the clipping stuck; the rest of it isn't drawn.
    """
    points = open_ring(ring)
    if len(points) < 3:
        return []
    order = list(range(len(points)))
    if signed_area(ring) < 0.0:
        order.reverse()

    def cross(a, b, c):
        return ((points[b][0] - points[a][0]) * (points[c][1] - points[a][1])
                - (points[b][1] - points[a][1]) * (points[c][0] - points[a][0]))

    triangles = []
    while len(order) > 3:
        for i, b in enumerate(order):
            a, c = order[i - 1], order[(i + 1) % len(order)]
            if cross(a, b, c) <= 1e-9:
                continue
            if any(p not in (a, b, c) and cross(a, b, p) >= 0.0 and cross(b, c, p) >= 0.0
                   and cross(c, a, p) >= 0.0 for p in order):
                continue
            triangles.append((a, b, c))
            order.pop(i)
            break
        else:
            return triangles
    triangles.append(tuple(order))
    return triangles


class Mesh:
    """
    Triangles for one material. Each face has its own corners, so its edges stay sharp.

    A corner may carry a colour (linear RGB, times the picture: a building's own tint);
    the file then writes it after the corner's position (`v x y z r g b`), white where a
    corner has none.
    """

    def __init__(self):
        self.vertices, self.uvs, self.normals, self.colours = [], [], [], []

    def triangle(self, a, b, c, uv_a, uv_b, uv_c, colour=None, normals=None):
        """Add one triangle, its corners anticlockwise from outside; normals: each corner's."""
        ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
        vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
        nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
        size = math.sqrt(nx * nx + ny * ny + nz * nz)
        if size < 1e-12:
            return
        normal = (nx / size, ny / size, nz / size)
        self.vertices += [a, b, c]
        self.uvs += [uv_a, uv_b, uv_c]
        self.normals += list(normals) if normals else [normal, normal, normal]
        self.colours += [colour] * 3

    def flat(self, ring, z, tile=1.0, colour=None):
        """Fill a polygon at height z, facing up; the texture repeats every `tile` metres."""
        points = open_ring(ring)
        for tri in triangulate(ring):
            a, b, c = (points[i] for i in tri)
            self.triangle((a[0], a[1], z), (b[0], b[1], z), (c[0], c[1], z),
                          (a[0] / tile, a[1] / tile), (b[0] / tile, b[1] / tile),
                          (c[0] / tile, c[1] / tile), colour)

    def wall(self, a, b, z0, z1, along=0.0, tile=(1.0, 1.0), colour=None, z1_b=None):
        """
        Add one upright rectangle from a to b, facing to the right of a -> b.

        z1_b: its top at b, if not z1 (a wall under a sloping or curved roof).
        """
        z1_b = z1 if z1_b is None else z1_b
        s0, s1 = along / tile[0], (along + math.dist(a, b)) / tile[0]
        v0, v1, v1_b = z0 / tile[1], z1 / tile[1], z1_b / tile[1]
        lo_a, lo_b = (a[0], a[1], z0), (b[0], b[1], z0)
        hi_a, hi_b = (a[0], a[1], z1), (b[0], b[1], z1_b)
        self.triangle(lo_a, lo_b, hi_b, (s0, v0), (s1, v0), (s1, v1_b), colour)
        self.triangle(lo_a, hi_b, hi_a, (s0, v0), (s1, v1_b), (s0, v1), colour)

    def prism_walls(self, ring, z0, z1, tile=(1.0, 1.0), colour=None):
        """Add the outside walls of a ring lifted from z0 to z1."""
        points = open_ring(ring)
        if signed_area(ring) < 0.0:
            points.reverse()
        along = 0.0
        for a, b in zip(points, points[1:] + points[:1]):
            self.wall(a, b, z0, z1, along, tile, colour)
            along += math.dist(a, b)

    def write(self, path):
        """Write a Wavefront OBJ."""
        coloured = any(c is not None for c in self.colours)
        with open(path, 'w') as out:
            if coloured:
                out.writelines(f'v {x:.3f} {y:.3f} {z:.3f} {r:.4f} {g:.4f} {b:.4f}\n'
                               for (x, y, z), (r, g, b) in
                               zip(self.vertices, (c or (1.0, 1.0, 1.0) for c in self.colours)))
            else:
                out.writelines(f'v {x:.3f} {y:.3f} {z:.3f}\n' for x, y, z in self.vertices)
            out.writelines(f'vt {u:.4f} {v:.4f}\n' for u, v in self.uvs)
            out.writelines(f'vn {x:.3f} {y:.3f} {z:.3f}\n' for x, y, z in self.normals)
            for i in range(1, len(self.vertices), 3):
                out.write(f'f {i}/{i}/{i} {i + 1}/{i + 1}/{i + 1} {i + 2}/{i + 2}/{i + 2}\n')


def strip_quads(points, width, corners=True, ends=()):
    """
    Return a line widened into rectangles; corners adds a many-sided disc at each bend.

    ends: the line's own end points that get a disc too: where it joins another road at an
    angle, so the two rectangles leave no wedge of grass between them.
    """
    half = width / 2.0
    shapes = []
    for a, b in zip(points, points[1:]):
        length = math.dist(a, b)
        if length < 1e-6:
            continue
        nx, ny = -(b[1] - a[1]) / length * half, (b[0] - a[0]) / length * half
        shapes.append([(a[0] - nx, a[1] - ny), (b[0] - nx, b[1] - ny),
                       (b[0] + nx, b[1] + ny), (a[0] + nx, a[1] + ny)])
    for p in (list(points[1:-1]) if corners else []) + list(ends):
        shapes.append([(p[0] + half * math.cos(t * math.pi / 6.0),
                        p[1] + half * math.sin(t * math.pi / 6.0)) for t in range(12)])
    return shapes


def road_joints(lines):
    """
    Return the end points (rounded to the mm) where a road meets another road.

    OpenStreetMap splits a road into ways (a new name, a bridge, a speed limit...); one ends
    where the next begins, and each is widened on its own. At an angle that left a wedge of
    grass on the outside of the bend, its point at the centre line: the kerb ran into the
    car's lane and the planner went round it, over the centre line (6 Dec, University Drive
    at (51, -415)). A disc there, as at a bend inside one way, closes it.
    """
    def key(p):
        return (round(p[0], 3), round(p[1], 3))
    seen = {}
    for i, points in enumerate(lines):
        for p in points:
            seen.setdefault(key(p), set()).add(i)
    return {key(p) for i, points in enumerate(lines) for p in (points[0], points[-1])
            if len(seen[key(p)]) > 1}


def straighten(points, tolerance=0.02):
    """Return a line without the points that lie on the way between their neighbours."""
    if len(points) < 3:
        return list(points)
    fewer = cv2.approxPolyDP(np.array(points, dtype=np.float32).reshape(-1, 1, 2),
                             tolerance, False).reshape(-1, 2)
    return [tuple(map(float, p)) for p in fewer]


def mitre_vectors(pts, closed=False):
    """
    Return each corner's way to its left, as a mitre.

    Scaled so a point d along it is d from both its segments (at most 3 d at a sharp
    bend). closed: the last corner joins the first.
    """
    def normal(a, b):
        length = math.dist(a, b)
        return (-(b[1] - a[1]) / length, (b[0] - a[0]) / length)

    ends = pts + pts[:1] if closed else pts
    normals = [normal(a, b) for a, b in zip(ends, ends[1:])]
    out = []
    for i in range(len(pts)):
        if closed:
            before, after = normals[i - 1], normals[i]
        else:
            before, after = normals[max(i - 1, 0)], normals[min(i, len(normals) - 1)]
        mx, my = before[0] + after[0], before[1] + after[1]
        length = math.hypot(mx, my)
        if length < 1e-6:          # a turn right back: keep the segment's own normal
            mx, my, length = before[0], before[1], 1.0
        mx, my = mx / length, my / length
        scale = min(1.0 / max(mx * after[0] + my * after[1], 1e-6), 3.0)
        out.append((mx * scale, my * scale))
    return out


def offset_line(points, d, closed=False):
    """
    Return a line moved d metres to its left (right if d < 0), corner by corner.

    Each corner moves along the mean of its two segments' left normals, scaled so both
    segments stay d away (a mitre), at most 3 d at a sharp bend. closed: a ring, given
    without its last point again, so its first corner is mitred too.
    """
    pts = [p for i, p in enumerate(points) if i == 0 or math.dist(p, points[i - 1]) > 1e-6]
    if closed:
        while len(pts) > 1 and math.dist(pts[0], pts[-1]) <= 1e-6:
            pts.pop()
    if len(pts) < 2:
        return list(pts)
    return [(p[0] + mx * d, p[1] + my * d)
            for p, (mx, my) in zip(pts, mitre_vectors(pts, closed))]


def edge_lines(points, width):
    """Return a painted road's two solid edge lines, as rectangles, EDGE_INSET in."""
    shift = width / 2.0 - EDGE_INSET
    return [shape for side in (1.0, -1.0)
            for shape in strip_quads(offset_line(points, side * shift), LINE_WIDTH)]


def dashes(points, width, on=3.0, off=6.0):
    """Return a road's centre line, as the rectangles of its dashes."""
    shapes, gone = [], 0.0
    period = on + off
    for a, b in zip(points, points[1:]):
        length = math.dist(a, b)
        if length < 1e-6:
            continue
        ux, uy = (b[0] - a[0]) / length, (b[1] - a[1]) / length
        start = (period - gone % period) % period
        while start < length:
            end = min(start + on, length)
            shapes += strip_quads([(a[0] + ux * start, a[1] + uy * start),
                                   (a[0] + ux * end, a[1] + uy * end)], width)
            start += period
        gone += length
    return shapes


class Grid:
    """Nav2's map being drawn: a picture of the box, with y going up."""

    def __init__(self, box, cell=CELL):
        self.west, self.south, east, north = box
        self.cell = cell
        self.width = int(round((east - self.west) / cell))
        self.height = int(round((north - self.south) / cell))
        self.free = np.zeros((self.height, self.width), dtype=np.uint8)

    def pixels(self, points):
        """Return points as a picture's coordinates, in OpenCV's shape."""
        at = np.asarray(points, dtype=np.float64)
        xs = (at[:, 0] - self.west) / self.cell
        ys = self.height - 1 - (at[:, 1] - self.south) / self.cell
        return np.round(np.stack([xs, ys], axis=1)).astype(np.int32).reshape(-1, 1, 2)

    def fill(self, ring, value):
        """Set every cell in a polygon: 1 free, 0 blocked."""
        cv2.fillPoly(self.free, [self.pixels(open_ring(ring))], int(value))

    def line(self, points, value, width=2):
        """Set every cell on a line."""
        cv2.polylines(self.free, [self.pixels(points)], False, int(value), width)

    def is_free(self, x, y):
        """Return True if a point is on the map and drivable."""
        col = int(round((x - self.west) / self.cell))
        row = int(round(self.height - 1 - (y - self.south) / self.cell))
        return (0 <= col < self.width and 0 <= row < self.height
                and bool(self.free[row, col]))

    def nearest_free(self, x, y, reach=60.0):
        """Return the nearest drivable point with room round it, or None."""
        wide = cv2.erode(self.free, np.ones((13, 13), np.uint8))
        rows, cols = np.nonzero(wide)
        if len(rows) == 0:
            return None
        xs = cols * self.cell + self.west
        ys = (self.height - 1 - rows) * self.cell + self.south
        distance = np.hypot(xs - x, ys - y)
        best = int(np.argmin(distance))
        return (float(xs[best]), float(ys[best])) if distance[best] <= reach else None

    def save(self, folder, name, datum):
        """Write the map's PGM and its YAML."""
        picture = np.where(self.free > 0, 254, 0).astype(np.uint8)
        with open(folder / f'{name}.pgm', 'wb') as out:
            out.write(f'P5\n{self.width} {self.height}\n255\n'.encode())
            out.write(picture.tobytes())
        (folder / f'{name}.yaml').write_text(
            f'# Carleton, {self.width} x {self.height} cells. tools/campus_world.py made it from '
            f'OpenStreetMap,\n# (c) OpenStreetMap contributors, ODbL. Datum: {datum}.\n'
            f'image: {name}.pgm\nmode: trinary\nresolution: {self.cell}\n'
            f'origin: [{self.west}, {self.south}, 0.0]\nnegate: 0\n'
            'occupied_thresh: 0.65\nfree_thresh: 0.25\n')


def on_mask(mask, grid, x, y):
    """Return whether a point is on a cell `mask` sets (False off the map)."""
    col = int(round((x - grid.west) / grid.cell))
    row = int(round(grid.height - 1 - (y - grid.south) / grid.cell))
    return 0 <= col < grid.width and 0 <= row < grid.height and bool(mask[row, col])


def all_inside(mask, grid, shape):
    """Return whether every corner of a shape is on a cell `mask` sets."""
    return all(on_mask(mask, grid, x, y) for x, y in shape)


def stall_lines(aisles, room, grid, every=STALL_EVERY, depth=STALL_DEPTH):
    """
    Return a lot's stall lines: ((x0, y0), (x1, y1)) each, square off its aisles.

    aisles: (points, width) each, the lots' aisles. room: the cells a stall may cover (the
    lot's free asphalt, off every road and aisle). Along each aisle segment, both sides, a
    line every `every` m from the aisle's edge `depth` m out, kept only where the stall it
    bounds lies wholly in `room` and clear of a stall already kept (two aisles' rows that
    would overlap). A row ends with its last whole stall.
    """
    lines = []
    taken = np.zeros_like(room)
    for points, width in aisles:
        for a, b in zip(points, points[1:]):
            length = math.dist(a, b)
            if length < every + 1.0:
                continue
            ux, uy = (b[0] - a[0]) / length, (b[1] - a[1]) / length
            for side in (1.0, -1.0):
                nx, ny = -uy * side, ux * side
                row = []
                t = 0.5
                while t <= length - 0.5:
                    base = (a[0] + ux * t + nx * (width / 2 + 0.2),
                            a[1] + uy * t + ny * (width / 2 + 0.2))
                    row.append((base, (base[0] + nx * depth, base[1] + ny * depth)))
                    t += every
                kept = []
                for (p0, p1), (q0, q1) in zip(row, row[1:]):
                    stall = [p0, p1, q1, q0]
                    # Checked a little in from the aisle's side: the road's cells there
                    # are rounded to the grid, so the stall's own foot may touch them.
                    foot = [(p[0] + nx * 0.5, p[1] + ny * 0.5) for p in (p0, q0)]
                    probe = [(p0[0] + (q1[0] - p0[0]) * f, p0[1] + (q1[1] - p0[1]) * f)
                             for f in (0.15, 0.5, 0.85)]
                    # Clear of the stalls already kept: its middle, its foot and its far
                    # corners (a little in), so two rows never cross at a corner.
                    tips = [(p[0] - nx * 0.3, p[1] - ny * 0.3) for p in (p1, q1)]
                    if (all_inside(room, grid, foot + [p1, q1] + probe)
                            and not any(on_mask(taken, grid, x, y)
                                        for x, y in probe + foot + tips)):
                        kept.append(stall)
                for stall in kept:
                    cv2.fillPoly(taken, [grid.pixels(stall)], 1)
                ends = {}
                for p0, p1, q1, q0 in kept:
                    ends[(round(p0[0], 3), round(p0[1], 3))] = (p0, p1)
                    ends[(round(q0[0], 3), round(q0[1], 3))] = (q0, q1)
                lines.extend(ends.values())
    return lines


def rectangles(mask):
    """
    Return a mask's True cells as few rectangles: (first col, end col, first row, end row).

    Each row is cut into runs, and a run the same as the row above's grows that rectangle.
    """
    done, open_runs = [], {}
    padded = np.zeros((mask.shape[0], mask.shape[1] + 2), dtype=np.int8)
    padded[:, 1:-1] = mask
    steps = np.diff(padded, axis=1)
    for row in range(mask.shape[0]):
        starts = np.flatnonzero(steps[row] == 1)
        ends = np.flatnonzero(steps[row] == -1)
        runs = set(zip(starts.tolist(), ends.tolist()))
        for run in set(open_runs) - runs:
            done.append((run[0], run[1], open_runs.pop(run), row))
        for run in runs - set(open_runs):
            open_runs[run] = row
    done.extend((run[0], run[1], first, mask.shape[0]) for run, first in open_runs.items())
    return done


def raised_ground(mesh, surface, value, grid, z, tile):
    """Add the cells of one kind of raised ground to a mesh, as flat rectangles."""
    for col0, col1, row0, row1 in rectangles(surface == value):
        west, east = grid.west + col0 * grid.cell, grid.west + col1 * grid.cell
        top = grid.south + (grid.height - row0) * grid.cell
        bottom = grid.south + (grid.height - row1) * grid.cell
        mesh.flat([(west, bottom), (east, bottom), (east, top), (west, top)], z, tile)


def pavement_edges(pavement, grid, smooth=KERB_SMOOTH, tolerance=KERB_TOLERANCE):
    """
    Return the edges of the pavement as closed lines, in metres: where the kerbs' faces go.

    Each runs with the grass on its left. The cells' steps are smoothed away along the edge
    (a Gaussian of `smooth` metres, round the ring), the line moved out half a cell to the
    cells' own edge, then straightened to within `tolerance`: a bend is one smooth curve,
    not a stair of 0.25 m steps (Ben's screenshots, 5 Dec).
    """
    found, _ = cv2.findContours(pavement, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
    edges = []
    for contour in found:
        cells = contour.reshape(-1, 2).astype(np.float64)
        if len(cells) < 4:
            continue
        ring = np.stack([grid.west + cells[:, 0] * grid.cell,
                         grid.south + (grid.height - 1 - cells[:, 1]) * grid.cell], axis=1)
        ring = smooth_ring(ring, smooth / grid.cell)
        points = [(float(x), float(y)) for x, y in ring]
        if not grass_on_left(points, pavement, grid):
            points.reverse()
        points = offset_line(points, grid.cell / 2.0, closed=True)
        fewer = cv2.approxPolyDP(np.asarray(points, dtype=np.float32).reshape(-1, 1, 2),
                                 tolerance, True).reshape(-1, 2)
        if len(fewer) < 3:
            continue
        points = [(float(x), float(y)) for x, y in fewer]
        edges.append(points + points[:1])
    return edges


def smooth_ring(ring, sigma):
    """Return a closed ring's points (N x 2) smoothed by a Gaussian `sigma` points wide."""
    n = len(ring)
    reach = min(int(math.ceil(3.0 * sigma)), (n - 1) // 2)
    if sigma <= 0.0 or reach < 1:
        return ring
    k = np.arange(-reach, reach + 1, dtype=np.float64)
    weights = np.exp(-0.5 * (k / sigma) ** 2)
    weights /= weights.sum()
    wrapped = np.concatenate([ring[-reach:], ring, ring[:reach]])
    return np.stack([np.convolve(wrapped[:, j], weights, mode='valid') for j in (0, 1)],
                    axis=1)


def without_specks(pavement, cell, smallest=SPECK):
    """
    Return the pavement to draw, without specks.

    A patch of grass in it under `smallest` m² is paved, and a patch of pavement in the
    grass that small grassed (a road's ragged corner left a kerbed mound of snow in the
    street, 5 Dec). Nav2's grid keeps its own.
    """
    out = pavement.copy()
    for value, other in ((0, 1), (1, 0)):
        count, labels, stats, _ = cv2.connectedComponentsWithStats(
            (out == value).astype(np.uint8), connectivity=4)
        small = stats[:, cv2.CC_STAT_AREA] * cell * cell < smallest
        small[0] = False                      # the label of everything else
        if count > 1 and small.any():
            out[small[labels]] = other
    return out


def cell_at(grid, x, y):
    """Return the (row, col) of the cell under a point (pixels()' rounding), or None."""
    col = int(round((x - grid.west) / grid.cell))
    row = int(round(grid.height - 1 - (y - grid.south) / grid.cell))
    if 0 <= col < grid.width and 0 <= row < grid.height:
        return row, col
    return None


def grass_on_left(points, pavement, grid, look=0.4):
    """Return True if more of a line's left side than its right is off the pavement."""
    votes = 0
    for a, b in zip(points, points[1:] + points[:1]):
        length = math.dist(a, b)
        if length < 1e-6:
            continue
        mx, my = (a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0
        nx, ny = -(b[1] - a[1]) / length * look, (b[0] - a[0]) / length * look
        for side, sign in ((cell_at(grid, mx + nx, my + ny), 1),
                           (cell_at(grid, mx - nx, my - ny), -1)):
            if side is not None:
                votes += sign if pavement[side] == 0 else -sign
    return votes >= 0


def verge_widths(points, mitres, room, grassy, step=0.05):
    """
    Return how far each kerb corner's verge reaches from the kerb's face (m).

    room(x, y): metres from the pavement; grassy(x, y): grass or green there. A verge runs
    out to VERGE_REACH along the corner's mitre, stopping where the grass ends or the room
    starts to shrink (past the middle of a narrow island: the other side's verge has it).
    """
    widths = []
    for (x, y), (mx, my) in zip(points, mitres):
        reach, last = KERB_TOP, room(x + mx * KERB_TOP, y + my * KERB_TOP)
        t = KERB_TOP + step
        while t <= VERGE_REACH + 1e-9:
            qx, qy = x + mx * t, y + my * t
            here = room(qx, qy)
            if not grassy(qx, qy) or here < last - 0.03:
                break
            reach, last = t, here
            t += step
        widths.append(reach)
    return widths


def add_kerb(meshes, solids, points, verge=None, surface_at=None):
    """
    Add one kerb along a line whose grass is on its left: a smooth continuous profile.

    Its face from under the pavement up to a 45 degree chamfer, KERB_HEIGHT high, then its
    top KERB_TOP wide; behind it the verge (`verge`: each corner's reach from the face,
    `surface_at(x, y)`: the mesh it joins, 'grass' or 'green', or None). Each piece shares
    its corners with the next, mitred, so a curve and a corner join with no step or gap.
    The top is written as quads, two triangles each, (a, b, b') then (a, b', a') with the
    back on the left: camera_core::winter::snow_banks reads them so.
    """
    closed = len(points) > 2 and points[0] == points[-1]
    pts = open_ring(points) if closed else list(points)
    pts = [p for i, p in enumerate(pts) if i == 0 or math.dist(p, pts[i - 1]) > 1e-4]
    if len(pts) < 2:
        return 0.0
    mitres = mitre_vectors(pts, closed)
    at = (lambda d, i: (pts[i][0] + mitres[i][0] * d, pts[i][1] + mitres[i][1] * d))
    pairs = list(zip(range(len(pts)), list(range(1, len(pts))) + ([0] if closed else [])))
    lip = KERB_TOP_Z - KERB_CHAMFER
    kerb = meshes['kerb']
    along, length = 0.0, 0.0
    for i, j in pairs:
        a, b = pts[i], pts[j]
        seg = math.dist(a, b)
        kerb.wall(a, b, UNDER_Z, lip, along, (4.0, 4.0))
        a_in, b_in = at(KERB_CHAMFER, i), at(KERB_CHAMFER, j)
        a_back, b_back = at(KERB_TOP, i), at(KERB_TOP, j)
        uv = (lambda p, tile=4.0: (p[0] / tile, p[1] / tile))
        kerb.triangle((*a, lip), (*b, lip), (*b_in, KERB_TOP_Z), uv(a), uv(b), uv(b_in))
        kerb.triangle((*a, lip), (*b_in, KERB_TOP_Z), (*a_in, KERB_TOP_Z),
                      uv(a), uv(b_in), uv(a_in))
        kerb.triangle((*a_in, KERB_TOP_Z), (*b_in, KERB_TOP_Z), (*b_back, KERB_TOP_Z),
                      uv(a_in), uv(b_in), uv(b_back))
        kerb.triangle((*a_in, KERB_TOP_Z), (*b_back, KERB_TOP_Z), (*a_back, KERB_TOP_Z),
                      uv(a_in), uv(b_back), uv(a_back))
        solids.prism_walls([a, b, b_back, a_back, a], 0.0, KERB_HEIGHT)
        if verge is not None and surface_at is not None \
                and min(verge[i], verge[j]) > KERB_TOP + 1e-6:
            a_far, b_far = at(verge[i], i), at(verge[j], j)
            d = (KERB_TOP + min(verge[i], verge[j])) / 2.0
            name = surface_at((at(d, i)[0] + at(d, j)[0]) / 2.0,
                              (at(d, i)[1] + at(d, j)[1]) / 2.0)
            if name:
                ground = meshes[name]
                g = (lambda p: (p[0] / 6.0, p[1] / 6.0))
                ground.triangle((*a_back, GRASS_Z), (*b_back, GRASS_Z), (*b_far, GRASS_Z),
                                g(a_back), g(b_back), g(b_far))
                ground.triangle((*a_back, GRASS_Z), (*b_far, GRASS_Z), (*a_far, GRASS_Z),
                                g(a_back), g(b_far), g(a_far))
        along += seg
        length += seg
    return length


def off_pavement(points, grid, step=0.25, half=0.0):
    """
    Return the parts of a line that aren't over pavement: a path doesn't float over a road.

    half: the half width of the strip the line becomes. A piece is kept only where its
    middle and both its sides are off the pavement, so a strip crossing a road at a
    slant stops at the kerb, with no corner lying on the road (6 Dec: the rail's and the
    paths' ends poked onto the roads they cross).
    """
    parts, current = [], []
    for a, b in zip(points, points[1:]):
        length = math.dist(a, b)
        n = max(1, int(length / step))
        nx, ny = (0.0, 0.0)
        if length:
            nx, ny = (a[1] - b[1]) / length * half, (b[0] - a[0]) / length * half
        for i in range(n):
            p0 = (a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n)
            p1 = (a[0] + (b[0] - a[0]) * (i + 1) / n, a[1] + (b[1] - a[1]) * (i + 1) / n)
            mid = ((p0[0] + p1[0]) / 2.0, (p0[1] + p1[1]) / 2.0)
            if any(grid.is_free(mid[0] + nx * k, mid[1] + ny * k) for k in (-1, 0, 1)):
                if len(current) >= 2:
                    parts.append(current)
                current = []
            else:
                current = current or [p0]
                current.append(p1)
    if len(current) >= 2:
        parts.append(current)
    return parts


def floors_of(tags, key=''):
    """Return a building's height, m: OpenStreetMap's, or a guess that varies by building."""
    if 'height' in tags:
        try:
            return float(tags['height'].split()[0])
        except ValueError:
            pass
    if 'building:levels' in tags:
        try:
            return max(1.0, float(tags['building:levels'])) * FLOOR_HEIGHT
        except ValueError:
            pass
    if tags.get('amenity') == 'shelter' or tags.get('building') in ('shed', 'roof', 'garage'):
        return 3.0
    if tags.get('building') in ('house', 'residential', 'detached'):
        return 7.0
    return (DEFAULT_FLOORS + stable(key) % 2) * FLOOR_HEIGHT


def stable(text):
    """Return a number from a text that's the same on every run and computer."""
    return int(hashlib.sha256(text.encode()).hexdigest()[:8], 16)


# Carleton's buildings as they look (tools/campus_buildings.yaml): each wall material's
# picture family, and each window pattern's.
FAMILIES = {'red brick': 'brick', 'brown brick': 'brick', 'tan brick': 'brick',
            'precast concrete': 'precast', 'exposed concrete': 'concrete',
            'glass curtain wall': 'glass', 'metal panel': 'metal', 'stone': 'stone',
            'fabric': 'fabric'}
PATTERNS = {'punched': 'punched', 'ribbon': 'ribbon', 'full glass': 'full', 'blank': 'blank',
            'none': 'blank'}
# The pictures drawn for them (make_textures): every family with every pattern it has.
FACADES = [f'{family}_{pattern}' for family in ('brick', 'precast', 'concrete', 'metal', 'stone')
           for pattern in ('punched', 'ribbon', 'full', 'blank')] + ['glass', 'fabric']
FACADE_TILE = (12.0, 3 * FLOOR_HEIGHT)   # m: one picture, four bays and three floors
FACADE_PIXELS = 512
# A facade picture's mean wall brightness (linear): a tint of colour / WALL_LINEAR draws
# the wall its colour.
WALL_LINEAR = 0.55
ROOF_COLOUR = '#b9c0c8'        # flat roofs' membrane, light grey (the 2022 aerial photo)
GREENHOUSE_COLOUR = '#c4d0cc'  # clear glass with plants behind: a pale grey-green (guess)
CURVE_TOLERANCE = 0.08  # m: the most a curved roof's flat triangles stray from it
VAULT_BAY = 35.0       # m: about one barrel vault's span (a rink's width and its stands)
# A mesh drawn with another's picture (its name is what winter reads: roofs get snow).
TEXTURE_OF = {'roof_metal': 'metal_blank'}


@dataclass
class Look:
    """How one building looks (tools/campus_buildings.yaml): what campus_world draws."""

    code: str
    name: str
    material: str
    colour: str
    storeys: int
    windows: str
    roof: dict = field(default_factory=dict)

    @property
    def mesh(self):
        """Return the name of the walls' mesh, and of their picture."""
        family = FAMILIES[self.material]
        return family if family in ('glass', 'fabric') else f'{family}_{PATTERNS[self.windows]}'

    @property
    def tint(self):
        """Return its corners' colour: its wall colour over the picture's own brightness."""
        return tuple(round(c / WALL_LINEAR, 4) for c in linear(self.colour))


def linear(hex_colour):
    """Return an sRGB '#rrggbb' as linear RGB, 0 to 1."""
    out = []
    for i in (1, 3, 5):
        c = int(hex_colour[i:i + 2], 16) / 255.0
        out.append(c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4)
    return tuple(out)


def read_looks(path=BUILDINGS):
    """Return each styled building's Look, by its key (w<OpenStreetMap way id>)."""
    if not path.exists():
        return {}
    looks = {}
    for way, entry in (yaml.safe_load(path.read_text()) or {}).items():
        looks[f'w{way}'] = Look(entry.get('code', ''), entry['name'], entry['material'],
                                entry['colour'], int(entry['storeys']), entry['windows'],
                                dict(entry.get('roof') or {}))
    return looks


def oriented_box(ring):
    """Return a ring's smallest box: centre, its long axis (unit), half length, half width."""
    points = np.array(open_ring(ring), dtype=np.float32)
    (cx, cy), (w, h), angle = cv2.minAreaRect(points)
    theta = math.radians(angle)
    if w < h:
        w, h, theta = h, w, theta + math.pi / 2.0
    return (float(cx), float(cy)), (math.cos(theta), math.sin(theta)), w / 2.0, h / 2.0


def in_box_frame(box, x, y):
    """Return a point along and across an oriented_box, from its centre."""
    (cx, cy), (ux, uy), _, _ = box
    dx, dy = x - cx, y - cy
    return dx * ux + dy * uy, -dx * uy + dy * ux


def dome(ring, height):
    """
    Return an air dome's height over a footprint (the Tennis Centre).

    Round across its width, its ends rounded as far in as it is wide, meeting the ground
    at the edge.
    """
    box = oriented_box(ring)
    half_long, half_wide = box[2], box[3]
    end = min(half_wide, half_long)

    def top(x, y):
        along, across = in_box_frame(box, x, y)
        k = 1.0 - (across / half_wide) ** 2
        tip = max(0.0, abs(along) - (half_long - end)) / end
        k *= 1.0 - tip * tip
        return BASE_Z + height * math.sqrt(max(0.0, k))
    return top


def vault(ring, eave, rise):
    """Return barrel vaults' height over a footprint: side by side, each about VAULT_BAY wide."""
    box = oriented_box(ring)
    half_wide = box[3]
    bays = max(1, round(2.0 * half_wide / VAULT_BAY))

    def top(x, y):
        _, across = in_box_frame(box, x, y)
        t = ((across + half_wide) / (2.0 * half_wide) * bays) % 1.0
        return eave + rise * 4.0 * t * (1.0 - t)
    return top


def gable(ring, eave, ridge):
    """Return a pitched roof's height over a footprint: its ridge along the long side."""
    box = oriented_box(ring)
    half_wide = max(box[3], 1e-6)

    def top(x, y):
        _, across = in_box_frame(box, x, y)
        return eave + (ridge - eave) * max(0.0, 1.0 - abs(across) / half_wide)
    return top


def slope_normal(top, x, y, e=0.05):
    """Return a roof's upward normal at a point, from its heights either side."""
    dx = (top(x + e, y) - top(x - e, y)) / (2 * e)
    dy = (top(x, y + e) - top(x, y - e)) / (2 * e)
    n = math.sqrt(dx * dx + dy * dy + 1.0)
    return (-dx / n, -dy / n, 1.0 / n)


def off_line(top, p, q):
    """Return how far a roof strays from the straight line between two of its points."""
    return max(abs(top(p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t)
                   - (top(*p) * (1.0 - t) + top(*q) * t)) for t in (0.25, 0.5, 0.75))


def refined(a, b, c, top, tolerance=CURVE_TOLERANCE, depth=0):
    """
    Return a triangle under a curved roof, cut until it lies within `tolerance` of it.

    The edge furthest off (or, the middle off, the longest) is halved, again and again. A flat
    stretch stays one triangle.
    """
    edges = sorted(((off_line(top, p, q), math.dist(p, q), p, q, r)
                    for p, q, r in ((a, b, c), (b, c, a), (c, a, b))), reverse=True)
    centre = ((a[0] + b[0] + c[0]) / 3.0, (a[1] + b[1] + c[1]) / 3.0)
    middle_off = abs(top(*centre) - (top(*a) + top(*b) + top(*c)) / 3.0)
    if (edges[0][0] <= tolerance and middle_off <= tolerance) or depth >= 18:
        return [(a, b, c)]
    if edges[0][0] <= tolerance:
        edges.sort(key=lambda e: e[1], reverse=True)
    _, _, p, q, r = edges[0]
    middle = ((p[0] + q[0]) / 2.0, (p[1] + q[1]) / 2.0)
    return (refined(p, middle, r, top, tolerance, depth + 1)
            + refined(middle, q, r, top, tolerance, depth + 1))


def curved_roof(mesh, ring, top, tile=8.0, colour=None):
    """Fill a footprint with a roof whose height top(x, y) gives: smooth, in few triangles."""
    points = open_ring(ring)
    for tri in triangulate(ring):
        for p, q, r in refined(*(points[i] for i in tri), top):
            lifted = [(x, y, top(x, y)) for x, y in (p, q, r)]
            mesh.triangle(*lifted, *((x / tile, y / tile) for x, y in (p, q, r)),
                          colour, [slope_normal(top, x, y) for x, y in (p, q, r)])


def walls_under(mesh, ring, z0, top, tile, colour=None):
    """Add a footprint's walls from z0 up to a roof that top(x, y) gives, in short pieces."""
    points = open_ring(ring)
    if signed_area(ring) < 0.0:
        points.reverse()
    along = 0.0
    for a, b in zip(points, points[1:] + points[:1]):
        length = math.dist(a, b)
        cuts = [0.0, 1.0]
        k = 0
        while k < len(cuts) - 1 and len(cuts) < 4096:
            t0, t1 = cuts[k], cuts[k + 1]
            p, q = ((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t) for t in (t0, t1))
            if off_line(top, p, q) > CURVE_TOLERANCE:
                cuts.insert(k + 1, (t0 + t1) / 2.0)
            else:
                k += 1
        for t0, t1 in zip(cuts, cuts[1:]):
            p = (a[0] + (b[0] - a[0]) * t0, a[1] + (b[1] - a[1]) * t0)
            q = (a[0] + (b[0] - a[0]) * t1, a[1] + (b[1] - a[1]) * t1)
            mesh.wall(p, q, z0, top(*p), along + length * t0, tile, colour, top(*q))
        along += length


def split_wings(ring, narrower_than, cell=0.25):
    """
    Cut a footprint into its main block and its narrow wings (Nesbitt's greenhouses).

    A wing is what a disc `narrower_than` metres across can't reach into. Returns
    (main rings, wing rings); no wings: ([ring], []).
    """
    points = np.array(open_ring(ring))
    west, south = points.min(axis=0) - 2.0
    cols, rows = np.ceil((points.max(axis=0) + 2.0 - (west, south)) / cell).astype(int)
    mask = np.zeros((rows, cols), np.uint8)
    pixels = np.round((points - (west, south)) / cell).astype(np.int32).reshape(-1, 1, 2)
    cv2.fillPoly(mask, [pixels], 1)
    across = int(round(narrower_than / cell)) | 1
    disc = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (across, across))
    loose = mask & (1 - cv2.morphologyEx(mask, cv2.MORPH_OPEN, disc))
    wings = np.zeros_like(mask)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(loose)
    for k in range(1, count):
        part = (labels == k).astype(np.uint8)
        if stats[k, cv2.CC_STAT_AREA] * cell * cell < 60.0:
            continue
        found, _ = cv2.findContours(part, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        (_, (w, h), _) = cv2.minAreaRect(max(found, key=cv2.contourArea))
        if min(w, h) * cell >= 3.0:
            wings |= part
    if not wings.any():
        return [ring], []

    def rings_of(picture):
        found, _ = cv2.findContours(picture, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        out = []
        for contour in found:
            if cv2.contourArea(contour) * cell * cell < 20.0:
                continue
            fewer = cv2.approxPolyDP(contour, 0.5 / cell, True).reshape(-1, 2)
            corners = [(float(west + x * cell), float(south + y * cell)) for x, y in fewer]
            out.append(corners + corners[:1])
        return out
    main = mask & (1 - cv2.dilate(wings, np.ones((3, 3), np.uint8)))
    return rings_of(main), rings_of(wings)


def add_building(meshes, solids, ring, look):
    """
    Draw one styled building (tools/campus_buildings.yaml) into meshes and solids.

    Returns its parts for NDT's guess and the labels: (ring, wall height, top) each.
    """
    height = look.storeys * FLOOR_HEIGHT
    shape = look.roof.get('shape', 'flat')
    wall_mesh = meshes.setdefault(look.mesh, Mesh())
    tint = look.tint
    roof_tint = tuple(round(c / WALL_LINEAR, 4) for c in linear(ROOF_COLOUR))
    if shape == 'dome':
        top = dome(ring, float(look.roof.get('height_m', 12.0)))
        curved_roof(meshes.setdefault('fabric', Mesh()), ring, top, FACADE_TILE[0], tint)
        curved_roof(solids, ring, top)
        return [(open_ring(ring) + open_ring(ring)[:1], 3.0, top(*centroid(ring)))]
    if shape == 'vault':
        top = vault(ring, height, float(look.roof.get('rise_m', 4.0)))
        walls_under(wall_mesh, ring, BASE_Z, top, FACADE_TILE, tint)
        walls_under(solids, ring, 0.0, top, FACADE_TILE)
        curved_roof(meshes.setdefault('roof_metal', Mesh()), ring, top, colour=roof_tint)
        return [(open_ring(ring) + open_ring(ring)[:1], height,
                 height + float(look.roof.get('rise_m', 4.0)))]
    parts, wings = [ring], []
    houses = look.roof.get('greenhouses')
    if houses:
        parts, wings = split_wings(ring, float(houses.get('narrower_than_m', 12.0)))
    out = []
    for part in parts:
        wall_mesh.prism_walls(part, BASE_Z, height, FACADE_TILE, tint)
        solids.prism_walls(part, 0.0, height)
        meshes.setdefault('roof_flat', Mesh()).flat(part, height, tile=8.0, colour=roof_tint)
        out.append((open_ring(part) + open_ring(part)[:1], height, height))
    for wing in wings:
        eave, ridge = float(houses.get('eave_m', 3.5)), float(houses.get('ridge_m', 6.0))
        top = gable(wing, eave, ridge)
        glass = tuple(round(c / WALL_LINEAR, 4) for c in linear(GREENHOUSE_COLOUR))
        walls_under(meshes.setdefault('glass', Mesh()), wing, BASE_Z, top, FACADE_TILE, glass)
        curved_roof(meshes['glass'], wing, top, tile=FACADE_TILE[0], colour=glass)
        walls_under(solids, wing, 0.0, top, FACADE_TILE)
        out.append((open_ring(wing) + open_ring(wing)[:1], eave, ridge))
    return out


def road_width(tags):
    """Return a road's width, m: its tag, its lanes, or its kind's usual."""
    for key, scale in (('width', 1.0), ('lanes', LANE_WIDTH)):
        try:
            return max(2.5, float(tags[key].split()[0]) * scale)
        except (KeyError, ValueError, IndexError):
            pass
    return ROAD_WIDTHS[tags['highway']]


def lane_paint(tags, width):
    """
    Return how a painted road's lines go, from OpenStreetMap's tags, for lanes.yaml.

    {'lanes': both ways together, 'centre': dashed | solid | double | none, 'markings':
    False for lane_markings=no}. A one-way road has no centre line; a two-way one with four
    lanes or more a double solid line, overtaking=no a solid one, else dashed. The pretty
    pictures paint from these (camera_core::paint); the simple ones keep paint.obj.
    """
    oneway = tags.get('oneway') in ('yes', '1', 'true', '-1')
    try:
        lanes = max(1, int(tags.get('lanes', '').split(';')[0]))
    except ValueError:
        lanes = max(1 if oneway else 2, round(width / LANE_WIDTH))
    markings = tags.get('lane_markings') != 'no'
    if oneway or not markings:
        centre = 'none'
    elif lanes >= 4:
        centre = 'double'
    elif tags.get('overtaking') == 'no':
        centre = 'solid'
    else:
        centre = 'dashed'
    return {'lanes': lanes, 'centre': centre, 'markings': markings}


def low_poly_ball():
    """Return an icosahedron's triangles, on a unit ball."""
    t = (1.0 + math.sqrt(5.0)) / 2.0
    v = [(-1, t, 0), (1, t, 0), (-1, -t, 0), (1, -t, 0), (0, -1, t), (0, 1, t),
         (0, -1, -t), (0, 1, -t), (t, 0, -1), (t, 0, 1), (-t, 0, -1), (-t, 0, 1)]
    v = [tuple(c / math.sqrt(1.0 + t * t) for c in p) for p in v]
    return [(v[a], v[b], v[c]) for a, b, c in (
        (0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4),
        (11, 10, 2), (10, 7, 6), (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8),
        (3, 8, 9), (4, 9, 5), (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1))]


BALL = low_poly_ball()


def add_tree(meshes, at, rng):
    """Add one tree: a six-sided trunk and a rounded crown. Returns its trunk and height."""
    height = rng.uniform(5.0, 10.0)
    trunk_top = height * 0.45
    radius = 0.08 + height * 0.02
    ring = [(at[0] + radius * math.cos(i * math.pi / 3.0),
             at[1] + radius * math.sin(i * math.pi / 3.0)) for i in range(6)]
    meshes['bark'].prism_walls(ring + ring[:1], BASE_Z, trunk_top, (1.0, 2.0))
    crown = height * rng.uniform(0.28, 0.38)
    middle = (at[0], at[1], trunk_top + crown * 0.8)
    for a, b, c in BALL:
        corners = [(middle[0] + p[0] * crown, middle[1] + p[1] * crown,
                    middle[2] + p[2] * crown) for p in (a, b, c)]
        meshes['leaves'].triangle(*corners, (0.0, 0.0), (1.0, 0.0), (0.5, 1.0))
    return radius, height, crown, middle


def scatter(ring, rng, spacing=WOOD_TREE_SPACING):
    """Return places for trees inside a ring, on a jittered grid so they don't look planted."""
    points = np.array(open_ring(ring), dtype=np.float32).reshape(-1, 1, 2)
    xs, ys = points[:, 0, 0], points[:, 0, 1]
    found = []
    for x in np.arange(xs.min(), xs.max(), spacing):
        for y in np.arange(ys.min(), ys.max(), spacing):
            p = (float(x + rng.uniform(-3.0, 3.0)), float(y + rng.uniform(-3.0, 3.0)))
            if cv2.pointPolygonTest(points, p, False) > 0:
                found.append(p)
    return found


def in_box(point, box):
    """Return True if a point is inside (west, south, east, north)."""
    return box[0] <= point[0] <= box[2] and box[1] <= point[1] <= box[3]


def is_surface_lot(tags):
    """Return True for a parking lot on the ground."""
    return tags.get('amenity') == 'parking' and tags.get('parking') not in (
        'multi-storey', 'underground', 'rooftop', 'street_side')


def is_building(tags):
    """Return True for a building."""
    return tags.get('building', 'no') != 'no' and 'building:part' not in tags


def kind_of_area(tags):
    """Return what an area is: lot, building, wood, green, water, or None to skip it."""
    if below_ground(tags):
        return None
    if is_building(tags):
        return 'building'
    if is_surface_lot(tags):
        return 'lot'
    if tags.get('natural') == 'water' or tags.get('waterway') == 'riverbank':
        return 'water'
    if tags.get('natural') == 'wood' or tags.get('landuse') == 'forest':
        return 'wood'
    if tags.get('landuse') in GREEN or tags.get('leisure') in GREEN:
        return 'green'
    return None


def water_kind(tags):
    """Return what a water area is, for its look: river, canal (Dow's Lake too) or pond."""
    water, name = tags.get('water', ''), tags.get('name', '').lower()
    if water in ('river', 'stream', 'rapids') or tags.get('waterway') == 'riverbank' \
            or 'river' in name:
        return 'river'
    if water in ('canal', 'lock', 'lake') or 'canal' in name:
        return 'canal'
    return 'pond'


def bounds_of(ring):
    """Return a ring's (west, south, east, north)."""
    xs, ys = [p[0] for p in ring], [p[1] for p in ring]
    return (min(xs), min(ys), max(xs), max(ys))


def overlaps(a, b):
    """Return True if two (west, south, east, north) boxes overlap."""
    return a[0] <= b[2] and b[0] <= a[2] and a[1] <= b[3] and b[1] <= a[3]


def grown(box, by):
    """Return a (west, south, east, north) box grown by `by` metres each side."""
    return (box[0] - by, box[1] - by, box[2] + by, box[3] + by)


def water_mask(areas, grid, value=1, kinds=None):
    """
    Paint water areas (their islands left out) on a grid's picture, returned as uint8.

    kinds: paint each area its WATER_KINDS value instead of `value`; ponds first, then
    canals, then rivers on top.
    """
    mask = np.zeros_like(grid.free)
    order = sorted(areas, key=lambda a: -WATER_KINDS[water_kind(a.tags)]) if kinds else areas
    for area in order:
        paint = WATER_KINDS[water_kind(area.tags)] if kinds else value
        cv2.fillPoly(mask, [grid.pixels(open_ring(simplify(area.ring)))], paint)
        for hole in area.holes:
            cv2.fillPoly(mask, [grid.pixels(open_ring(simplify(hole)))], 0)
    return mask


def bank_lines(mask, grid, keep, tolerance):
    """
    Return the edges of a water mask as open lines (m), only where keep(x, y) is True.

    The mask is padded with its own edge first, so water running off the picture gets no
    bank along the edge. Lines are straightened to within `tolerance` metres.
    """
    pad = 4
    padded = cv2.copyMakeBorder(mask, pad, pad, pad, pad, cv2.BORDER_REPLICATE)
    found, _ = cv2.findContours(padded, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
    lines = []
    for contour in found:
        cells = contour.reshape(-1, 2).astype(np.float64) - pad
        xs = grid.west + (cells[:, 0] + 0.5) * grid.cell
        ys = grid.south + (grid.height - 1 - cells[:, 1] + 0.5) * grid.cell
        kept = np.array([keep(x, y) for x, y in zip(xs, ys)])
        if not kept.any():
            continue
        # Start where the edge is dropped (if anywhere), so every run is whole.
        start = int(np.argmin(kept)) if not kept.all() else 0
        order = np.roll(np.arange(len(xs)), -start)
        runs, run = [], []
        for i in order:
            if kept[i]:
                run.append((xs[i], ys[i]))
            elif run:
                runs.append(run)
                run = []
        if run:
            runs.append(run + ([run[0]] if kept.all() else []))
        for run in runs:
            if len(run) < 2:
                continue
            fewer = cv2.approxPolyDP(np.asarray(run, dtype=np.float32).reshape(-1, 1, 2),
                                     tolerance, False).reshape(-1, 2)
            lines.append([(float(x), float(y)) for x, y in fewer])
    return lines


def add_banks(mesh, lines, top):
    """Add an upright bank along each line, from under the water up to `top`, both faces."""
    for points in lines:
        along = 0.0
        for a, b in zip(points, points[1:]):
            mesh.wall(a, b, BANK_FOOT, top, along, (4.0, 4.0))
            mesh.wall(b, a, BANK_FOOT, top, along, (4.0, 4.0))
            along += math.dist(a, b)


def water_map(areas, outer, inner_water, inner_grid):
    """
    Return the water map (an RGB picture, north up) over `outer`, for the pretty pictures.

    Red: how far from the nearest bank, 2 per metre (WATER_MAP_FAR at most); green: what the
    water is (WATER_KINDS), spread a little onto the land so a bank's edge keeps its kind.
    Inside the box the water is the grid's (its bridges are land); past it, the shapes'.
    """
    fine = Grid(outer, OUTER_CELL)
    water = water_mask(areas, fine)
    kinds = water_mask(areas, fine, kinds=True)
    # The box's own water, its bridges land, laid over the coarse one.
    col0 = int(round((inner_grid.west - fine.west) / fine.cell))
    row0 = int(round((fine.south + fine.height * fine.cell
                      - (inner_grid.south + inner_grid.height * inner_grid.cell)) / fine.cell))
    w = int(round(inner_grid.width * inner_grid.cell / fine.cell))
    h = int(round(inner_grid.height * inner_grid.cell / fine.cell))
    inner = cv2.resize(inner_water.astype(np.float32), (w, h), interpolation=cv2.INTER_AREA)
    water[row0:row0 + h, col0:col0 + w] = (inner > 0.5).astype(np.uint8)
    distance = cv2.distanceTransform(water, cv2.DIST_L2, 5) * fine.cell
    kinds = cv2.dilate(kinds, np.ones((3, 3), np.uint8), iterations=4)
    step = int(round(WATER_MAP_CELL / fine.cell))
    size = (fine.width // step, fine.height // step)
    red = cv2.resize(np.clip(distance * 255.0 / WATER_MAP_FAR, 0, 255).astype(np.float32),
                     size, interpolation=cv2.INTER_AREA)
    green = cv2.resize(kinds, size, interpolation=cv2.INTER_NEAREST)
    picture = np.zeros((size[1], size[0], 3), dtype=np.uint8)
    picture[..., 0] = np.round(red).astype(np.uint8)
    picture[..., 1] = green
    return picture


def save_water_map(picture, outer, path):
    """
    Write the water map as a PNG, its place in a text chunk the pictures read.

    aav-water: "west south metres-per-pixel" of its bottom-left corner (camera_core::water).
    """
    from PIL import PngImagePlugin
    info = PngImagePlugin.PngInfo()
    info.add_text('aav-water', f'{outer[0]:.3f} {outer[1]:.3f} {WATER_MAP_CELL:.3f}')
    Image.fromarray(picture).save(path, pnginfo=info, optimize=True)


def build(campus, box, looks=None):
    """
    Turn a Campus into meshes, Nav2's grid, NDT's guessed shapes and the painted roads.

    looks: how each styled building looks, by its key (read_looks: the default).
    """
    names = ['grass', 'green', 'water', 'bank', 'lot', 'path', 'road', 'paint', 'edge', 'rail',
             'kerb', 'brick', 'stone', 'roof', 'fence', 'bark', 'leaves']
    meshes = {name: Mesh() for name in names}
    solids = Mesh()
    grid = Grid(box)
    rng = random.Random(1867)    # the same world every run; the year's only a number
    trees = [t for t in campus.trees if in_box(t, box)]
    looks = read_looks() if looks is None else looks
    walls = []            # (ring, height[, top]) for NDT's guess and the labels
    trunks = []           # (x, y, trunk radius, crown centre, crown radius)
    lanes = []            # the painted roads, for lanes.yaml: scoring lane keeping
    sides = []            # the unpainted ones, for lanes.yaml's sides: (the paint's gaps)
    report = {'buildings': 0, 'lots': 0, 'roads': 0, 'paths': 0, 'kerbs_m': 0.0, 'islands': 0,
              'fences': 0, 'greens': 0, 'water': 0, 'unknown_height': 0, 'styled': 0}

    by_kind = {'lot': [], 'building': [], 'wood': [], 'green': [], 'water': []}
    outer = grown(box, WATER_REACH)
    for area in campus.areas:
        kind = kind_of_area(area.tags)
        if kind == 'water':
            # Water past the box too: the river and the canal run on round the campus.
            if overlaps(bounds_of(area.ring), outer):
                by_kind[kind].append(area)
        elif kind and in_box(centroid(area.ring), box):
            by_kind[kind].append(area)

    # Roads and lots first: kerbs need to know what's drivable. A lot is one asphalt
    # surface: its aisles (any road piece whose middle is in it) are left to the lot, not
    # drawn darker over it (Ben, 6 Dec: P4's patchwork of light and dark strips). A piece
    # reaching past the lot's edge shows the pavement under everything there: the lot's.
    lot_mask = np.zeros_like(grid.free)
    for area in by_kind['lot']:
        cv2.fillPoly(lot_mask, [grid.pixels(open_ring(area.ring))], 1)
    road_mask = np.zeros_like(grid.free)
    aisles = []
    joints = road_joints([line.points for line in campus.lines
                          if line.tags.get('highway') in ROAD_WIDTHS
                          and not below_ground(line.tags)])
    for line in campus.lines:
        highway = line.tags.get('highway')
        if below_ground(line.tags) or not any(in_box(p, box) for p in line.points):
            continue
        if highway in ROAD_WIDTHS:
            width = road_width(line.tags)
            ends = [p for p in (line.points[0], line.points[-1])
                    if (round(p[0], 3), round(p[1], 3)) in joints]
            for shape in strip_quads(line.points, width, ends=ends):
                if not on_mask(lot_mask, grid, *centroid(shape)):
                    meshes['road'].flat(shape, ROAD_Z, tile=8.0)
                grid.fill(shape, 1)
                cv2.fillPoly(road_mask, [grid.pixels(shape)], 1)
            if line.tags.get('service') == 'parking_aisle':
                aisles.append((line.points, width))
            if highway in PAINTED:
                for shape in dashes(line.points, LINE_WIDTH):
                    meshes['paint'].flat(shape, PAINT_Z)
                for shape in edge_lines(line.points, width):
                    meshes['edge'].flat(shape, PAINT_Z)
                lanes.append({'name': line.tags.get('name', ''), 'kind': highway,
                              'width': round(width, 2),
                              'oneway': line.tags.get('oneway') in ('yes', '1', 'true'),
                              'points': [[round(x, 2), round(y, 2)] for x, y in line.points],
                              **lane_paint(line.tags, width)})
            else:
                # No paint of its own, but the painted roads' edge lines break across
                # its mouth (camera_core::paint, lanes.yaml's sides:).
                sides.append({'kind': highway, 'width': round(width, 2), 'markings': False,
                              'points': [[round(x, 2), round(y, 2)] for x, y in line.points]})
            report['roads'] += 1
    for area in by_kind['lot']:
        ring = simplify(area.ring)
        meshes['lot'].flat(ring, LOT_Z, tile=8.0)
        grid.fill(ring, 1)
        report['lots'] += 1

    # Islands inside lots go back up with the grass.
    islands = [hole for area in by_kind['lot'] for hole in area.holes]
    for area in by_kind['green']:
        x, y = centroid(area.ring)
        col = int(round((x - grid.west) / grid.cell))
        row = int(round(grid.height - 1 - (y - grid.south) / grid.cell))
        if 0 <= col < grid.width and 0 <= row < grid.height and lot_mask[row, col]:
            islands.append(area.ring)
    for ring in islands:
        grid.fill(ring, 0)
        report['islands'] += 1

    # The lots' own paint: a stall line every STALL_EVERY along each aisle, both sides,
    # where the whole stall lies on the lot's free asphalt and off every road.
    stalls = stall_lines(aisles, lot_mask & grid.free & (road_mask == 0), grid)
    for a, b in stalls:
        for shape in strip_quads([a, b], STALL_LINE, corners=False):
            meshes['edge'].flat(shape, PAINT_Z)
    report['stalls'] = len(stalls)

    # What's on the raised ground. Painted on a grid, not laid on top: a park's outline takes
    # in the roads through it, and a road must stay a hole in the grass.
    pavement = without_specks(grid.free, grid.cell)
    surface = np.full(pavement.shape, GRASS, dtype=np.uint8)
    for area in by_kind['green'] + by_kind['wood']:
        cv2.fillPoly(surface, [grid.pixels(open_ring(simplify(area.ring)))], GREEN_AREA)
        report['greens'] += 1
    # The water: a metre down between its banks. A road over it is a bridge, and stays
    # drivable; the water never is (the grid starts blocked, and only roads open it).
    water = water_mask(by_kind['water'], grid) & (pavement == 0)
    report['water'] = len(by_kind['water'])
    surface[water > 0] = WATER_AREA
    surface[pavement > 0] = PAVEMENT

    # A kerb along every edge of the pavement, one smooth line each, its verge behind it;
    # the grass's square cells stop short of it, under the verge.
    room_m = cv2.distanceTransform((pavement == 0).astype(np.uint8), cv2.DIST_L2, 5)
    room_m *= grid.cell
    names = {GRASS: 'grass', GREEN_AREA: 'green'}

    def room(x, y):
        at = cell_at(grid, x, y)
        return float(room_m[at]) if at else 0.0

    def surface_at(x, y):
        at = cell_at(grid, x, y)
        return names.get(int(surface[at])) if at else None

    edges = pavement_edges(pavement, grid)
    for line in campus.lines:
        if line.tags.get('barrier') == 'kerb' and any(in_box(p, box) for p in line.points):
            points = straighten(line.points)
            edges.append(points if grass_on_left(points, pavement, grid) else points[::-1])
    for points in edges:
        closed = len(points) > 2 and points[0] == points[-1]
        pts = open_ring(points) if closed else list(points)
        pts = [p for i, p in enumerate(pts) if i == 0 or math.dist(p, pts[i - 1]) > 1e-4]
        if len(pts) < 2:
            continue
        verge = verge_widths(pts, mitre_vectors(pts, closed), room,
                             lambda x, y: surface_at(x, y) is not None)
        if closed:
            pts, verge = pts + pts[:1], verge + verge[:1]
        report['kerbs_m'] += add_kerb(meshes, solids, pts, verge, surface_at)
        grid.line(points, 0)
    drawn = surface.copy()
    drawn[(room_m < GRASS_CLEAR) & (surface != WATER_AREA)] = PAVEMENT
    raised_ground(meshes['grass'], drawn, GRASS, grid, GRASS_Z, 6.0)
    raised_ground(meshes['green'], drawn, GREEN_AREA, grid, GRASS_Z, 6.0)
    inside = (lambda x, y: in_box((x, y), box))
    add_banks(meshes['bank'], bank_lines(water, grid, inside, 0.5), GRASS_Z)
    wood_trees = []
    for area in by_kind['wood']:
        wood_trees += scatter(simplify(area.ring), rng)
    rng.shuffle(wood_trees)
    trees += [t for t in wood_trees[:MAX_WOOD_TREES] if in_box(t, box)]

    # Paths and rails are for the eye: not being roads, they're blocked already, and a road
    # that crosses a rail stays open. Fences and walls do block.
    grid_of_pavement = Grid(box)
    grid_of_pavement.free = pavement
    for line in campus.lines:
        tags = line.tags
        if below_ground(tags) or not any(in_box(p, box) for p in line.points):
            continue
        if tags.get('highway') in PATHS:
            for part in off_pavement(line.points, grid_of_pavement, half=PATH_WIDTH / 2):
                for shape in strip_quads(straighten(part), PATH_WIDTH):
                    meshes['path'].flat(shape, PATH_Z, tile=4.0)
            report['paths'] += 1
        elif tags.get('railway') == 'light_rail':
            for part in off_pavement(line.points, grid_of_pavement, half=2.0):
                for shape in strip_quads(straighten(part), 4.0):
                    meshes['rail'].flat(shape, PATH_Z, tile=4.0)
        elif tags.get('natural') == 'tree_row':
            for a, b in zip(line.points, line.points[1:]):
                for i in range(max(1, int(math.dist(a, b) / ROW_TREE_SPACING))):
                    t = i * ROW_TREE_SPACING / max(math.dist(a, b), 1e-6)
                    trees.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
        elif tags.get('barrier') in BARRIERS:
            height = BARRIERS[tags['barrier']]
            for shape in strip_quads(straighten(line.points), 0.1, corners=False):
                meshes['fence'].prism_walls(shape + shape[:1], 0.0, height, (3.0, 3.0))
                solids.prism_walls(shape + shape[:1], 0.0, height)
            grid.line(line.points, 0)
            walls.append((line.points, height))
            report['fences'] += 1

    for area in by_kind['building']:
        ring = simplify(area.ring)
        if area.key in looks:
            # Carleton's own, as photos show it (tools/campus_buildings.yaml).
            walls += add_building(meshes, solids, ring, looks[area.key])
            grid.fill(ring, 0)
            report['buildings'] += 1
            report['styled'] += 1
            continue
        height = floors_of(area.tags, area.key)
        report['unknown_height'] += ('building:levels' not in area.tags
                                     and 'height' not in area.tags)
        material = 'stone' if stable(area.key) % 3 == 0 else 'brick'
        meshes[material].prism_walls(ring, BASE_Z, height, (12.0, 3 * FLOOR_HEIGHT))
        solids.prism_walls(ring, 0.0, height)
        meshes['roof'].flat(ring, height, tile=8.0)
        grid.fill(ring, 0)
        walls.append((open_ring(ring) + open_ring(ring)[:1], height))
        report['buildings'] += 1

    for at in trees:
        radius, height, crown, middle = add_tree(meshes, at, rng)
        col = (at[0], at[1])
        grid.line([col, (col[0] + 0.01, col[1])], 0)
        trunks.append((at[0], at[1], radius, middle, crown))
    report['trees'] = len(trees)
    report['kerbs_m'] = round(report['kerbs_m'])

    # Under it all but the water, pavement: where a road's edge and a kerb's don't quite
    # meet, no sky shows. In 2 m squares wholly on land: the banks hide what's between.
    step = int(round(2.0 / grid.cell))
    rows, cols = grid.height // step, grid.width // step
    dry = (water[:rows * step, :cols * step].reshape(rows, step, cols, step).max(axis=(1, 3))
           == 0)
    under = Grid(box, grid.cell * step)
    under.height, under.width = rows, cols
    under.south = box[3] - rows * under.cell
    raised_ground(meshes['lot'], dry.astype(np.uint8), 1, under, UNDER_Z, 8.0)

    # Past the box, raised grass, with the river and the canal let into it for WATER_REACH;
    # then plain grass to the horizon.
    far_land = Grid(outer, OUTER_CELL)
    far_water = water_mask(by_kind['water'], far_land)
    land = (far_water == 0).astype(np.uint8)
    col0 = int(round((box[0] - outer[0]) / OUTER_CELL))
    row0 = int(round((outer[3] - box[3]) / OUTER_CELL))
    col1 = int(round((box[2] - outer[0]) / OUTER_CELL))
    row1 = int(round((outer[3] - box[1]) / OUTER_CELL))
    land[row0:row1, col0:col1] = 0
    raised_ground(meshes['grass'], land, 1, far_land, GRASS_Z, 6.0)
    outside = (lambda x, y: not in_box((x, y), grown(box, -0.01)))
    add_banks(meshes['bank'], bank_lines(far_water, far_land, outside, 1.0), GRASS_Z)
    west, south, east, north = outer
    far = 2500.0
    for ring in ([(-far, -far), (far, -far), (far, south), (-far, south)],
                 [(-far, north), (far, north), (far, far), (-far, far)],
                 [(-far, south), (west, south), (west, north), (-far, north)],
                 [(east, south), (far, south), (far, north), (east, north)]):
        meshes['grass'].flat(ring, GRASS_Z, tile=6.0)
    # The water itself: one sheet under everything, seen only where the land lets it be.
    if by_kind['water']:
        meshes['water'].flat([(west, south), (east, south), (east, north), (west, north)],
                             WATER_Z, tile=8.0)
    return (meshes, solids, grid, walls, trunks, report, by_kind['lot'], (lanes, sides, stalls),
            (by_kind['water'], outer, water))


def objects(walls, trunks):
    """
    Return what the world holds, as truth for labelling (TODO 252: tools/label_drive.py).

    [{'class', 'ring' (m, map frame), 'height'}]: the height is a roof's top, if it has one.
    Buildings (at least a floor high), fences and walls (class other), and each tree as
    its crown's eight-sided outline.
    """
    out = []
    for ring, height, *top in walls:
        height = top[0] if top else height
        cls = 'building' if height >= FLOOR_HEIGHT else 'other'
        out.append({'class': cls, 'ring': [[round(x, 2), round(y, 2)] for x, y in ring],
                    'height': round(height, 2)})
    for x, y, _, middle, crown in trunks:
        ring = [[round(x + crown * math.cos(k * math.pi / 4), 2),
                 round(y + crown * math.sin(k * math.pi / 4), 2)] for k in range(8)]
        out.append({'class': 'tree', 'ring': ring, 'height': round(middle[2] + crown, 2)})
    return out


def on_triangles(triangles, spacing):
    """Return points evenly over triangles (T x 3 x 3), about `spacing` metres apart."""
    edge = np.linalg.norm(triangles[0, 1] - triangles[0, 0])
    steps = max(1, int(math.ceil(edge / spacing)))
    weights = np.array([(i, j, steps - i - j) for i in range(steps + 1)
                        for j in range(steps + 1 - i)], dtype=np.float64) / steps
    return np.einsum('ni,tij->tnj', weights, triangles).reshape(-1, 3)


def guess_ndt(walls, trunks, spacing=NDT_SPACING):
    """Return NDT's map, a guess: points on the walls, trunks and crowns (N x 3)."""
    chunks = []
    for points, height, *_ in walls:
        top = min(height, NDT_CEILING)
        heights = np.arange(NDT_FLOOR, top + 1e-6, spacing)
        if len(heights) == 0:
            continue
        for a, b in zip(points, points[1:]):
            length = math.dist(a, b)
            if length < 1e-6:
                continue
            ts = np.arange(0.0, length, spacing) / length
            xs = a[0] + (b[0] - a[0]) * ts
            ys = a[1] + (b[1] - a[1]) * ts
            grid_x, grid_z = np.meshgrid(xs, heights)
            grid_y, _ = np.meshgrid(ys, heights)
            chunks.append(np.stack([grid_x.ravel(), grid_y.ravel(), grid_z.ravel()], axis=1))
    faces = np.array(BALL)
    for x, y, radius, middle, crown in trunks:
        heights = np.arange(NDT_FLOOR, middle[2], spacing)
        if len(heights):
            turn = np.arange(6) * math.pi / 3.0
            for tx, ty in zip(x + radius * np.cos(turn), y + radius * np.sin(turn)):
                chunks.append(np.stack([np.full_like(heights, tx), np.full_like(heights, ty),
                                        heights], axis=1))
        # On the crown's own flat faces, not on a ball: the lidar hits what the world draws.
        crown_faces = faces * crown + np.array(middle)
        chunks.append(on_triangles(crown_faces, spacing))
    return np.concatenate(chunks) if chunks else np.zeros((0, 3))


def periodic_noise(size, blur, seed):
    """Return smooth noise, -1 to 1, that repeats at its edges so tiles don't show seams."""
    rng = np.random.default_rng(seed)
    freq = np.fft.fftfreq(size)
    fx, fy = np.meshgrid(freq, freq)
    filtered = np.fft.ifft2(np.fft.fft2(rng.standard_normal((size, size)))
                            * np.exp(-2.0 * (np.pi * blur) ** 2 * (fx * fx + fy * fy))).real
    return filtered / max(float(np.abs(filtered).max()), 1e-9)


def normal_map(height, strength):
    """Return a bump map (RGB, 0-255) from a height picture."""
    dx = (np.roll(height, -1, axis=1) - np.roll(height, 1, axis=1)) * strength
    dy = (np.roll(height, -1, axis=0) - np.roll(height, 1, axis=0)) * strength
    length = np.sqrt(dx * dx + dy * dy + 1.0)
    normal = np.stack([-dx / length, dy / length, 1.0 / length], axis=2)
    return np.clip((normal + 1.0) * 127.5, 0, 255).astype(np.uint8)


def colour(height, low, high):
    """Return a picture blending from one colour to another with height (-1 to 1)."""
    t = ((height + 1.0) / 2.0)[..., None]
    picture = np.array(low, dtype=np.float64) * (1.0 - t) + np.array(high, dtype=np.float64) * t
    return np.clip(picture, 0, 255).astype(np.uint8)


def facade(size=512, seed=7, wall=((120, 72, 52), (150, 92, 68)), window=(42, 58, 72)):
    """Return a wall's picture: four windows wide, three floors tall, with brick or stone."""
    grain = periodic_noise(size, 1.0, seed) * 0.6 + periodic_noise(size, 12.0, seed + 1) * 0.4
    picture = colour(grain, *wall)
    height = grain * 0.3
    for floor in range(3):
        for col in range(4):
            x0, x1 = int((col + 0.22) * size / 4), int((col + 0.78) * size / 4)
            y0, y1 = int((floor + 0.30) * size / 3), int((floor + 0.72) * size / 3)
            picture[y0:y1, x0:x1] = window
            picture[y0:y1:9, x0:x1] = (70, 92, 110)
            height[y0:y1, x0:x1] = -1.0
    return picture, height


GLASS_GREY = 0.035     # a window's glass (linear): dark; the pretty pictures add the sky


def facade_picture(family, pattern='blank', size=FACADE_PIXELS, seed=0):
    """
    Return one of Carleton's facades: a grey picture with alpha (0: glass), and heights.

    The heights are for a bump map. FACADE_TILE metres: four 3 m bays, three floors.

    The wall's mean brightness is WALL_LINEAR, so a building's tint (Look.tint) draws it
    its own colour. Glass stays dark grey: the pretty pictures draw it untinted, with the
    sky in it (world_look's facade material); a glass curtain wall's panes are tinted.
    """
    width, tall = FACADE_TILE
    rows, cols = np.mgrid[0:size, 0:size]
    x = (cols + 0.5) * width / size                   # m along
    z = (size - rows - 0.5) * tall / size             # m up: the picture's top row is the top
    rng = np.random.default_rng(seed)
    grain = periodic_noise(size, 1.0, seed + 1)
    blotch = periodic_noise(size, 40.0, seed + 2)
    light = 1.0 + 0.03 * grain + 0.05 * blotch
    height = 0.2 * grain
    floor_z = z % FLOOR_HEIGHT
    if family == 'brick':
        # Courses of 4 pixels, bricks 8 long, every other course half a brick along.
        course = rows // 4
        brick = (cols + (course % 2) * 4) // 8
        shade = rng.uniform(-1.0, 1.0, (size // 4 + 1, size // 8 + 2))[course, brick]
        mortar = (rows % 4 == 0) | ((cols + (course % 2) * 4) % 8 == 0)
        light = 1.0 + 0.10 * shade + 0.03 * grain + 0.04 * blotch
        light[mortar] = 0.8
        height = np.where(mortar, -0.6, 0.1 * shade)
    elif family == 'precast':
        # Panels 3 m by half a floor, each a little its own shade; dark joints.
        panel = (x // 3.0).astype(int) * 7 + (z // (FLOOR_HEIGHT / 2)).astype(int)
        shade = rng.uniform(-1.0, 1.0, panel.max() + 1)[panel]
        joint = ((x % 3.0) < 0.05) | ((z % (FLOOR_HEIGHT / 2)) < 0.05)
        light = 1.0 + 0.04 * shade + 0.02 * grain + 0.03 * blotch
        light[joint] = 0.7
        height = np.where(joint, -0.8, 0.05 * grain)
    elif family == 'concrete':
        # Board-formed: boards 15 cm tall, each its own shade; form ties every 60 cm; stains.
        board = (z // 0.15).astype(int)
        shade = rng.uniform(-1.0, 1.0, board.max() + 1)[board]
        tie = (np.hypot((x % 0.6) - 0.3, (z % 0.6) - 0.3) < 0.03)
        light = 1.0 + 0.03 * shade + 0.04 * grain + 0.09 * blotch
        light[tie] = 0.6
        height = 0.15 * shade + 0.2 * grain - 0.8 * tie
    elif family == 'metal':
        # Ribbed panels: a rib every 16 pixels (about 37 cm); a joint at each floor.
        rib = np.cos(2.0 * np.pi * cols / 16.0)
        joint = floor_z < 0.04
        light = 1.0 + 0.10 * rib + 0.015 * grain + 0.02 * blotch
        light[joint] = 0.65
        height = 0.6 * rib - 0.8 * joint
    elif family == 'stone':
        # Ashlar: courses 60 cm, blocks 1.2 m, every other course half a block along.
        course = (z // 0.6).astype(int)
        along = x + (course % 2) * 0.6
        block = (along // 1.2).astype(int)
        shade = rng.uniform(-1.0, 1.0, (course.max() + 1, block.max() + 1))[course, block]
        joint = ((z % 0.6) < 0.03) | ((along % 1.2) < 0.03)
        light = 1.0 + 0.06 * shade + 0.05 * grain + 0.03 * blotch
        light[joint] = 0.75
        height = np.where(joint, -0.8, 0.3 * grain + 0.1 * shade)
    elif family == 'fabric':
        # An air dome's membrane: smooth, a seam every 2 m. No grain or blotches: the
        # browser makes its bumps from the picture's light and dark, stretched to full depth,
        # so faint shading would come out as ridges.
        seam = (x % 2.0) < 0.04
        light = np.ones((size, size))
        light[seam] = 0.95
        height = -0.3 * seam
    glass = np.zeros((size, size), dtype=bool)
    bay = x % 3.0
    if family == 'glass':
        # A curtain wall: panes 1.5 m wide, each a little its own shade; mullions; a
        # spandrel at each floor's slab.
        pane = (x // 1.5).astype(int) * 7 + (z // FLOOR_HEIGHT).astype(int)
        glass = np.ones((size, size), dtype=bool)
        light = 1.0 + 0.06 * rng.uniform(-1.0, 1.0, pane.max() + 1)[pane]
        spandrel = floor_z < 0.7
        mullion = ((x % 1.5) < 0.06) | (np.abs(floor_z - 0.7) < 0.04)
        glass &= ~(spandrel | mullion)
        light[spandrel] = 0.8
        light[mullion] = 1.35
        height = np.where(glass, -0.4, 0.0) + np.where(mullion, 0.5, 0.0)
    elif pattern == 'punched':
        glass = (bay > 0.75) & (bay < 2.25) & (floor_z > 0.9) & (floor_z < 2.5)
    elif pattern == 'ribbon':
        glass = (floor_z > 1.0) & (floor_z < 2.4) & ((x % 1.5) > 0.05)
    elif pattern == 'full':
        glass = (bay > 0.45) & (bay < 2.55) & (floor_z > 0.6) & (np.abs(bay - 1.5) > 0.03)
    window = np.zeros((size, size))
    if family != 'glass' and glass.any():
        # Each window a little its own: blinds, lights, what's behind.
        window = GLASS_GREY * (1.0 + 0.4 * rng.uniform(-1.0, 1.0, (8, 8))[
            (z // FLOOR_HEIGHT).astype(int) % 8, (x // 1.5).astype(int) % 8])
        height = np.where(glass, -1.0, height)
    wall = ~glass if family != 'glass' else np.ones((size, size), dtype=bool)
    value = WALL_LINEAR * light / light[wall].mean()
    if family != 'glass':
        value = np.where(glass, window, value)
    srgb = np.where(value <= 0.0031308, value * 12.92, 1.055 * np.clip(value, 0, 1) ** (1 / 2.4)
                    - 0.055)
    grey = np.clip(np.round(srgb * 255.0), 0, 255).astype(np.uint8)
    alpha = np.where(glass, 0, 255).astype(np.uint8)
    return np.stack([grey, alpha], axis=2), height


def roof_membrane(size=256, seed=101):
    """Return a flat roof's membrane (8 m a picture, grey: Look.tint colours it) and heights."""
    grain = periodic_noise(size, 3.0, seed)
    blotch = periodic_noise(size, 30.0, seed + 1)
    seam = (np.arange(size)[None, :] % (size // 4)) < 1     # a roll every 2 m
    light = 1.0 + 0.02 * grain + 0.06 * blotch - 0.03 * seam
    value = WALL_LINEAR * light / light.mean()
    srgb = 1.055 * np.clip(value, 0, 1) ** (1 / 2.4) - 0.055
    return (np.clip(np.round(srgb * 255.0), 0, 255).astype(np.uint8),
            0.3 * grain - 0.3 * seam)


def make_textures(folder):
    """Draw the materials' pictures and their bump maps."""
    folder.mkdir(parents=True, exist_ok=True)
    size = 1024

    def save(name, picture, height, strength):
        Image.fromarray(picture).save(folder / f'{name}.png')
        Image.fromarray(normal_map(height, strength)).save(folder / f'{name}_n.png')

    def blend(seed, *parts):
        return sum(periodic_noise(size, blur, seed + i) * weight
                   for i, (blur, weight) in enumerate(parts))

    # Pavement: fine stones, broad patches, and a few long cracks (Ben: bump-mapped).
    fine = blend(1, (0.8, 0.7), (3.0, 0.3))
    patches = blend(5, (60.0, 1.0))
    cracks = np.abs(periodic_noise(size, 30.0, 11)) < 0.004
    height = fine - cracks * 0.8
    road = colour(fine * 0.75 + patches * 0.25, (58, 58, 60), (112, 112, 114))
    road[cracks] = (50, 50, 52)
    save('road', road, height, 5.0)
    lot = colour(fine * 0.75 + patches * 0.25, (72, 72, 74), (128, 128, 130))
    lot[cracks] = (60, 60, 62)
    save('lot', lot, height, 5.0)
    concrete = blend(21, (1.0, 0.5), (24.0, 0.5))
    save('kerb', colour(concrete, (150, 148, 142), (205, 203, 196)), concrete, 2.0)
    save('path', colour(concrete, (140, 138, 132), (190, 188, 180)), concrete, 2.0)
    blades = blend(31, (0.7, 0.75), (40.0, 0.25))
    save('grass', colour(blades, (46, 86, 34), (102, 150, 58)), blades, 5.0)
    save('green', colour(blades, (56, 100, 40), (120, 166, 68)), blades, 5.0)
    ripple = blend(41, (10.0, 1.0))
    save('water', colour(ripple, (34, 66, 92), (66, 104, 132)), ripple, 3.0)
    stones = blend(51, (2.0, 1.0))
    # The banks: grey limestone blocks, as the canal's walls (4 m a picture: courses of
    # 0.5 m, blocks of 1 m, each a little its own shade), joints sunk.
    rough = blend(91, (1.2, 0.6), (16.0, 0.4))
    rows, cols = np.mgrid[0:size, 0:size]
    course = rows // (size // 8)
    block = (cols + (course % 2) * (size // 8)) // (size // 4)
    shade = np.random.default_rng(93).uniform(-0.35, 0.35, (8, 5))[course, block]
    joint = ((rows % (size // 8)) < 5) | (((cols + (course % 2) * (size // 8)) % (size // 4)) < 5)
    stone_height = np.where(joint, -1.0, rough * 0.5 + shade * 0.3)
    bank = colour(np.clip(rough * 0.6 + shade, -1.0, 1.0), (96, 94, 86), (168, 164, 150))
    bank[joint] = (70, 68, 62)
    # Half the size (128 pixels a metre is plenty on a bank): 0.4 MB less to fetch.
    save('bank', bank[::2, ::2], stone_height[::2, ::2], 1.5)
    save('rail', colour(stones, (70, 66, 60), (140, 134, 124)), stones, 6.0)
    roof = blend(61, (1.5, 0.7), (30.0, 0.3))
    save('roof', colour(roof, (70, 70, 72), (120, 118, 114)), roof, 3.0)
    save('fence', colour(concrete, (90, 92, 92), (130, 132, 132)), concrete, 2.0)
    bark = blend(71, (2.0, 1.0))
    save('bark', colour(bark, (54, 40, 30), (96, 74, 54)), bark, 6.0)
    leaves = blend(81, (2.0, 0.7), (12.0, 0.3))
    save('leaves', colour(leaves, (64, 118, 48), (122, 172, 72)), leaves, 5.0)
    painted = np.full((64, 64, 3), 225, dtype=np.uint8)
    painted[..., 2] = 150
    Image.fromarray(painted).save(folder / 'paint.png')
    flat = np.full((64, 64, 3), (128, 128, 255), dtype=np.uint8)
    Image.fromarray(flat).save(folder / 'paint_n.png')
    Image.fromarray(np.full((64, 64, 3), 235, dtype=np.uint8)).save(folder / 'edge.png')
    Image.fromarray(flat).save(folder / 'edge_n.png')
    brick, bump = facade()
    save('brick', brick, bump, 3.0)
    stone, bump = facade(seed=9, wall=((158, 150, 134), (196, 188, 170)))
    save('stone', stone, bump, 3.0)
    # Carleton's own buildings (tools/campus_buildings.yaml): grey, each building's tint
    # colours it; alpha 0 where it is glass.
    for k, name in enumerate(FACADES):
        family, _, pattern = name.partition('_')
        picture, bump = facade_picture(family, pattern or 'blank', seed=200 + 10 * k)
        save(name, picture, bump, 3.0)
    membrane, bump = roof_membrane()
    save('roof_flat', membrane, bump, 2.0)


def visual(name):
    """Return one material's mesh, drawn with its textures (another's, TEXTURE_OF says)."""
    picture = TEXTURE_OF.get(name, name)
    return (f"""        <visual name="{name}">
          <geometry><mesh><uri>meshes/{name}.obj</uri></mesh></geometry>
          <material>
            <diffuse>1 1 1 1</diffuse><ambient>1 1 1 1</ambient><specular>0 0 0 1</specular>
            <pbr><metal>
              <albedo_map>textures/{picture}.png</albedo_map>
              <normal_map>textures/{picture}_n.png</normal_map>
              <metalness>0.0</metalness><roughness>0.95</roughness>
            </metal></pbr>
          </material>
        </visual>
""")


CAMPUS_NOTE = ("Carleton's campus: made by tools/campus_world.py, from OpenStreetMap.\n"
               "  Data (c) OpenStreetMap contributors, ODbL. Don't edit this: make it again.")


def sign_includes(signs) -> str:
    """
    Return Ravensim's stop signs (aav_sim_models models/stop_sign) as SDF includes.

    signs: (x, y, yaw) each, the foot of the post (campus_lanelet.stop_signs). The model's
    plate faces +x at yaw 0, as road.sdf places it.
    """
    return ''.join(f"""    <include>
      <uri>model://stop_sign</uri>
      <name>stop_sign_{k}</name>
      <pose>{x:.2f} {y:.2f} 0 0 0 {yaw:.4f}</pose>
    </include>
""" for k, (x, y, yaw) in enumerate(signs))


def world_sdf(names, datum, note=CAMPUS_NOTE, signs=()):
    """Return the world: the same systems, name and origin as the test lot's; its stop signs."""
    return (f"""<?xml version="1.0"?>
<!--
  {note}
  Its spherical_coordinates MUST match navsat.yaml's datum, so world = map.
-->
<sdf version="1.9">
  <world name="aav">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <!-- Ravensim draws the cameras and casts the lidar and radar here (worlds.has_sensors). -->
    <plugin filename="ravensim" name="ravensim::sensors"/>

    <scene>
      <ambient>0.55 0.55 0.58 1</ambient>
      <background>0.62 0.76 0.92 1</background>
      <grid>false</grid>
      <shadows>true</shadows>
    </scene>

    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>{datum[0]}</latitude_deg>
      <longitude_deg>{datum[1]}</longitude_deg>
      <elevation>70.0</elevation>
      <heading_deg>0</heading_deg>
    </spherical_coordinates>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 200 0 0 0</pose>
      <diffuse>0.95 0.93 0.88 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.3 -0.8</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>5000 5000</size></plane></geometry>
        </collision>
      </link>
    </model>

    <model name="campus">
      <static>true</static>
      <link name="link">
        <collision name="solids">
          <geometry><mesh><uri>meshes/solids.obj</uri></mesh></geometry>
        </collision>
{''.join(visual(name) for name in names)}      </link>
    </model>
{sign_includes(signs)}  </world>
</sdf>
""")


def nearest_on(lines, x, y):
    """Return (distance, point) of the nearest point on any of the lines, or (inf, None)."""
    best = (math.inf, None)
    for points in lines:
        for a, b in zip(points, points[1:]):
            dx, dy = b[0] - a[0], b[1] - a[1]
            span = dx * dx + dy * dy
            along = ((x - a[0]) * dx + (y - a[1]) * dy) / span if span else 0.0
            t = max(0.0, min(1.0, along))
            px, py = a[0] + t * dx, a[1] + t * dy
            d = math.hypot(px - x, py - y)
            if d < best[0]:
                best = (d, (px, py))
    return best


def lamp_height(tags):
    """Return a lamp's height, m, and whether it was guessed: its tag, else its mount's."""
    try:
        return float(tags['height'].split()[0]), False
    except (KeyError, ValueError, IndexError):
        return LAMP_HEIGHTS.get(tags.get('lamp_mount', ''), LAMP_HEIGHT), True


def street_lamps(found, roads, grid, box):
    """
    Return each lamp in the box as lamps.yaml writes it.

    found: (at, tags) from OpenStreetMap; roads: the drivable roads' centre lines. Each lamp:
    x, y and z (its foot: the road's level on the drivable map, else the grass's), height,
    yaw (rad, the way its arm reaches: to the nearest road), arm (m, 0 with none) and under
    (the ground's level under its head: where its pool of light lies).
    """
    lamps = []
    for (x, y), tags in found:
        if not in_box((x, y), box):
            continue
        height, guessed = lamp_height(tags)
        distance, near = nearest_on(roads, x, y)
        yaw, arm = 0.0, 0.0
        if near is not None and 0.1 < distance <= LAMP_ROAD_REACH:
            yaw = math.atan2(near[1] - y, near[0] - x)
            arm = LAMP_ARM if tags.get('lamp_mount') in (None, 'bent_mast') else 0.0
        hx, hy = x + arm * math.cos(yaw), y + arm * math.sin(yaw)
        lamp = {'x': round(x, 2), 'y': round(y, 2),
                'z': 0.0 if grid.is_free(x, y) else GRASS_Z,
                'height': round(height, 2), 'yaw': round(yaw, 3), 'arm': arm,
                'under': 0.0 if grid.is_free(hx, hy) else GRASS_Z}
        if guessed:
            lamp['guessed'] = True
        lamps.append(lamp)
    return lamps


def spaced_lamps(roads, widths, every=LAMP_EVERY):
    """
    Return guessed lamps for a map with none.

    One every `every` m along each road, at its edge plus a metre, on alternating sides,
    each arm reaching over the road.
    """
    lamps = []
    for points, width in zip(roads, widths):
        walked, side = every / 2, 1
        for a, b in zip(points, points[1:]):
            length = math.hypot(b[0] - a[0], b[1] - a[1])
            if length == 0:
                continue
            ux, uy = (b[0] - a[0]) / length, (b[1] - a[1]) / length
            while walked <= length:
                out = width / 2 + 1.0
                x = a[0] + ux * walked - side * uy * out
                y = a[1] + uy * walked + side * ux * out
                lamps.append({'x': round(x, 2), 'y': round(y, 2), 'z': GRASS_Z,
                              'height': LAMP_HEIGHTS['bent_mast'],
                              'yaw': round(math.atan2(-side * ux, side * uy), 3),
                              'arm': LAMP_ARM, 'under': GRASS_Z, 'guessed': True})
                walked += every
                side = -side
            walked -= length
    return lamps


def lamp_chunks(lamps, origin, size):
    """Return {(i, j): [lamp, ...]}: each lamp in the chunk its foot stands in."""
    out = {}
    for lamp in lamps:
        key = (math.floor((lamp['x'] - origin[0]) / size),
               math.floor((lamp['y'] - origin[1]) / size))
        out.setdefault(key, []).append(lamp)
    return out


LAMPS_NOTE = ('# The street lamps (tools/campus_world.py): x, y, z, its foot (m, map frame);\n'
              '# height (m); yaw (rad, the way its arm reaches: to the nearest road); arm (m);\n'
              '# under: the level of the ground under its head (m: where its pool lies);\n'
              '# guessed: the height (or the whole lamp) is a guess. Drawn only: no body.\n'
              '# (c) OpenStreetMap contributors, ODbL.\n')


def write_lamps(out: Path, lamps):
    """Write lamps.yaml and RavenTiles' lamps/ layer (one YAML a chunk, listed in chunks.yaml)."""
    (out / 'lamps.yaml').write_text(LAMPS_NOTE + yaml.safe_dump(
        {'version': 1, 'lamps': lamps}, default_flow_style=None, sort_keys=False))
    chunks = out / 'chunks'
    if not (chunks / 'chunks.yaml').exists():
        return 0
    from map_cells import set_layer
    manifest = yaml.safe_load((chunks / 'chunks.yaml').read_text())
    by_chunk = lamp_chunks(lamps, manifest['origin'], float(manifest['size']))
    folder = chunks / 'lamps'
    if folder.exists():
        shutil.rmtree(folder)
    folder.mkdir()
    for (i, j), here in by_chunk.items():
        (folder / f'{i}_{j}.yaml').write_text(LAMPS_NOTE + yaml.safe_dump(
            {'version': 1, 'lamps': here}, default_flow_style=None, sort_keys=False))
    set_layer(chunks / 'chunks.yaml', 'lamps', len(by_chunk))
    return len(by_chunk)


def lane_stops(stops) -> list:
    """
    Return lanes.yaml's stops: x, y (m), heading (rad), road, from campus_lanelet's.

    across: the line's length across the lanes that stop (m), for the pretty pictures' paint.
    """
    return [{'x': round(s['x'], 2), 'y': round(s['y'], 2),
             'heading': round(s['heading'], 4), 'road': s['road'],
             'across': round(math.dist(s['left'], s['right']), 2)} for s in stops]


def start_pose(lots, grid):
    """Return where the car starts: the middle of START_LOT, or the nearest room to it."""
    wanted = [a for a in lots if a.tags.get('name') == START_LOT or a.tags.get('ref') == START_LOT]
    at = centroid(wanted[0].ring) if wanted else (0.0, 0.0)
    free = grid.nearest_free(*at)
    if free is None:
        raise ValueError(f'no room for the car near {at}: is the map empty?')
    return free


def box_round(around=CARLETON):
    """Return (west, south, east, north), m from the datum."""
    west, south, east, north = around
    return (-west, -south, east, north)


# What the stands model (aav_stands) reads on the Orin, and where it is copied to. Then what
# the web page's views read beside it, each only if it is there (aav_web --maps ~/aav/maps).
ORIN_HOST = 'aav-orin'
ORIN_FOLDER = 'aav/maps/campus'
ORIN_PARTS = ('campus.sdf', 'place.yaml', 'meshes', 'textures')
ORIN_VIEWS = ('chunks', 'lanes.yaml', 'lanes.yaml.gz', 'lamps.yaml', 'lamps.yaml.gz')
ORIN_STREETS = ('streets/ottawa.pmtiles', 'carla/carleton.osm')


def orin_copy(out: Path, host: str):
    """Return the commands that copy the world in `out` to `host`'s ~/aav/maps/campus/."""
    missing = [part for part in ORIN_PARTS if not (out / part).exists()]
    if missing:
        raise FileNotFoundError(f'{out}: no {", ".join(missing)}: build it first '
                                '(pixi run campus)')
    parts = [*ORIN_PARTS, *[part for part in ORIN_VIEWS if (out / part).exists()]]
    commands = [['ssh', host, f'mkdir -p {ORIN_FOLDER}'],
                ['scp', '-q', '-r', *[str(out / part) for part in parts],
                 f'{host}:{ORIN_FOLDER}/']]
    # The street map and the lots: beside the campus, as in this repo's maps/.
    maps = str(Path(ORIN_FOLDER).parent)
    for name in ORIN_STREETS:
        if (out.parent / name).exists():
            folder = f'{maps}/{Path(name).parent}'
            commands += [['ssh', host, f'mkdir -p {folder}'],
                         ['scp', '-q', str(out.parent / name), f'{host}:{folder}/']]
    return commands


def main():
    parser = argparse.ArgumentParser(description="Build Carleton's world from OpenStreetMap.")
    parser.add_argument('--osm', type=Path, default=OSM, help=f'default {OSM}')
    parser.add_argument('--out', type=Path, default=OUT, help=f'default {OUT}')
    parser.add_argument('--ndt-out', type=Path, default=NDT_OUT, help=f'default {NDT_OUT}')
    parser.add_argument('--water-osm', type=Path, default=WATER_OSM,
                        help=f'the water, each shape whole (default {WATER_OSM}; '
                             'downloaded if missing)')
    parser.add_argument('--to-orin', nargs='?', const=ORIN_HOST, metavar='HOST',
                        help=f'copy the world to HOST:~/{ORIN_FOLDER}/ for the stands model and '
                             'the web page, with the street map and the lots if they are here '
                             f'(default host {ORIN_HOST}); builds it first if missing')
    args = parser.parse_args()
    if args.to_orin:
        if not (args.out / 'campus.sdf').exists():
            build_world(args)
        for command in orin_copy(args.out, args.to_orin):
            subprocess.run(command, check=True)
        print(f'campus: copied to {args.to_orin}:~/{ORIN_FOLDER}/ (aav_stands stands.yaml)')
        return
    build_world(args)


def add_whole_water(campus, path, project):
    """
    Put the water's whole shapes in place of the map's pieces of them.

    The map's box brings only the ways inside it, so the Rideau River (one shape of 123
    ways) never closes. tools/get_carla_osm.sh --water downloads each water shape whole;
    without it (offline), the campus has the canal and the ponds but no river.
    """
    if not path.exists() and path == WATER_OSM:
        subprocess.run([str(ROOT / 'tools' / 'get_carla_osm.sh'), '--water'], check=False)
    if not path.exists():
        print(f'{path}: none, so no river (tools/get_carla_osm.sh --water)')
        return
    whole = [a for a in read_osm(path, project).areas if kind_of_area(a.tags) == 'water']
    shapes = {a.key.split('.')[0] for a in whole}
    campus.areas = [a for a in campus.areas if a.key.split('.')[0] not in shapes] + whole


def build_world(args):
    """Build maps/campus/ (or --out) from the OpenStreetMap file."""
    if not args.osm.exists():
        subprocess.run([str(ROOT / 'tools' / 'get_carla_osm.sh')], check=True)
    datum_list = yaml.safe_load(NAVSAT.read_text())['navsat_transform']['ros__parameters']['datum']
    lat0, lon0 = datum_list[0], datum_list[1]

    def project(lat, lon):
        east, north, _ = geodetic_to_enu(lat0, lon0, 0.0, lat, lon, 0.0)
        return (east, north)

    campus = read_osm(args.osm, project)
    add_whole_water(campus, args.water_osm, project)
    box = box_round()
    meshes, solids, grid, walls, trunks, report, lots, (lanes, sides, stalls), water = build(
        campus, box)
    # The stop lines, white, where the Lanelet2 map's are (the car stops at them), and a
    # stop sign beside each, facing the traffic (OpenStreetMap's highway=stop).
    stops = [stop for stop in campus_lanelet.stop_signs(campus_lanelet.site_roads((lat0, lon0)))
             if in_box((stop['x'], stop['y']), box)]
    for bar in campus_lanelet.stop_bars_of(stops):
        meshes['edge'].flat(bar, PAINT_Z)
    report['stop_lines'] = len(stops)
    (args.out / 'meshes').mkdir(parents=True, exist_ok=True)
    names = [name for name, mesh in meshes.items() if mesh.vertices]
    triangles = 0
    for name in names:
        meshes[name].write(args.out / 'meshes' / f'{name}.obj')
        triangles += len(meshes[name].vertices) // 3
    solids.write(args.out / 'meshes' / 'solids.obj')
    make_textures(args.out / 'textures')
    if water[0]:
        save_water_map(water_map(water[0], water[1], water[2], grid), water[1],
                       args.out / 'textures' / 'water_map.png')
    (args.out / 'campus.sdf').write_text(world_sdf(names, (lat0, lon0),
                                                   signs=[stop['sign'] for stop in stops]))
    grid.save(args.out, 'campus', f'{lat0}, {lon0}')
    start = start_pose(lots, grid)
    ndt = guess_ndt(walls, trunks)
    args.ndt_out.parent.mkdir(parents=True, exist_ok=True)
    write_pcd(args.ndt_out.with_suffix('.pcd'), ndt)
    args.ndt_out.with_suffix('.yaml').write_text(yaml.safe_dump({
        'kind': 'guess: sampled from OpenStreetMap shapes by tools/campus_world.py',
        'frame': 'map', 'datum': [lat0, lon0], 'points': len(ndt), 'spacing_m': NDT_SPACING,
    }))
    report.update(triangles=triangles, ndt_points=len(ndt),
                  map_cells=[grid.width, grid.height])
    (args.out / 'place.yaml').write_text(yaml.safe_dump({
        'start': {'x': round(start[0], 2), 'y': round(start[1], 2), 'yaw': 0.0},
        'datum': [lat0, lon0], 'box': list(box), 'source': str(args.osm.name),
        'credit': '(c) OpenStreetMap contributors, ODbL', 'made': report,
    }))
    # Truth for labelling (TODO 252): what's where, as label-drive scores its labels.
    (args.out / 'objects.yaml').write_text(yaml.safe_dump(
        {'objects': objects(walls, trunks)}, default_flow_style=None))
    (args.out / 'lanes.yaml').write_text(
        '# The painted roads: centre line (m, map frame), width, one way or not; lanes, centre\n'
        '# (dashed, solid, double, none) and markings, for the pretty pictures. For scoring\n'
        "# lane keeping (tools/lane_score.py). stops: each stop sign's line (its middle\n"
        '# across the lanes that stop, m; the way the traffic drives, rad), for the\n'
        '# behaviour planner (map_stops). sides: the drivable roads with no paint (service\n'
        "# roads, lot aisles, driveways), only so the painted roads' edge lines break\n"
        "# across their mouths (camera_core::paint). stalls: the lots' stall lines, each\n"
        '# [x0, y0, x1, y1] (m). (c) OpenStreetMap contributors, ODbL.\n'
        + yaml.safe_dump({'roads': lanes, 'stops': lane_stops(stops), 'sides': sides,
                          'stalls': [[round(v, 2) for v in (*a, *b)] for a, b in stalls]},
                         default_flow_style=None))
    print(f'{args.out}: {report}')
    print(f'start at {start}')
    chunk_map(args.out / 'campus.yaml', args.out / 'chunks')
    lanelets = campus_lanelet.write(args.out / 'campus.osm', (lat0, lon0))
    print(f'lanelets: {lanelets} in {args.out / "campus.osm"}')
    tile_layers(args.out, (lat0, lon0))
    # The map's static cells (chunks/cells/): NDT's 1 m cubes and the stop signs' bodies,
    # for the views' blue cubes; a drive's NDT map swaps in later (map_cells.py --points).
    if (args.out / 'chunks' / 'chunks.yaml').exists():
        subprocess.run([sys.executable, str(ROOT / 'tools' / 'map_cells.py'), str(args.out)],
                       check=True)
    # The street lamps (lamps.yaml and chunks/lamps/): OpenStreetMap's, else guessed.
    roads = [line for line in campus.lines if line.tags.get('highway') in ROAD_WIDTHS]
    lamps = street_lamps(campus.lamps, [r.points for r in roads], grid, box)
    if not lamps:
        lamps = [lamp for lamp in spaced_lamps([r.points for r in roads],
                                               [road_width(r.tags) for r in roads])
                 if in_box((lamp['x'], lamp['y']), box)]
    lamp_chunk_count = write_lamps(args.out, lamps)
    print(f'lamps: {len(lamps)} ({sum(1 for lamp in lamps if lamp.get("guessed"))} guessed in '
          f'part or whole) in {lamp_chunk_count} chunks')
    # The browser views' files gzipped once beside themselves (aav_web sends them as they
    # are, and the loading screen knows their sizes).
    subprocess.run([sys.executable, str(ROOT / 'tools' / 'views_assets.py'), str(args.out)],
                   check=False)


def chunk_map(map_yaml: Path, out: Path):
    """Cut the map, and NDT's, into 64 m chunk files (chunk-map, ndt-chunks: TODO 175)."""
    crate = ROOT / 'ros' / 'bringup' / 'aav_description' / 'map-chunks'
    if shutil.which('cargo') is None:
        print('chunks: skipped (no cargo here); the whole map is written')
        return
    subprocess.run(['cargo', 'run', '-q', '--release', '--locked', '--bin', 'chunk-map', '--',
                    str(map_yaml), str(out)], cwd=crate, check=True)
    ndt = ROOT / 'maps' / 'ndt' / 'campus.pcd'
    if ndt.exists():
        origin = yaml.safe_load(map_yaml.read_text())['origin']
        subprocess.run(['cargo', 'run', '-q', '--release', '--locked', '--bin', 'ndt-chunks',
                        '--', str(ndt), str(out / 'ndt'), str(origin[0]), str(origin[1])],
                       cwd=ROOT / 'ros' / 'localization' / 'aav_ndt', check=True)


def tile_layers(out: Path, datum):
    """
    Add the lanes, stop lines, objects and scene to the chunks (map-tiles' tile-layers).

    Each chunk then carries every layer (docs/map-tiles.md): the Lanelet2 lanelets
    touching it, the stop lines of lanes.yaml, the objects of objects.yaml, and the
    campus.sdf's meshes cut by chunk (scene/, for the browser's views: the screens in the
    browser, step 3).
    """
    crate = ROOT / 'ros' / 'bringup' / 'aav_description' / 'map-tiles'
    if shutil.which('cargo') is None or not (out / 'chunks' / 'chunks.yaml').exists():
        print('tile layers: skipped (no cargo, or no chunks)')
        return
    scene = ['--scene', str(out / 'campus.sdf')] if (out / 'campus.sdf').exists() else []
    subprocess.run(['cargo', 'run', '-q', '--release', '--locked', '--features', 'sdf',
                    '--bin', 'tile-layers', '--',
                    str(out / 'chunks'), '--osm', str(out / 'campus.osm'),
                    '--datum', f'{datum[0]},{datum[1]}',
                    '--stops', str(out / 'lanes.yaml'), '--objects', str(out / 'objects.yaml'),
                    *scene],
                   cwd=crate, check=True)


if __name__ == '__main__':
    main()
