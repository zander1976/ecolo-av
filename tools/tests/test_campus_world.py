"""campus_world: reading the map, cutting shapes into triangles, kerbs, and the grid."""

import math
from pathlib import Path

import campus_world as c
import numpy as np
import pytest

OSM = """<osm>
 <node id="1" lat="0" lon="0"/><node id="2" lat="0" lon="10"/>
 <node id="3" lat="10" lon="10"/><node id="4" lat="10" lon="0"/>
 <node id="5" lat="5" lon="5"><tag k="natural" v="tree"/></node>
 <node id="6" lat="20" lon="0"/><node id="7" lat="20" lon="10"/>
 <way id="10"><nd ref="1"/><nd ref="2"/><nd ref="3"/><nd ref="4"/><nd ref="1"/>
   <tag k="amenity" v="parking"/><tag k="name" v="P4"/></way>
 <way id="11"><nd ref="6"/><nd ref="7"/><tag k="highway" v="service"/></way>
 <way id="12"><nd ref="1"/><nd ref="2"/><nd ref="3"/><nd ref="1"/>
   <tag k="highway" v="service"/></way>
 <way id="13"><nd ref="6"/><nd ref="7"/><tag k="highway" v="footway"/>
   <tag k="tunnel" v="yes"/></way>
</osm>"""
SQUARE = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0), (0.0, 0.0)]


def read_small(tmp_path):
    path = tmp_path / 'small.osm'
    path.write_text(OSM)
    return c.read_osm(path, lambda lat, lon: (lon, lat))


def area_of(ring, triangles):
    points = c.open_ring(ring)
    total = 0.0
    for a, b, d in triangles:
        total += abs(c.signed_area([points[a], points[b], points[d], points[a]]))
    return total


def test_reading_sorts_areas_lines_and_trees(tmp_path):
    campus = read_small(tmp_path)
    assert campus.trees == [(5.0, 5.0)]
    assert [a.tags.get('name') for a in campus.areas] == ['P4']
    # A closed loop of road is a line, not a filled shape.
    assert sum('highway' in line.tags for line in campus.lines) == 3


def test_a_relations_ways_join_into_a_ring_in_any_order_or_direction():
    a, b, d, e = (0, 0), (1, 0), (1, 1), (0, 1)
    rings = c.join_rings([[a, b], [d, b], [d, e], [a, e]])
    assert len(rings) == 1
    assert rings[0][0] == rings[0][-1] and set(rings[0]) == {a, b, d, e}


def test_a_ring_left_open_is_dropped():
    assert c.join_rings([[(0, 0), (1, 0)], [(1, 0), (1, 1)]]) == []


def test_triangles_cover_a_shape_with_a_dent_exactly():
    dented = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (5.0, 3.0), (0.0, 10.0), (0.0, 0.0)]
    triangles = c.triangulate(dented)
    assert len(triangles) == 3
    assert math.isclose(area_of(dented, triangles), abs(c.signed_area(dented)))


def test_triangles_dont_care_which_way_round_a_ring_goes():
    assert math.isclose(area_of(SQUARE[::-1], c.triangulate(SQUARE[::-1])), 100.0)


def test_a_mesh_faces_up_and_its_texture_repeats_in_metres(tmp_path):
    mesh = c.Mesh()
    mesh.flat(SQUARE, -0.01, tile=5.0)
    assert len(mesh.vertices) == 6
    assert all(n == (0.0, 0.0, 1.0) for n in mesh.normals)
    assert max(u for u, _ in mesh.uvs) == 2.0
    path = tmp_path / 'm.obj'
    mesh.write(path)
    assert path.read_text().count('\nf ') == 2


def test_walls_face_out_whichever_way_the_ring_goes():
    for ring in (SQUARE, SQUARE[::-1]):
        mesh = c.Mesh()
        mesh.prism_walls(ring, 0.0, 3.0)
        for corner, normal in zip(mesh.vertices, mesh.normals):
            outward = (corner[0] - 5.0) * normal[0] + (corner[1] - 5.0) * normal[1]
            assert outward > 0.0


def test_pavement_is_under_the_car_and_the_grass_a_foot_up():
    for z in (c.LOT_Z, c.ROAD_Z, c.PAINT_Z):
        assert z < 0.0
    assert c.GRASS_Z == c.KERB_HEIGHT == 0.30
    assert c.GRASS_Z < c.PATH_Z < c.KERB_TOP_Z


def test_rectangles_cover_a_mask_exactly():
    mask = np.zeros((6, 8), dtype=bool)
    mask[1:4, 2:5] = True
    mask[4, 2:7] = True
    mask[2, 7] = True
    made = np.zeros_like(mask)
    found = c.rectangles(mask)
    for col0, col1, row0, row1 in found:
        assert not made[row0:row1, col0:col1].any(), 'no overlaps'
        made[row0:row1, col0:col1] = True
    assert (made == mask).all()
    assert len(found) == 3, 'equal rows share a rectangle'


def test_kerbs_run_round_the_pavement_and_stay_on_the_map():
    grid = c.Grid((-20.0, -20.0, 30.0, 30.0))
    grid.fill(SQUARE, 1)
    edges = c.pavement_edges(grid.free, grid)
    assert len(edges) == 1 and edges[0][0] == edges[0][-1]
    xs = [p[0] for p in edges[0]]
    ys = [p[1] for p in edges[0]]
    assert abs(min(xs)) < 0.5 and abs(max(xs) - 10.0) < 0.5
    assert abs(min(ys)) < 0.5 and abs(max(ys) - 10.0) < 0.5


def test_a_kerb_round_a_curve_is_smooth_not_stepped():
    # A round lot, 8 m across, on 0.25 m cells: its kerb is one smooth ring, not a stair.
    grid = c.Grid((-20.0, -20.0, 20.0, 20.0))
    circle = [(8.0 * math.cos(k * math.pi / 32), 8.0 * math.sin(k * math.pi / 32))
              for k in range(64)]
    grid.fill(circle + circle[:1], 1)
    edges = c.pavement_edges(grid.free, grid)
    assert len(edges) == 1
    ring = c.open_ring(edges[0])
    radii = [math.hypot(x, y) for x, y in ring]
    assert max(abs(r - 8.0) for r in radii) < 0.2, 'on the lot edge'
    turns = []
    for a, b, d in zip(ring, ring[1:] + ring[:1], ring[2:] + ring[:2]):
        h0 = math.atan2(b[1] - a[1], b[0] - a[0])
        h1 = math.atan2(d[1] - b[1], d[0] - b[0])
        turns.append(abs((h1 - h0 + math.pi) % (2.0 * math.pi) - math.pi))
    assert max(turns) < math.radians(25.0), 'no step: every bend gentle'
    # The grass is on the left: the lot is inside, so the ring runs clockwise.
    assert c.signed_area(edges[0]) < 0.0


def test_a_kerb_is_one_joined_profile_with_its_verge():
    meshes = {name: c.Mesh() for name in ('kerb', 'grass', 'green')}
    solids = c.Mesh()
    # A square kerb, grass on its left (outside, running clockwise), verge 0.8 m.
    ring = [(0.0, 0.0), (0.0, 10.0), (10.0, 10.0), (10.0, 0.0), (0.0, 0.0)]
    length = c.add_kerb(meshes, solids, ring, [0.8] * 5, lambda x, y: 'grass')
    assert length == pytest.approx(40.0)
    zs = [v[2] for v in meshes['kerb'].vertices]
    assert max(zs) == pytest.approx(c.KERB_TOP_Z) and min(zs) == pytest.approx(c.UNDER_Z)
    assert c.KERB_TOP_Z - c.ROAD_Z == pytest.approx(c.KERB_HEIGHT, abs=0.02)
    # Its top is pairs of triangles (a, b, b'), (a, b', a') that share their ends.
    v = meshes['kerb'].vertices
    tops = [v[i:i + 6] for i in range(0, len(v) - 5, 3)
            if all(p[2] == c.KERB_TOP_Z for p in v[i:i + 6])
            and v[i] == v[i + 3] and v[i + 2] == v[i + 4]]
    assert len(tops) == 4
    starts = {(q[0][:2], q[5][:2]) for q in tops}
    ends = {(q[1][:2], q[2][:2]) for q in tops}
    assert starts == ends, 'each piece starts where the last ended: no gap, no step'
    # The verge lies at the grass's height, 0.3 to 0.8 m out from the face.
    gz = {p[2] for p in meshes['grass'].vertices}
    assert gz == {c.GRASS_Z}
    out = [max(-p[0], -p[1], p[0] - 10.0, p[1] - 10.0) for p in meshes['grass'].vertices]
    assert min(out) == pytest.approx(c.KERB_TOP) and max(out) == pytest.approx(0.8)


def test_specks_of_grass_in_a_road_are_paved_and_of_road_in_the_grass_grassed():
    pavement = np.zeros((80, 80), dtype=np.uint8)
    pavement[10:50, 10:50] = 1
    pavement[20:24, 20:24] = 0      # 1 m² of grass in the road
    pavement[30:42, 30:42] = 0      # 9 m²: an island, kept
    pavement[60:64, 60:64] = 1      # 1 m² of road in the grass
    drawn = c.without_specks(pavement, 0.25)
    assert drawn[21, 21] == 1 and drawn[35, 35] == 0 and drawn[61, 61] == 0
    assert drawn[15, 15] == 1 and drawn[5, 5] == 0
    assert pavement[21, 21] == 0, 'the grid itself is left as it is'


def test_a_verge_stops_halfway_across_a_narrow_island():
    room = (lambda x, y: min(abs(y), abs(1.0 - y)))     # an island 1 m wide, y 0 to 1
    widths = c.verge_widths([(0.0, 0.0), (5.0, 0.0)], [(0.0, 1.0), (0.0, 1.0)], room,
                            lambda x, y: 0.0 < y < 1.0)
    assert all(0.45 <= w <= 0.55 for w in widths)


def test_a_path_stops_at_the_road_it_crosses():
    grid = c.Grid((-20.0, -20.0, 30.0, 30.0))
    grid.fill(SQUARE, 1)
    parts = c.off_pavement([(-10.0, 5.0), (20.0, 5.0)], grid)
    assert len(parts) == 2
    assert parts[0][-1][0] <= 1.0 and parts[1][0][0] >= 9.0


def test_a_park_round_a_road_leaves_the_road_open(tmp_path):
    meshes, _, grid, _, _, _, _, _, _ = c.build(read_small(tmp_path), (-5, -5, 30, 30))
    assert grid.is_free(2.0, 7.0), 'the lot is drivable'
    assert meshes['grass'].vertices and meshes['kerb'].vertices
    assert not grid.is_free(-3.0, 5.0), 'the grass is not'


def test_the_grid_is_blocked_until_a_road_opens_it_and_y_goes_up():
    grid = c.Grid((-10.0, -10.0, 10.0, 10.0), cell=0.5)
    assert not grid.is_free(5.0, 5.0)
    grid.fill([(4.0, 4.0), (6.0, 4.0), (6.0, 6.0), (4.0, 6.0)], 1)
    assert grid.is_free(5.0, 5.0)
    assert not grid.is_free(5.0, -5.0)
    assert not grid.is_free(50.0, 5.0)


BEND = """<osm>
 <node id="1" lat="0" lon="0"/><node id="2" lat="0" lon="20"/><node id="3" lat="8" lon="40"/>
 <way id="10"><nd ref="1"/><nd ref="2"/><tag k="highway" v="tertiary"/></way>
 <way id="11"><nd ref="2"/><nd ref="3"/><tag k="highway" v="tertiary"/></way>
</osm>"""


def test_two_ways_of_one_road_at_an_angle_leave_no_wedge_of_grass(tmp_path):
    # 6 Dec: University Drive is two ways at (51, -415), 15 degrees apart. Each widened on
    # its own left a wedge of grass outside the bend, its kerb 1.5 m into the right lane;
    # the planner passed it over the centre line. A disc at the joint, as at a bend.
    path = tmp_path / 'bend.osm'
    path.write_text(BEND)
    campus = c.read_osm(path, lambda lat, lon: (lon, lat))
    _, _, grid, _, _, _, _, _, _ = c.build(campus, (-5, -15, 45, 15))
    # Outside the bend (to the right, driving east), 0.7 m in from the edge: in neither
    # rectangle, only in the disc.
    assert grid.is_free(20.5, -2.8)
    # The joint only: each way's far end stays square.
    assert c.road_joints([[(0.0, 0.0), (20.0, 0.0)], [(20.0, 0.0), (40.0, 8.0)]]) == {(20.0, 0.0)}


def test_the_cars_start_has_room_round_it():
    grid = c.Grid((-20.0, -20.0, 20.0, 20.0))
    grid.fill(SQUARE, 1)
    x, y = grid.nearest_free(-15.0, -15.0)
    assert 0.5 < x < 9.5 and 0.5 < y < 9.5
    assert c.Grid((0.0, 0.0, 5.0, 5.0)).nearest_free(1.0, 1.0) is None


def test_build_keeps_the_tunnel_and_the_tree_right(tmp_path):
    built = c.build(read_small(tmp_path), (-5, -5, 30, 30))
    meshes, _, grid, _, trunks, report, lots, _, _ = built
    assert report['lots'] == 1 and len(lots) == 1
    assert report['paths'] == 0, 'a footway in a tunnel is under the ground'
    assert report['trees'] == 1 and len(trunks) == 1
    assert meshes['lot'].vertices and meshes['leaves'].vertices


def test_heights_come_from_the_map_then_a_guess():
    assert c.floors_of({'height': '12 m'}) == 12.0
    assert c.floors_of({'building:levels': '5'}) == 5 * c.FLOOR_HEIGHT
    assert c.floors_of({'amenity': 'shelter'}) == 3.0
    assert c.floors_of({}, 'a') == c.floors_of({}, 'a')


def test_a_line_moved_left_stays_its_distance_round_a_bend():
    moved = c.offset_line([(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)], 1.0)
    assert moved[0] == pytest.approx((0.0, 1.0))
    assert moved[1] == pytest.approx((9.0, 1.0))    # the mitre: 1 m from both segments
    assert moved[2] == pytest.approx((9.0, 10.0))
    right = c.offset_line([(0.0, 0.0), (10.0, 0.0)], -2.0)
    assert right == pytest.approx([(0.0, -2.0), (10.0, -2.0)])


def test_a_painted_road_has_an_edge_line_each_side_inside_its_edges():
    shapes = c.edge_lines([(0.0, 0.0), (20.0, 0.0)], 7.0)
    assert len(shapes) == 2
    ys = sorted(sum(p[1] for p in s) / len(s) for s in shapes)
    assert ys == pytest.approx([-3.5 + c.EDGE_INSET, 3.5 - c.EDGE_INSET])
    for s in shapes:
        width = max(p[1] for p in s) - min(p[1] for p in s)
        assert width == pytest.approx(c.LINE_WIDTH)


def test_road_widths_come_from_the_map_then_their_kind():
    assert c.road_width({'width': '7.5', 'highway': 'service'}) == 7.5
    assert c.road_width({'lanes': '2', 'highway': 'service'}) == 2 * c.LANE_WIDTH
    assert c.road_width({'highway': 'service'}) == c.ROAD_WIDTHS['service']


def test_ndts_guess_stays_above_the_floor_and_on_the_shapes():
    points = c.guess_ndt([([(0.0, 0.0), (10.0, 0.0)], 3.0)], [])
    assert len(points) > 100
    assert points[:, 2].min() >= c.NDT_FLOOR
    assert points[:, 2].max() <= 3.0
    assert np.allclose(points[:, 1], 0.0)


def test_textures_tile_and_bump_maps_are_flat_on_a_flat_picture():
    noise = c.periodic_noise(64, 3.0, seed=1)
    assert abs(noise).max() <= 1.0
    # Its edges meet: no bigger a step across the seam than anywhere else.
    assert abs(noise[0] - noise[-1]).max() < 3.0 * abs(noise[1:] - noise[:-1]).max()
    flat = c.normal_map(np.zeros((8, 8)), 5.0)
    assert (flat[..., 2] == 255).all() and (flat[..., 0] == 127).all()


def test_the_world_has_a_stop_sign_at_each_stop_facing_the_traffic():
    sdf = c.world_sdf(['grass'], (45.386, -75.696), signs=[(10.0, -4.5, math.pi)])
    assert sdf.count('<uri>model://stop_sign</uri>') == 1
    assert '<name>stop_sign_0</name>' in sdf
    assert '<pose>10.00 -4.50 0 0 0 3.1416</pose>' in sdf
    assert 'model://stop_sign' not in c.world_sdf(['grass'], (45.386, -75.696))


def test_lanes_yaml_keeps_each_stop_line_and_its_way():
    stops = [{'x': 45.5123, 'y': 0.0, 'heading': 0.123456, 'road': 'East',
              'right': (45.5, -3.5), 'left': (45.5, 3.5), 'sign': (45.5, -4.5, math.pi)}]
    assert c.lane_stops(stops) == [{'x': 45.51, 'y': 0.0, 'heading': 0.1235, 'road': 'East',
                                    'across': 7.0}]


def test_lane_paint_follows_the_maps_tags():
    assert c.lane_paint({'oneway': 'yes', 'lanes': '3'}, 10.5) == {
        'lanes': 3, 'centre': 'none', 'markings': True}
    assert c.lane_paint({'lanes': '4'}, 14.0)['centre'] == 'double'
    assert c.lane_paint({'overtaking': 'no'}, 7.0) == {
        'lanes': 2, 'centre': 'solid', 'markings': True}
    assert c.lane_paint({}, 7.0)['centre'] == 'dashed'
    assert c.lane_paint({'lane_markings': 'no'}, 7.0)['markings'] is False


def test_to_orin_copies_what_the_stands_model_reads(tmp_path):
    with pytest.raises(FileNotFoundError, match='pixi run campus'):
        c.orin_copy(tmp_path, 'orin')
    (tmp_path / 'campus.sdf').write_text('<sdf/>')
    (tmp_path / 'place.yaml').write_text('start: {}')
    (tmp_path / 'meshes').mkdir()
    (tmp_path / 'textures').mkdir()
    mkdir, scp = c.orin_copy(tmp_path, 'orin')
    assert mkdir == ['ssh', 'orin', 'mkdir -p aav/maps/campus']
    assert scp[:3] == ['scp', '-q', '-r'] and scp[-1] == 'orin:aav/maps/campus/'
    assert [Path(p).name for p in scp[3:-1]] == ['campus.sdf', 'place.yaml', 'meshes',
                                                 'textures']


def test_to_orin_takes_what_the_web_page_draws_too(tmp_path):
    campus = tmp_path / 'campus'
    for folder in ('meshes', 'textures', 'chunks'):
        (campus / folder).mkdir(parents=True)
    for name in ('campus.sdf', 'place.yaml', 'lanes.yaml'):
        (campus / name).write_text('')
    (tmp_path / 'streets').mkdir()
    (tmp_path / 'streets' / 'ottawa.pmtiles').write_text('')
    _, world, mkdir, streets = c.orin_copy(campus, 'orin')
    assert [Path(p).name for p in world[-3:-1]] == ['chunks', 'lanes.yaml']
    # Where aav_web --maps ~/aav/maps looks for it.
    assert mkdir == ['ssh', 'orin', 'mkdir -p aav/maps/streets']
    assert streets == ['scp', '-q', str(tmp_path / 'streets' / 'ottawa.pmtiles'),
                       'orin:aav/maps/streets/']


RIVER_OSM = """<osm>
 <node id="1" lat="-20" lon="-20"/><node id="2" lat="-20" lon="60"/>
 <node id="3" lat="0" lon="60"/><node id="4" lat="0" lon="-20"/>
 <node id="5" lat="-30" lon="10"/><node id="6" lat="10" lon="10"/><node id="7" lat="-10" lon="10"/>
 <way id="1"><nd ref="1"/><nd ref="2"/><nd ref="3"/><nd ref="4"/><nd ref="1"/>
   <tag k="natural" v="water"/><tag k="water" v="river"/><tag k="name" v="Rideau River"/></way>
 <way id="2"><nd ref="5"/><nd ref="7"/><nd ref="6"/>
   <tag k="highway" v="service"/><tag k="bridge" v="yes"/></way>
</osm>"""


def build_river(tmp_path):
    path = tmp_path / 'river.osm'
    path.write_text(RIVER_OSM)
    return c.build(c.read_osm(path, lambda lat, lon: (lon, lat)), (-5, -25, 30, 5))


def test_the_water_lies_below_its_banks_and_runs_past_the_box(tmp_path):
    meshes, _, grid, *_, water = build_river(tmp_path)
    assert c.WATER_Z < c.ROAD_Z < c.GRASS_Z and c.BANK_FOOT < c.WATER_Z
    zs = {round(v[2], 3) for v in meshes['water'].vertices}
    assert zs == {c.WATER_Z}
    xs = [v[0] for v in meshes['water'].vertices]
    assert min(xs) < -5 - c.WATER_REACH + 1 and max(xs) > 30 + c.WATER_REACH - 1
    bank = meshes['bank'].vertices
    assert bank and min(v[2] for v in bank) == c.BANK_FOOT
    assert max(v[2] for v in bank) == c.GRASS_Z
    areas, outer, inner = water
    assert len(areas) == 1 and outer == c.grown((-5, -25, 30, 5), c.WATER_REACH)
    assert inner.any()


def test_a_bridge_stays_drivable_and_the_water_never_is(tmp_path):
    _, _, grid, *_ = build_river(tmp_path)
    assert grid.is_free(10.0, -10.0), 'the road over the river'
    assert not grid.is_free(20.0, -10.0), 'the river beside it'


def test_no_grass_over_the_water(tmp_path):
    meshes, *_ = build_river(tmp_path)
    for v in meshes['grass'].vertices:
        inside = -20 < v[0] < 60 and -20 < v[1] < 0
        assert not inside or v[0] in (-20.0, 60.0) or abs(v[1]) < 0.5 or abs(v[1] + 20) < 0.5


def test_the_water_map_says_how_far_the_bank_is_and_what_the_water_is(tmp_path):
    from PIL import Image
    meshes, _, grid, *_, (areas, outer, inner) = build_river(tmp_path)
    picture = c.water_map(areas, outer, inner, grid)
    path = tmp_path / 'water_map.png'
    c.save_water_map(picture, outer, path)
    read = Image.open(path)
    west, south, cell = (float(v) for v in read.text['aav-water'].split())
    assert (west, south, cell) == (outer[0], outer[1], c.WATER_MAP_CELL)

    def at(x, y):
        return picture[int((outer[3] - y) / cell), int((x - west) / cell)]
    assert at(40.0, -10.0)[0] > at(55.0, -10.0)[0] > 0, 'deeper in, farther from a bank'
    assert at(40.0, -10.0)[1] == c.WATER_KINDS['river']
    assert at(40.0, 40.0)[0] == 0, 'land'


def test_each_water_is_its_own_kind():
    assert c.water_kind({'water': 'river'}) == 'river'
    assert c.water_kind({'natural': 'water', 'name': 'Rideau Canal'}) == 'canal'
    assert c.water_kind({'water': 'lake', 'name': "Dow's Lake"}) == 'canal'
    assert c.water_kind({'water': 'pond'}) == 'pond'


def test_every_building_in_the_facts_file_can_be_drawn():
    looks = c.read_looks()
    assert len(looks) >= 49
    codes = {look.code for look in looks.values()}
    assert {'DT', 'ML', 'MC', 'TC', 'IH', 'GH'} <= codes
    for key, look in looks.items():
        assert key.startswith('w') and key[1:].isdigit()
        assert look.material in c.FAMILIES, look.name
        assert look.windows in c.PATTERNS, look.name
        assert look.mesh in c.FACADES or look.mesh in ('glass', 'fabric')
        assert look.storeys >= 1
        assert all(0.0 <= t <= 2.0 for t in look.tint)
    dunton = next(look for look in looks.values() if look.code == 'DT')
    assert dunton.storeys == 22 and dunton.mesh == 'brick_full'


def test_a_tint_draws_the_wall_its_own_colour():
    assert c.linear('#ffffff') == (1.0, 1.0, 1.0)
    assert c.linear('#000000') == (0.0, 0.0, 0.0)
    assert abs(c.linear('#808080')[0] - 0.2159) < 1e-3
    picture, _ = c.facade_picture('brick', 'punched', size=128)
    grey, alpha = picture[..., 0] / 255.0, picture[..., 1]
    wall = np.where(grey <= 0.04045, grey / 12.92, ((grey + 0.055) / 1.055) ** 2.4)[alpha == 255]
    assert abs(wall.mean() - c.WALL_LINEAR) < 0.02
    assert (alpha == 0).mean() > 0.1, 'punched windows are glass'
    blank, _ = c.facade_picture('metal', 'blank', size=64)
    assert (blank[..., 1] == 255).all()
    curtain, _ = c.facade_picture('glass', size=64)
    assert (curtain[..., 1] == 0).mean() > 0.5


def test_a_mesh_writes_its_corners_colours_only_if_it_has_them(tmp_path):
    plain, tinted = c.Mesh(), c.Mesh()
    plain.flat(SQUARE, 0.0)
    tinted.flat(SQUARE, 0.0, colour=(0.5, 0.25, 1.0))
    plain.write(tmp_path / 'p.obj')
    tinted.write(tmp_path / 't.obj')
    assert all(len(line.split()) == 4 for line in (tmp_path / 'p.obj').read_text().splitlines()
               if line.startswith('v '))
    assert '0.5000 0.2500 1.0000' in (tmp_path / 't.obj').read_text()


def test_a_dome_meets_the_ground_at_its_edge_and_a_vault_its_eaves():
    box = [(0.0, 0.0), (70.0, 0.0), (70.0, 30.0), (0.0, 30.0), (0.0, 0.0)]
    top = c.dome(box, 12.0)
    assert abs(top(35.0, 15.0) - (c.BASE_Z + 12.0)) < 1e-6
    for x, y in ((0.0, 15.0), (35.0, 0.0), (70.0, 30.0)):
        assert abs(top(x, y) - c.BASE_Z) < 1e-6
    arch = c.vault(box, 10.0, 4.0)
    assert abs(arch(35.0, 0.0) - 10.0) < 1e-6 and abs(arch(35.0, 15.0) - 14.0) < 1e-6
    roof = c.Mesh()
    c.curved_roof(roof, box, top)
    zs = [v[2] for v in roof.vertices]
    assert max(zs) > 11.0 and len(roof.vertices) < 30000
    assert all(abs(n[2]) > 0.0 for n in roof.normals)


def test_narrow_wings_come_off_a_footprint():
    # A 40 x 20 block with an 8 m wide wing 20 m long below it.
    ring = [(0.0, 0.0), (40.0, 0.0), (40.0, 20.0), (0.0, 20.0), (0.0, 0.0)]
    with_wing = [(0.0, 0.0), (16.0, 0.0), (16.0, -20.0), (24.0, -20.0), (24.0, 0.0),
                 (40.0, 0.0), (40.0, 20.0), (0.0, 20.0), (0.0, 0.0)]
    assert c.split_wings(ring, 12.0) == ([ring], [])
    main, wings = c.split_wings(with_wing, 12.0)
    assert len(main) == 1 and len(wings) == 1
    assert abs(abs(c.signed_area(wings[0])) - 160.0) < 25.0
    assert abs(abs(c.signed_area(main[0])) - 800.0) < 40.0


def test_a_styled_building_keeps_its_footprint_on_the_map(tmp_path):
    osm = OSM.replace('</osm>', """ <way id="20"><nd ref="1"/><nd ref="2"/><nd ref="3"/>
   <nd ref="4"/><nd ref="1"/><tag k="building" v="university"/></way></osm>""").replace(
        '<tag k="amenity" v="parking"/><tag k="name" v="P4"/>', '')
    path = tmp_path / 'b.osm'
    path.write_text(osm)
    campus = c.read_osm(path, lambda lat, lon: (lon, lat))
    look = c.Look('XX', 'A hall', 'red brick', '#a27967', 5, 'punched')
    styled = c.build(campus, (-5, -5, 30, 30), looks={'w20': look})
    plain = c.build(campus, (-5, -5, 30, 30), looks={})
    assert (styled[2].free == plain[2].free).all(), 'the costmap is the footprint either way'
    meshes, _, _, walls, _, report, _, _, _ = styled
    assert report['styled'] == 1 and not meshes['brick'].vertices
    assert meshes['brick_punched'].vertices and meshes['roof_flat'].vertices
    assert max(v[2] for v in meshes['brick_punched'].vertices) == 5 * c.FLOOR_HEIGHT
    assert c.objects(walls, [])[-1]['height'] == 5 * c.FLOOR_HEIGHT


def test_stall_lines_stand_square_off_an_aisle_inside_the_room():
    # A 40 m by 30 m lot, an aisle of 6 m along its middle (y = 15): a row each side.
    grid = c.Grid((0.0, 0.0, 40.0, 30.0))
    room = np.zeros_like(grid.free)
    cv2_fill = c.cv2.fillPoly
    cv2_fill(room, [grid.pixels([(0, 0), (40, 0), (40, 30), (0, 30)])], 1)
    cv2_fill(room, [grid.pixels([(0, 12), (40, 12), (40, 18), (0, 18)])], 0)
    lines = c.stall_lines([([(2.0, 15.0), (38.0, 15.0)], 6.0)], room, grid)
    assert len(lines) > 20
    for a, b in lines:
        assert a[0] == pytest.approx(b[0])                   # square off the aisle
        assert math.dist(a, b) == pytest.approx(c.STALL_DEPTH)
        assert min(a[1], b[1]) >= 0.0 and max(a[1], b[1]) <= 30.0
    xs = sorted({round(a[0], 2) for a, _ in lines})
    assert xs[1] - xs[0] == pytest.approx(c.STALL_EVERY)
    # No room past the aisle's sides: no stalls.
    assert c.stall_lines([([(2.0, 15.0), (38.0, 15.0)], 6.0)], np.zeros_like(room), grid) == []


def test_a_lots_aisles_are_the_lot_not_darker_road(tmp_path):
    # The service road round the small lot (way 12) lies inside it: left to the lot's
    # own surface, so the lot reads as one even asphalt (Ben, 6 Dec, lot P4).
    meshes = c.build(read_small(tmp_path), (-5, -5, 30, 30))[0]
    road = np.array(meshes['road'].vertices)[:, :2].reshape(-1, 3, 2).mean(axis=1)
    inside_lot = (road[:, 0] > 1) & (road[:, 0] < 9) & (road[:, 1] > 1) & (road[:, 1] < 9)
    assert not inside_lot.any()
    assert len(road) > 0                                 # way 11, outside the lot, stays


def test_a_wide_strip_crossing_a_road_at_a_slant_stops_with_no_corner_on_it():
    # A road from x = 0 to 10; a 4 m strip crossing it at 45 degrees.
    grid = c.Grid((-30.0, -30.0, 40.0, 40.0))
    grid.fill([(0.0, -30.0), (10.0, -30.0), (10.0, 40.0), (0.0, 40.0), (0.0, -30.0)], 1)
    parts = c.off_pavement([(-15.0, -15.0), (25.0, 25.0)], grid, half=2.0)
    assert len(parts) == 2
    for part in parts:
        for shape in c.strip_quads(part, 4.0, corners=False):
            for x, y in shape:
                assert not grid.is_free(x, y) or x in (0.0, 10.0), (x, y)


LAMP_OSM = """<osm>
 <node id="1" lat="0" lon="0"/><node id="2" lat="0" lon="100"/>
 <node id="3" lat="6" lon="20"><tag k="highway" v="street_lamp"/>
   <tag k="lamp_mount" v="bent_mast"/><tag k="height" v="11"/></node>
 <node id="4" lat="-5" lon="60"><tag k="highway" v="street_lamp"/></node>
 <node id="5" lat="80" lon="60"><tag k="highway" v="street_lamp"/>
   <tag k="lamp_mount" v="straight_mast"/></node>
 <node id="6" lat="900" lon="60"><tag k="highway" v="street_lamp"/></node>
 <way id="10"><nd ref="1"/><nd ref="2"/><tag k="highway" v="tertiary"/></way>
</osm>"""


def test_street_lamps_stand_where_openstreetmap_says_and_reach_over_the_road(tmp_path):
    path = tmp_path / 'lamps.osm'
    path.write_text(LAMP_OSM)
    campus = c.read_osm(path, lambda lat, lon: (lon, lat))
    assert len(campus.lamps) == 4
    box = (-10, -20, 110, 110)
    grid = c.Grid(box, cell=1.0)
    grid.line([(0, 0), (100, 0)], 1, width=5)
    roads = [line.points for line in campus.lines if line.tags.get('highway') in c.ROAD_WIDTHS]
    lamps = c.street_lamps(campus.lamps, roads, grid, box)
    # The one outside the box is left out.
    assert len(lamps) == 3
    tall, short, far = lamps
    # Its own height, its arm over the road (south of it: -90 degrees).
    assert (tall['x'], tall['y'], tall['height'], tall['arm']) == (20.0, 6.0, 11.0, c.LAMP_ARM)
    assert tall['yaw'] == pytest.approx(-math.pi / 2, abs=1e-3)
    assert 'guessed' not in tall and tall['z'] == c.GRASS_Z
    # Its head over the grass still (the road's 5 cells wide): the pool on the grass.
    assert tall['under'] == c.GRASS_Z
    # No height: guessed; north over the road; no mount said: a bent mast's arm.
    assert short['guessed'] and short['height'] == c.LAMP_HEIGHT
    assert short['yaw'] == pytest.approx(math.pi / 2, abs=1e-3)
    # 80 m from any road: no arm; a straight mast's usual height.
    assert far['arm'] == 0.0 and far['height'] == c.LAMP_HEIGHTS['straight_mast']


def test_with_no_lamps_in_the_map_one_every_30_m_on_alternating_sides():
    lamps = c.spaced_lamps([[(0.0, 0.0), (100.0, 0.0)]], [8.0])
    assert [lamp['x'] for lamp in lamps] == [15.0, 45.0, 75.0]
    assert [lamp['y'] for lamp in lamps] == [5.0, -5.0, 5.0]
    # Each arm reaches back over the road.
    assert lamps[0]['yaw'] == pytest.approx(-math.pi / 2, abs=1e-3)
    assert lamps[1]['yaw'] == pytest.approx(math.pi / 2, abs=1e-3)
    assert all(lamp['guessed'] for lamp in lamps)


def test_lamps_go_in_the_chunk_their_foot_stands_in(tmp_path):
    lamps = [{'x': 1.0, 'y': 1.0}, {'x': 70.0, 'y': -1.0}, {'x': 63.9, 'y': 0.0}]
    chunks = c.lamp_chunks(lamps, (0.0, 0.0), 64.0)
    assert sorted(chunks) == [(0, 0), (1, -1)]
    assert len(chunks[(0, 0)]) == 2
    out = tmp_path / 'campus'
    (out / 'chunks').mkdir(parents=True)
    (out / 'chunks' / 'chunks.yaml').write_text(
        '# a comment\nversion: 3\norigin: [0.0, 0.0]\nsize: 64.0\nlayers: {scene: 1}\n')
    assert c.write_lamps(out, lamps) == 2
    manifest = (out / 'chunks' / 'chunks.yaml').read_text()
    assert manifest.startswith('# a comment') and 'lamps: 2' in manifest
    assert (out / 'chunks' / 'lamps' / '1_-1.yaml').exists()
    assert 'lamps:' in (out / 'lamps.yaml').read_text()
