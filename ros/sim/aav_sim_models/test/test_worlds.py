"""
Ravensim's worlds: which ones render the car's sensors, and the road world against the bench.

No ROS needed. The road world must stay the bench world (aav_bench/config/bench.yaml): the
same lane, paint, stop sign and obstacle, so a check passed on one means the same on the
other. Every world sits on the GPS datum (aav_localization/config/navsat.yaml).
"""

import math
from pathlib import Path
from xml.etree import ElementTree

from aav_sim_models import worlds
import pytest
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
SRC = PACKAGE.parents[1]
BENCH = yaml.safe_load((SRC / 'sim' / 'aav_bench' / 'config' / 'bench.yaml').read_text())
CAMERA = BENCH['mock_camera']['ros__parameters']
RADAR = BENCH['mock_radar']['ros__parameters']


def sdf(path):
    return ElementTree.parse(path).getroot()


def numbers(text):
    return [float(v) for v in text.split()]


def visual(root, name):
    found = [v for v in root.iter('visual') if v.get('name') == name]
    assert len(found) == 1, f'one visual called {name}'
    return found[0]


def test_world_files_and_an_unknown_world():
    for world in ('empty', 'test_lot', 'road'):
        assert worlds.world_file(str(PACKAGE), world).endswith(f'worlds/{world}.sdf')
    with pytest.raises(ValueError, match='road'):
        worlds.world_file(str(PACKAGE), 'moon')


def test_the_campus_is_made_not_kept(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    with pytest.raises(ValueError, match='pixi run campus'):
        worlds.world_file(str(PACKAGE), worlds.CAMPUS)
    sdf = tmp_path / worlds.CAMPUS_SDF
    sdf.parent.mkdir(parents=True)
    sdf.write_text('<sdf/>')
    assert worlds.world_file(str(PACKAGE), worlds.CAMPUS) == str(sdf.resolve())


def test_the_campus_says_where_the_car_starts():
    place = 'start: {x: 49.25, y: -70.75, yaw: 0.0}\n'
    assert worlds.campus_start(place) == (49.25, -70.75, 0.0)
    assert worlds.campus_spot('P4', place) == (49.25, -70.75, 0.0)
    assert worlds.campus_spot('edc', place) == worlds.CAMPUS_SPOTS['edc']


def test_an_unknown_spot_is_refused():
    with pytest.raises(ValueError, match='edc, p4'):
        worlds.campus_spot('library', 'start: {x: 0, y: 0, yaw: 0}\n')


def test_the_edc_spot_is_where_its_gps_says():
    # navsat.yaml's datum, x east and y north, as robot_localization's local plane.
    lat0, lon0 = 45.386, -75.696
    x, y, _ = worlds.CAMPUS_SPOTS['edc']
    lat = lat0 + math.degrees(y / 6378137.0)
    lon = lon0 + math.degrees(x / (6378137.0 * math.cos(math.radians(lat0))))
    # Within the lot north of the Engineering Design Center (OpenStreetMap).
    assert 45.3849 < lat < 45.3855 and -75.6990 < lon < -75.6980


def test_the_road_and_lot_worlds_render_sensors():
    def renders(world):
        return worlds.has_sensors(worlds.world_file(str(PACKAGE), world))
    assert renders('road')
    assert not renders('empty')      # headless anywhere: CI on Linux, oirp-spss
    assert renders('test_lot')


def test_ravensim_renders_cameras_where_the_world_has_sensors():
    road = worlds.world_file(str(PACKAGE), 'road')
    empty = worlds.world_file(str(PACKAGE), 'empty')
    assert worlds.DEFAULT_SIMULATOR == 'ravensim'
    assert worlds.has_cameras(road) and not worlds.has_cameras(empty)
    with pytest.raises(ValueError, match='simulator:=unity'):
        worlds.check_simulator('unity')


def test_no_gazebo_plugin_is_left_in_a_world():
    for path in sorted((PACKAGE / 'worlds').glob('*.sdf')):
        names = [p.get('name') for p in sdf(path).iter('plugin')]
        assert all(n == worlds.SENSORS for n in names), path.name


def test_a_campus_made_before_gazebo_went_still_renders(tmp_path):
    old = tmp_path / 'campus.sdf'
    old.write_text('<sdf><world><plugin name="gz::sim::systems::Sensors"/></world></sdf>')
    assert worlds.has_sensors(str(old))


def test_the_old_simulator_name_works_for_one_release_and_gazebo_is_gone():
    assert worlds.check_simulator('ravensim') == 'ravensim'
    with pytest.raises(ValueError, match='old name'):
        worlds.check_simulator('own')
    with pytest.raises(ValueError, match='Gazebo was removed'):
        worlds.check_simulator('gazebo')


def test_the_cameras_lockstep_when_drawn_in_software():
    assert not worlds.camera_lockstep('auto', {})
    assert worlds.camera_lockstep('auto', {worlds.SOFTWARE_GL_VAR: '1'})
    assert worlds.camera_lockstep('true', {})
    assert not worlds.camera_lockstep('False', {worlds.SOFTWARE_GL_VAR: '1'})
    with pytest.raises(ValueError, match='auto, true or false'):
        worlds.camera_lockstep('sometimes', {})


def test_our_cameras_run_from_the_repository_on_the_world_file():
    root = worlds.repo_root(__file__)
    assert (Path(root) / worlds.SIM_CAMERAS).is_file()
    cmd = worlds.sim_cameras_command(root, '/w/road.sdf', ['/m1', '/m2'], chase=False,
                                     relay='/vehicle/sim/camera/front_left/image_raw')
    assert cmd[:2] == ['cargo', 'run'] and '--features' in cmd
    tail = cmd[cmd.index('--') + 1:]
    assert tail[:3] == ['--ros', '--pose', 'truth']
    # The body on springs (body_springs:=true): the cameras ride the sprung body.
    sprung = worlds.sim_cameras_command(root, 'w', [], sprung=True)
    assert sprung[sprung.index('--pose') + 1] == 'sprung'
    assert tail[tail.index('--world') + 1] == '/w/road.sdf'
    assert tail[tail.index('--models') + 1] == '/m1:/m2'
    assert tail[tail.index('--cameras') + 1] == 'front_left,front_right,rear'
    relay = 'front_left=/vehicle/sim/camera/front_left/image_raw'
    assert tail[tail.index('--image-topic') + 1] == relay
    assert '--cameras' not in worlds.sim_cameras_command(root, 'w', [])
    chase = worlds.sim_cameras_command(root, 'w', [], only_chase=True)
    assert chase[chase.index('--cameras') + 1] == 'chase'
    assert tail[-2:] == ['--graphics', 'auto']
    looks = worlds.sim_cameras_command(root, 'w', [], looks='Simple')
    assert looks[-2:] == ['--graphics', 'simple']
    assert tail[-4:-2] == ['--season', 'auto']
    snowy = worlds.sim_cameras_command(root, 'w', [], time_of_year='christmas')
    assert snowy[-4:-2] == ['--season', 'christmas']
    # A car file's camera slot (RavenBody step 9): its arguments go through as they are.
    slot = ['--camera-rate', 'rear=5', '--camera-mount-error', 'front_left=0,0,0,0,0,0.05']
    with_slot = worlds.sim_cameras_command(root, 'w', [], extra=slot)
    at = with_slot.index('--camera-rate')
    assert with_slot[at:at + 4] == slot


def test_the_sun_time_goes_to_the_cameras_only_when_said():
    root = worlds.repo_root(__file__)
    assert '--sun-time' not in worlds.sim_cameras_command(root, 'w', [])
    sunny = worlds.sim_cameras_command(root, 'w', [], sun='2026-06-21T17:30')
    assert sunny[sunny.index('--sun-time') + 1] == '2026-06-21T17:30'
    # The look stays last, as before.
    assert sunny[-2:] == ['--graphics', 'auto']


def test_sun_time_words():
    assert worlds.sun_time('') == ''
    assert worlds.sun_time(' 2026-12-21T15:30 ') == '2026-12-21T15:30'
    assert worlds.sun_time('2026-06-21T21:30Z') == '2026-06-21T21:30Z'
    assert worlds.sun_time('2026-06-21T17:30:00-04:00') == '2026-06-21T17:30:00-04:00'
    for bad in ('noon', '2026-06-21', '17:30'):
        with pytest.raises(ValueError, match='a local time'):
            worlds.sun_time(bad)


def test_season_words():
    assert [worlds.season(w) for w in ('auto', 'Christmas', 'none')] == [
        'auto', 'christmas', 'none']
    with pytest.raises(ValueError, match='auto, christmas or none'):
        worlds.season('easter')
    # Tests and checks pin plain pictures and no season.
    assert worlds.TEST_LOOKS == ('graphics:=simple', 'season:=none')


def test_graphics_words():
    assert [worlds.graphics(w) for w in ('auto', 'pretty', 'SIMPLE')] == [
        'auto', 'pretty', 'simple']
    with pytest.raises(ValueError, match='auto, simple or pretty'):
        worlds.graphics('fancy')


def test_software_rendering_reaches_the_cameras():
    # tools/software_gl.sh's settings: more cargo features, and the Vulkan loader on a Mac.
    assert worlds.sim_cameras_features({}) == 'ros'
    extra = {worlds.FEATURES_VAR: 'vulkan-on-mac'}
    assert worlds.sim_cameras_features(extra) == 'ros,vulkan-on-mac'
    lib = {worlds.VULKAN_LIB_VAR: '/tmp/vk'}
    assert worlds.sim_cameras_env(lib, 'Darwin') == {'DYLD_LIBRARY_PATH': '/tmp/vk'}
    assert worlds.sim_cameras_env(lib, 'Linux') == {}
    assert worlds.sim_cameras_env({}, 'Darwin') == {}
    # In front of ROS's own libraries, never in their place.
    both = worlds.sim_cameras_env({**lib, 'DYLD_LIBRARY_PATH': '/ros/lib'}, 'Darwin')
    assert both == {'DYLD_LIBRARY_PATH': '/tmp/vk:/ros/lib'}


def test_every_world_is_named_aav_and_sits_on_the_datum():
    navsat = SRC / 'pose' / 'aav_localization' / 'config' / 'navsat.yaml'
    lat, lon, _ = yaml.safe_load(navsat.read_text())['navsat_transform']['ros__parameters'][
        'datum']
    for path in sorted((PACKAGE / 'worlds').glob('*.sdf')):
        world = sdf(path).find('world')
        assert world.get('name') == 'aav', path.name
        coordinates = world.find('spherical_coordinates')
        assert float(coordinates.findtext('latitude_deg')) == lat, path.name
        assert float(coordinates.findtext('longitude_deg')) == lon, path.name
        assert float(coordinates.findtext('heading_deg')) == 0.0, path.name


def model(root, name):
    found = [m for m in root.iter('model') if m.get('name') == name]
    assert len(found) == 1, f'one model called {name}'
    return found[0]


def placed(m):
    """Return a box model's pose (x, y, z) and its box's size (tools/road_world.py's)."""
    return (numbers(m.findtext('pose'))[:3],
            numbers(m.find('.//visual/geometry/box/size').text))


def test_the_road_is_the_bench_road():
    # Two lanes since 20 Dec (tools/road_world.py): the east one is the bench's lane, its
    # edge line on the right, the dashed centre line on its left.
    road = sdf(PACKAGE / 'worlds' / 'road.sdf')
    half = CAMERA['lane_width'] / 2.0
    (x, y, _), (length, width, _) = placed(model(road, 'road'))
    assert y == pytest.approx(CAMERA['road_y'] + half)
    assert width == pytest.approx(2.0 * (2.0 * half + CAMERA['shoulder']))
    centre = [m for m in road.iter('model') if m.get('name').startswith('centre_line_')]
    assert len(centre) > 5, 'a dashed centre line'
    for line, side in [(model(road, 'right_line'), -1.0)] + [(c, 1.0) for c in centre]:
        (_, ly, _), (_, lw, _) = placed(line)
        assert ly == pytest.approx(CAMERA['road_y'] + side * half)
        assert lw == CAMERA['line_width']
    # The road starts behind the car and runs well past the stop sign.
    assert x - length / 2.0 <= -10.0 and x + length / 2.0 >= 60.0


def test_the_stop_sign_is_the_benchs():
    road = sdf(PACKAGE / 'worlds' / 'road.sdf')
    signs = [i for i in road.iter('include') if i.findtext('uri') == 'model://stop_sign']
    assert len(signs) == 1
    x, y, z, _, _, yaw = numbers(signs[0].findtext('pose'))
    assert [x, y] == CAMERA['stop_signs']
    assert yaw == pytest.approx(3.14159265)      # facing the traffic, which drives east
    plate = visual(sdf(PACKAGE / 'models' / 'stop_sign' / 'model.sdf'), 'plate')
    assert numbers(plate.find('pose').text)[2] == CAMERA['sign_height']
    mesh = (PACKAGE / 'models' / 'stop_sign' / 'meshes' / 'stop_sign.obj').read_text()
    corners = [numbers(line[2:]) for line in mesh.splitlines() if line.startswith('v ')]
    assert 2.0 * max(abs(c[1]) for c in corners) == pytest.approx(CAMERA['sign_size'])


def test_the_obstacle_is_the_benchs():
    x1, y1, x2, y2 = RADAR['boxes']
    assert worlds.OBSTACLE == ((x1 + x2) / 2.0, (y1 + y2) / 2.0)
    box = sdf(PACKAGE / 'models' / 'obstacle' / 'model.sdf')
    size = numbers(box.find('.//visual/geometry/box/size').text)
    assert size == [x2 - x1, y2 - y1, RADAR['box_height']]
    assert numbers(box.find('.//link/pose').text)[2] == RADAR['box_height'] / 2.0  # on the ground


def test_the_road_worlds_lane_map_matches_its_tarmac_and_lines():
    lanes = yaml.safe_load((PACKAGE / 'worlds' / 'road.lanes.yaml').read_text())
    (road,) = lanes['roads']
    (x, y, _), (length, width, _) = placed(model(sdf(PACKAGE / 'worlds' / 'road.sdf'), 'road'))
    assert road['width'] == pytest.approx(width)
    assert road['lanes'] == 2 and not road['oneway']
    lane = (road['width'] - 2 * road['edge_inset']) / road['lanes']
    assert lane == pytest.approx(CAMERA['lane_width'])
    assert road['points'] == [[x - length / 2, y], [x + length / 2, y]]


def test_the_road_worlds_lane_layer_is_its_lanes_yaml(tmp_path, monkeypatch):
    # The lane layer plan, step 6: worlds/road.lanemap, a tiles folder of its own, holds
    # road.lanes.yaml's two lanes: the edge lines EDGE_INSET in from the tarmac's edges and
    # the centre line, end to end,
    # both ways, and its stop line where lanes.yaml's stop is.
    folder = PACKAGE / 'worlds' / 'road.lanemap'
    road = yaml.safe_load((PACKAGE / 'worlds' / 'road.lanes.yaml').read_text())
    lanes = road['roads'][0]
    half = lanes['width'] / 2 - lanes['edge_inset']
    manifest = yaml.safe_load((folder / 'chunks.yaml').read_text())
    files = sorted((folder / 'lanemap').glob('*.yaml'))
    assert manifest['layers']['lanemap'] == len(files)
    layer = {'lines': [], 'lanes': [], 'stops': []}
    for f in files:
        part = yaml.safe_load(f.read_text())
        for key in layer:
            layer[key] += part.get(key) or []
    middle = lanes['points'][0][1]
    lane = 2 * half / lanes['lanes']
    ys = sorted({p[1] for line in layer['lines'] for p in line['points']})
    assert ys == [middle - half, middle, middle + half]
    assert [p['paint'] for p in layer['lines'] if p['points'][0][1] == middle] == ['dashed'] * 2
    xs = sorted({p[0] for line in layer['lines'] for p in line['points']})
    assert (xs[0], xs[-1]) == tuple(p[0] for p in lanes['points'])
    assert sum(1 for lane in layer['lanes'] if lane.get('reversed')) == 2
    stop = road['stops'][0]
    (bar,) = layer['stops']
    assert {p[0] for p in bar['points']} == {stop['x']}
    # Across the east lane alone: the traffic going west has no stop.
    assert sorted(p[1] for p in bar['points']) == [stop['y'] - lane / 2, stop['y'] + lane / 2]
    assert worlds.lanemap_folder(str(PACKAGE), 'road', 'world') == str(folder)
    assert worlds.lanemap_folder(str(PACKAGE), 'road', '') == ''
    with pytest.raises(ValueError, match='no lane layer'):
        worlds.lanemap_folder(str(PACKAGE), 'test_lot', 'world')
    # The test lot has no lanes at all (lane_graph:=lanemap there: the lattice alone); the
    # road world has its lane map.
    assert not worlds.has_lane_map(str(PACKAGE), 'test_lot')
    assert worlds.has_lane_map(str(PACKAGE), 'road')
    monkeypatch.chdir(tmp_path)
    with pytest.raises(ValueError, match='pixi run campus'):
        worlds.lanemap_folder(str(PACKAGE), worlds.CAMPUS, 'world')


def test_the_lane_map_by_world(tmp_path, monkeypatch):
    assert worlds.lane_map_file(str(PACKAGE), 'road', '') == ''
    assert worlds.lane_map_file(str(PACKAGE), 'road', 'world').endswith('road.lanes.yaml')
    with pytest.raises(ValueError, match='no lane map'):
        worlds.lane_map_file(str(PACKAGE), 'test_lot', 'world')
    monkeypatch.chdir(tmp_path)
    with pytest.raises(ValueError, match='pixi run campus'):
        worlds.lane_map_file(str(PACKAGE), worlds.CAMPUS, 'world')
    mine = tmp_path / 'mine.yaml'
    mine.write_text('roads: []\n')
    assert worlds.lane_map_file(str(PACKAGE), 'empty', 'mine.yaml') == str(mine)


def test_a_twin_world_by_its_path(tmp_path):
    sdf = tmp_path / 'twin.sdf'
    with pytest.raises(ValueError, match='twin-world'):
        worlds.world_file(str(PACKAGE), str(sdf))
    sdf.write_text('<sdf/>')
    assert worlds.is_world_file(str(sdf)) and not worlds.is_world_file('test_lot')
    assert worlds.world_file(str(PACKAGE), str(sdf)) == str(sdf)
    assert worlds.twin(str(sdf)) == {'map': str(tmp_path / 'map2d.yaml'), 'ndt': '',
                                     'start': (0.0, 0.0, 0.0)}
    (tmp_path / 'twin.yaml').write_text('start: {x: 49.5, y: -60.0, yaw: 1.5}\n')
    (tmp_path / 'ndt.pcd').write_text('')
    t = worlds.twin(str(sdf))
    assert t['start'] == (49.5, -60.0, 1.5) and t['ndt'] == str(tmp_path / 'ndt.pcd')


@pytest.mark.parametrize('name', ['person', 'person_walking'])
def test_a_person_is_the_posts_box_to_the_rays_and_a_figure_to_the_cameras(name):
    model = sdf(PACKAGE / 'models' / name / 'model.sdf')
    post = sdf(PACKAGE / 'models' / 'post' / 'model.sdf')
    post_size = numbers(post.find('.//visual/geometry/box/size').text)
    rays = [v for v in model.iter('visual') if v.findtext('visibility_flags') == '1']
    drawn = [v for v in model.iter('visual') if v.findtext('visibility_flags') == '2']
    assert len(rays) == 1 and len(drawn) >= 10
    assert numbers(rays[0].find('geometry/box/size').text) == post_size
    assert numbers(rays[0].find('pose').text)[2] == post_size[2] / 2.0    # on the ground
    box = numbers(model.find('.//collision/geometry/box/size').text)
    assert box == post_size
    for v in drawn:
        x, y, z = numbers(v.find('pose').text)[:3]
        # Each part's middle near the box (a stride reaches a little past it), under its top.
        assert math.hypot(x, y) <= 0.35 and 0.0 < z < box[2], v.get('name')
        assert v.find('geometry/sphere') is None      # Ravensim draws no spheres
    legs = [numbers(v.find('pose').text)[4] for v in drawn if v.get('name').startswith('leg')]
    assert (max(abs(p) for p in legs) > 0.2) == (name == 'person_walking')   # mid-step


def test_courses_place_the_figures():
    tools = SRC.parent / 'tools'
    run = (tools / 'course_run.py').read_text()
    assert "models/person_walking/model.sdf'" in run
    assert 'position.z = 0.0' in run          # the walker's feet on the ground
    assert "'person': ('person', 0.0)" in (tools / 'courses.py').read_text()


def test_a_drones_cameras_are_drawn_under_its_own_name():
    command = worlds.rig_cameras_command('/repo', 'w.sdf', ['m'], 'quad/cameras.yaml', 'drone_1')
    assert command[command.index('--rig') + 1] == 'quad/cameras.yaml'
    assert command[command.index('--namespace') + 1] == 'drone_1'
    assert command[command.index('--pose') + 1] == 'truth'
    assert '--cameras' not in command       # every camera in its file


def test_the_landing_pads_files_are_there():
    pad = PACKAGE / 'models' / 'landing_pad'
    uris = [e.text for e in sdf(pad / 'model.sdf').iter() if e.tag in ('uri', 'albedo_map')]
    assert uris
    for uri in uris:
        assert (PACKAGE / 'models' / uri.removeprefix('model://')).is_file()
