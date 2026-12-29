"""
lab.launch.py: the Lab on a Mac (the real lidar and a camera, the Lab page, no car).

Each test runs the launch file's own setup and looks at what it would start. Nothing
starts: no ROS.
"""

import importlib.util
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import IncludeLaunchDescription
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
import pytest


def load(package, name):
    path = os.path.join(get_package_share_directory(package), 'launch', name)
    spec = importlib.util.spec_from_file_location(name.replace('.', '_'), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


LAB = load('aav_bringup', 'lab.launch.py')
WRITTEN = []
LAB.group_file = lambda blocks: WRITTEN.append(blocks) or '/nowhere.yaml'


def text(value):
    return value if isinstance(value, str) else perform_substitutions(LaunchContext(), value)


def setup(tmp_path, **args):
    """Return the nodes, the included files with their arguments, and the actions."""
    context = LaunchContext()
    for declared in LAB.generate_launch_description().get_launch_arguments():
        context.launch_configurations[declared.name] = perform_substitutions(
            context, declared.default_value)
    context.launch_configurations['lab'] = str(tmp_path / 'lab')
    context.launch_configurations.update(args)
    actions = LAB.parts(context)
    nodes = [(a.node_package, a.node_executable) for a in actions if isinstance(a, Node)]
    files = {}
    for a in actions:
        if isinstance(a, IncludeLaunchDescription):
            a.launch_description_source.get_launch_description(LaunchContext())
            files[os.path.basename(a.launch_description_source.location)] = {
                text(k): text(v) for k, v in a.launch_arguments}
    return nodes, files, actions


def group_file(actions):
    """Return the lidar group's parameter blocks, as written for it."""
    group = next(a for a in actions if isinstance(a, Node)
                 and a.node_executable == 'lidar_group')
    assert [text(a) for a in group._Node__arguments] == ['--nodes', 'voxels,things']
    return WRITTEN[-1]


def test_the_lidar_group_reads_the_baked_room(tmp_path):
    _, _, actions = setup(tmp_path, camera='/pictures/person.jpg')
    blocks = group_file(actions)
    things = blocks['/things']['ros__parameters']
    assert things['background_scene'] == str(tmp_path / 'lab' / 'scene.yaml')
    assert things['names'] is True          # a camera: the things get its names
    assert things['radar'] is False
    voxels = blocks['/voxels']['ros__parameters']
    assert len(voxels['lidar_xyz']) == 3 and len(voxels['body']) == 3
    assert (tmp_path / 'lab').is_dir()      # the web page writes there


def test_the_real_lidar_and_the_web_page_with_the_lab(tmp_path):
    _, files, _ = setup(tmp_path)
    sensors = files['sensors.launch.py']
    assert (sensors['lidar'], sensors['imu'], sensors['gps']) == ('true', 'false', 'false')
    assert (sensors['lidar_ip'], sensors['lidar_port']) == ('192.168.1.201', '2368')
    if not LAB.installed('aav_hud'):
        # colcon test sees only aav_bringup's dependencies; aav_hud is not one (the car).
        pytest.skip('aav_hud is not on this path')
    web = files['web.launch.py']
    assert web['lab'] == str(tmp_path / 'lab')
    # Nothing can move a car: no stands (the pedals), no ESP32, this computer only.
    assert (web['stands'], web['esp32'], web['bind']) == ('false', '', '127.0.0.1')


def test_a_camera_number_stays_a_string(tmp_path):
    value = LAB.camera_parameters('0', '1.2')['filename']
    assert value.value_type is str and value.value == '0'
    if not LAB.installed('image_publisher'):
        pytest.skip('image_publisher is not on this path')
    nodes, files, _ = setup(tmp_path, camera='0')
    assert ('image_publisher', 'image_publisher_node') in nodes
    assert files['detector.launch.py']['image'] == '/sensors/camera/front_left/image_raw'
    assert files['detector.launch.py']['publish_image'] == 'false'


def test_no_camera_by_default(tmp_path):
    nodes, files, actions = setup(tmp_path)
    assert ('image_publisher', 'image_publisher_node') not in nodes
    assert 'detector.launch.py' not in files
    assert group_file(actions)['/things']['ros__parameters']['names'] is False


def test_nothing_that_drives(tmp_path):
    nodes, files, _ = setup(tmp_path)
    packages = {p for p, _ in nodes}
    for driver in ('twist_mux', 'aav_ego', 'aav_spine', 'aav_spine_bridge', 'aav_io_mux'):
        assert driver not in packages
    assert not {'car.launch.py', 'navigation.launch.py', 'io_mux.launch.py'} & set(files)


def test_the_voxel_map_takes_a_baked_room_only_once_there(tmp_path):
    if not LAB.installed('aav_voxel_map'):
        pytest.skip('aav_voxel_map is not on this path')
    _, files, _ = setup(tmp_path)
    assert files['voxel_map.launch.py']['background'] == ''
    (tmp_path / 'lab' / 'voxels').mkdir()
    _, files, _ = setup(tmp_path)
    assert files['voxel_map.launch.py']['background'] == str(tmp_path / 'lab' / 'voxels')
    assert files['voxel_map.launch.py']['background_frame'] == 'base_link'


def test_things_take_the_cubes_not_on_the_bake_only_once_there(tmp_path):
    """With the room's voxels baked, things groups /perception/voxel_map/new (the design)."""
    if not LAB.installed('aav_voxel_map'):
        pytest.skip('aav_voxel_map is not on this path')
    _, _, actions = setup(tmp_path)
    assert group_file(actions)['/things']['ros__parameters']['cubes_from'] == 'voxels'
    (tmp_path / 'lab' / 'voxels').mkdir()
    _, _, actions = setup(tmp_path)
    assert group_file(actions)['/things']['ros__parameters']['cubes_from'] == 'voxel_map'
