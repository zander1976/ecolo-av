"""
The two parameter bugs of rclrs 0.8, on our own nodes (docs/rclrs-upstream.md).

Each test starts a real Rust node and asks it for its parameters, as `ros2 param` does.
None uses our `namespace='/'` workaround, so each fails on an rclrs without the fix.

| Test | Without the fix |
|---|---|
| the car's measured steering limit, from launch | the bridge steers by legacy.yaml's 0.5 |
| two parameter files, in three orders, beside a Python node | the node's own name always wins |
| `/**/joy_alive` in a YAML | never reaches the node |
| parameters read once at start-up | `ros2 param` does not know them |
| setting one of those | must be refused: the node would not listen |

Each run: its own ROS domain and localhost discovery, as test_rust_overrides.py.
"""

import os
import signal
import socket
import subprocess
import sys
import textwrap

import pytest

try:
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    import rclpy
    from rclpy.parameter import parameter_value_to_python
    from rcl_interfaces.msg import Parameter, ParameterValue
    from rcl_interfaces.srv import GetParameters, ListParameters, SetParameters
    HAVE_ROS = True
except ImportError:  # pragma: no cover - only without ROS
    HAVE_ROS = False

pytestmark = pytest.mark.skipif(not HAVE_ROS, reason='needs ROS 2 (pixi run test)')

MEASURED = 0.42     # rad: a steering limit no file of ours holds

PYTHON_NODE = """
import rclpy
rclpy.init()
rclpy.spin(rclpy.create_node('pose_check', namespace='/python',
                             automatically_declare_parameters_from_overrides=True))
"""


@pytest.fixture
def ros():
    domain = os.environ.get('AAV_TEST_DOMAIN') or str(200 + os.getpid() % 20)
    os.environ.update(ROS_DOMAIN_ID=domain, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    rclpy.init()
    node = rclpy.create_node('rclrs_parameters_test')
    yield node
    node.destroy_node()
    rclpy.try_shutdown()


@pytest.fixture
def start():
    """Start commands, each in its own process group; stop them all at the end."""
    running = []

    def run(*command):
        running.append(subprocess.Popen(command, stdout=subprocess.DEVNULL,
                                        stderr=subprocess.DEVNULL, start_new_session=True))

    yield run
    for process in running:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()


@pytest.fixture
def esp32():
    """Return the port of a pretend ESP32: the bridge opens it at start-up."""
    with socket.socket() as server:
        server.bind(('127.0.0.1', 0))
        server.listen(1)
        yield f'socket://127.0.0.1:{server.getsockname()[1]}'


def call(ros, kind, name, request, timeout=30.0):
    client = ros.create_client(kind, name)
    try:
        assert client.wait_for_service(timeout_sec=timeout), f'{name} never came up'
        future = client.call_async(request)
        rclpy.spin_until_future_complete(ros, future, timeout_sec=10.0)
        assert future.result() is not None, f'{name} never answered'
        return future.result()
    finally:
        ros.destroy_client(client)


def get(ros, node, *names):
    """Return {name: value}; None for a parameter the node does not know."""
    # An undeclared name can shorten the answer to a list: ask for one at a time.
    out = {}
    for name in names:
        values = call(ros, GetParameters, f'{node}/get_parameters',
                      GetParameters.Request(names=[name])).values
        out[name] = parameter_value_to_python(values[0]) if values else None
    return out


def program(package, name):
    return os.path.join(get_package_prefix(package), 'lib', package, name)


def config(package, name):
    return os.path.join(get_package_share_directory(package), 'config', name)


def test_a_launch_value_beats_the_nodes_yaml(ros, start, esp32, tmp_path):
    # legacy.launch.py's own node, without namespace='/': launch_ros then writes its
    # values under /**, after legacy.yaml's `legacy_uart_bridge:`.
    launch = tmp_path / 'bridge.launch.py'
    launch.write_text(textwrap.dedent(f"""
        from launch import LaunchDescription
        from launch_ros.actions import Node

        def generate_launch_description():
            return LaunchDescription([Node(
                package='aav_legacy', executable='legacy_uart_bridge',
                name='legacy_uart_bridge',
                parameters=[{config('aav_legacy', 'legacy.yaml')!r},
                            {{'port': {esp32!r}, 'max_steering_angle': {MEASURED}}}])])
        """))
    start('ros2', 'launch', str(launch))
    got = get(ros, '/legacy_uart_bridge', 'port', 'max_steering_angle')
    assert got == {'port': esp32, 'max_steering_angle': MEASURED}


# The files in the order given, and whose `leads` counts. In the last one ROS puts the
# second /** with the first, before the name: C++ and Python do the same (seen 27 Dec with
# twist_mux). A launch file with SetParameter gives that order, so our nodes keep
# namespace='/' with the fix too.
ORDERS = [
    (['name', 'wildcard'], 'wildcard'),
    (['wildcard', 'name'], 'name'),
    (['another', 'name', 'wildcard'], 'name'),
]


@pytest.mark.parametrize('order, wins', ORDERS, ids=['-'.join(o) for o, _ in ORDERS])
def test_the_files_count_in_the_order_python_uses(ros, start, tmp_path, order, wins):
    for space in ('', '/python'):
        blocks = {'name': (f'{space}/pose_check', 'leads: false'),
                  'wildcard': ('/**', 'leads: true'),
                  'another': ('/**', 'rate_hz: 5.0')}
        files = []
        for which in order:
            path = tmp_path / f'{space[1:]}{which}.yaml'
            key, line = blocks[which]
            path.write_text(f'{key}:\n  ros__parameters:\n    {line}\n')
            files += ['--params-file', str(path)]
        command = [sys.executable, '-c', PYTHON_NODE] if space else [
            program('aav_pose_check', 'pose_check')]
        start(*command, '--ros-args', *files)
    rust = get(ros, '/pose_check', 'leads')
    python = get(ros, '/python/pose_check', 'leads')
    assert rust == python == {'leads': wins == 'wildcard'}


def test_a_wildcard_name_reaches_the_node(ros, start, tmp_path):
    path = tmp_path / 'joy_alive.yaml'
    path.write_text('/**/joy_alive:\n  ros__parameters:\n    silent_after: 0.7\n')
    start(program('aav_joy_alive', 'joy_alive'), '--ros-args',
          '-r', '__ns:=/drivers/joy', '--params-file', str(path))
    assert get(ros, '/drivers/joy/joy_alive', 'silent_after') == {'silent_after': 0.7}


# Nodes that read these once and drop the handle (tools/tests/test_rclrs_handles.py).
READ_ONCE = [
    ('aav_pose_check', 'pose_check', {'disagree_m': 3.5, 'min_pairs': 7, 'rate_hz': 5.0}),
    ('aav_run_info', 'run_info', {'profile': 'bench', 'lidar': True, 'period': 1.5}),
]


@pytest.mark.parametrize('package, name, values', READ_ONCE, ids=[r[1] for r in READ_ONCE])
def test_a_parameter_read_once_stays_visible(ros, start, package, name, values):
    flags = [w for k, v in values.items()
             for w in ('-p', f'{k}:={str(v).lower() if isinstance(v, bool) else v}')]
    start(program(package, name), '--ros-args', *flags)
    assert get(ros, f'/{name}', *values) == values
    listed = call(ros, ListParameters, f'/{name}/list_parameters',
                  ListParameters.Request()).result.names
    assert set(values) <= set(listed)

    # It was read once, so a new value must be refused, never taken and ignored.
    first = next(k for k, v in values.items() if isinstance(v, float))
    answer = call(ros, SetParameters, f'/{name}/set_parameters', SetParameters.Request(
        parameters=[Parameter(name=first, value=ParameterValue(type=3, double_value=9.0))]))
    assert not answer.results[0].successful
    assert get(ros, f'/{name}', first) == {first: values[first]}
