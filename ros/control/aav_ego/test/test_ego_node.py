"""
The Rust ego process itself: a command in, ego's and look_ahead's topics out.

It starts the built binary on its own ROS domain, on this computer only, with both nodes'
parameters in one file (as ego.launch.py writes it), drives it with
/control/cmd_vel, and checks what the Python nodes would send: the Ackermann command
speeding up toward the request and steering by the bicycle model, then braking at
max_deceleration when the command stops; a 21-pose trace and a stop point in base_link;
look_ahead's status with the Python node's keys. Then a clean exit on Ctrl-C.
Needs the workspace built and sourced: `colcon test` runs it.
"""

import math
import os
import signal
import subprocess
import tempfile
import time

import pytest

try:
    from ament_index_python.resources import has_resource
    from ackermann_msgs.msg import AckermannDriveStamped
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    from diagnostic_msgs.msg import DiagnosticStatus
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from nav_msgs.msg import Path
    import rclpy
    import yaml
except ImportError:
    rclpy = None

# Pixi's Jazzy alone (bare tools/test.sh) has no aav_ego: it needs the workspace sourced.
pytestmark = pytest.mark.skipif(
    rclpy is None or not has_resource('packages', 'aav_ego'),
    reason='needs the workspace sourced: colcon test')

KEYS = ['gap_m', 'plan', 'stop_m', 'goal_m', 'obstacle_m', 'room_m', 'front_m', 'rear_m',
        'half_width_m', 'road_mps', 'road_m', 'road_why']
WHEELBASE = 1.561


def env():
    ros_domain = os.environ.get('AAV_TEST_DOMAIN') or str(180 + os.getpid() % 30)
    e = dict(os.environ, ROS_DOMAIN_ID=ros_domain,
             ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    os.environ.update({k: e[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE')})
    return e


def binary():
    return os.path.join(get_package_prefix('aav_ego'), 'lib', 'aav_ego', 'ego')


def params(look):
    vehicle = os.path.join(get_package_share_directory('aav_description'), 'config',
                           'vehicle.yaml')
    ego = {'vehicle_yaml': vehicle, 'wheelbase': WHEELBASE, 'max_jerk': 2.0,
           'lag_lead': 'off', 'pedal_drivers': ['joy']}
    with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as f:
        yaml.safe_dump({'/ego': {'ros__parameters': ego},
                        '/look_ahead': {'ros__parameters': look}}, f)
    return f.name


def stop(node):
    if node.poll() is None:
        os.killpg(node.pid, signal.SIGINT)
        try:
            node.wait(10)
        except subprocess.TimeoutExpired:
            os.killpg(node.pid, signal.SIGKILL)
            node.wait()


def test_a_command_drives_and_both_nodes_answer():
    node = subprocess.Popen(
        [binary(), '--ros-args', '--params-file',
         params({'body': [2.0, -0.5, 0.6]})],
        env=env(), start_new_session=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    rclpy.init()
    try:
        me = rclpy.create_node('ego_node_test')
        got = {'cmd': [], 'trace': [], 'stop': [], 'ahead': []}
        me.create_subscription(AckermannDriveStamped, '/ego/actuator_cmd',
                               got['cmd'].append, 10)
        me.create_subscription(Path, '/ego/trace', got['trace'].append, 10)
        me.create_subscription(PoseStamped, '/ego/stop_point', got['stop'].append, 10)
        me.create_subscription(DiagnosticStatus, '/ego/ahead', got['ahead'].append, 10)
        out = me.create_publisher(TwistStamped, '/control/cmd_vel', 10)

        def spin(seconds, send=None):
            end = time.monotonic() + seconds
            while time.monotonic() < end and node.poll() is None:
                if send is not None:
                    msg = TwistStamped()
                    msg.header.stamp = me.get_clock().now().to_msg()
                    msg.twist.linear.x, msg.twist.angular.z = send
                    out.publish(msg)
                rclpy.spin_once(me, timeout_sec=0.05)

        # Wait for the process, then 2.5 s of (0.5 m/s, 0.1 rad/s).
        end = time.monotonic() + 30.0
        while not got['cmd'] and time.monotonic() < end and node.poll() is None:
            rclpy.spin_once(me, timeout_sec=0.1)
        assert got['cmd'], 'nothing back: ' + (
            node.stdout.read().decode() if node.poll() is not None else 'no actuator_cmd')
        got['cmd'].clear()
        spin(2.5, send=(0.5, 0.1))
        driving = got['cmd'][-1]
        assert driving.header.frame_id == 'base_link'
        assert driving.drive.speed == pytest.approx(0.5, abs=0.01)
        assert driving.drive.steering_angle == pytest.approx(
            math.atan(WHEELBASE * 0.1 / 0.5), abs=0.01)
        speeds = [m.drive.speed for m in got['cmd']]
        assert all(b >= a - 1e-6 for a, b in zip(speeds, speeds[1:])), 'speeds up only'

        trace = got['trace'][-1]
        assert trace.header.frame_id == 'base_link' and len(trace.poses) == 21
        assert trace.poses[-1].pose.position.x > 0.5 and trace.poses[-1].pose.position.y > 0.0
        stop_point = got['stop'][-1]
        assert stop_point.header.frame_id == 'base_link'
        assert 0.0 < stop_point.pose.position.x < 1.0

        ahead = got['ahead'][-1]
        values = {kv.key: kv.value for kv in ahead.values}
        assert [kv.key for kv in ahead.values] == KEYS
        assert (ahead.name, ahead.hardware_id) == ('look_ahead', 'aav_ego')
        assert ahead.level == DiagnosticStatus.OK
        assert values['plan'] == 'none' and values['gap_m'] == 'nan'
        assert (values['front_m'], values['rear_m'], values['half_width_m']) == (
            '2.00', '-0.50', '0.60')
        assert ahead.message.startswith('NO PLAN - stops in ')

        # Not a number, from a driver gone wrong: as silence, never full speed or full lock.
        got['cmd'].clear()
        spin(1.0, send=(math.nan, 0.1))
        assert max(m.drive.speed for m in got['cmd']) <= driving.drive.speed + 1e-6
        assert got['cmd'][-1].drive.speed == 0.0
        got['cmd'].clear()
        spin(0.5, send=(0.5, math.nan))
        assert got['cmd'][-1].drive.speed == 0.0

        # Silence: stop at max_deceleration (2 m/s^2), the wheels held.
        got['cmd'].clear()
        spin(1.0)
        assert got['cmd'][-1].drive.speed == 0.0
        assert got['cmd'][-1].drive.steering_angle == pytest.approx(
            driving.drive.steering_angle, abs=1e-6)
        me.destroy_node()
    finally:
        rclpy.try_shutdown()
        stop(node)
    assert node.returncode == 0, 'the process did not stop cleanly on Ctrl-C'


def test_a_missing_body_stops_look_ahead():
    no_body = params({'rate_hz': 10.0})
    done = subprocess.run([binary(), '--ros-args', '--params-file', no_body], env=env(),
                          capture_output=True, timeout=30, start_new_session=True)
    assert done.returncode != 0
    assert b'body' in done.stdout + done.stderr


def test_ego_only_needs_no_body():
    no_body = params({'rate_hz': 10.0})
    node = subprocess.Popen([binary(), '--ego-only', '--ros-args', '--params-file', no_body],
                            env=env(), start_new_session=True, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT)
    try:
        time.sleep(3.0)
        assert node.poll() is None, node.stdout.read().decode()
    finally:
        stop(node)
    assert node.returncode == 0


def test_a_lifted_steering_rate_goes_back_once_the_tests_slot_is_quiet():
    # The audit's 9 gate 6 (24 Dec): an actuator test killed hard can't leave the rate lifted.
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import GetParameters, SetParameters

    node = subprocess.Popen([binary(), '--ego-only', '--ros-args', '--params-file',
                             params({'rate_hz': 10.0})],
                            env=env(), start_new_session=True)
    rclpy.init()
    try:
        me = rclpy.create_node('lease_check')
        tests = me.create_publisher(TwistStamped, '/drivers/tests/cmd_vel', 10)
        setter = me.create_client(SetParameters, '/ego/set_parameters')
        getter = me.create_client(GetParameters, '/ego/get_parameters')
        assert setter.wait_for_service(timeout_sec=15) and getter.wait_for_service(timeout_sec=5)

        def call(client, request):
            future = client.call_async(request)
            rclpy.spin_until_future_complete(me, future, timeout_sec=5)
            assert future.result() is not None
            return future.result()

        def rate():
            got = call(getter, GetParameters.Request(names=['max_steering_rate']))
            return got.values[0].double_value

        start = rate()
        lifted = Parameter(name='max_steering_rate', value=ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE, double_value=start * 3))
        assert call(setter, SetParameters.Request(parameters=[lifted])).results[0].successful
        # While the tests slot is heard, the lift holds.
        end = time.monotonic() + 7.0
        while time.monotonic() < end:
            tests.publish(TwistStamped())
            rclpy.spin_once(me, timeout_sec=0.02)
        assert rate() == pytest.approx(start * 3)
        # Quiet: back to ego's own within the lease (5 s) and a tick.
        end = time.monotonic() + 8.0
        while time.monotonic() < end and rate() != pytest.approx(start):
            time.sleep(0.2)
        assert rate() == pytest.approx(start)
        me.destroy_node()
    finally:
        rclpy.shutdown()
        stop(node)
