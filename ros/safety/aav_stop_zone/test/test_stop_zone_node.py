"""
The stop_zone node itself (the audit's A52): the command goes on, points in the box make it 0.

It starts the built node on its own ROS domain, on this computer only, with one made-up
source. A clear cloud: the command goes on as it came. Points in the box ahead: zero. The
cloud silent: zero within source_timeout and a little, "invalid source". Needs the
workspace built and sourced: `colcon test` runs it.
"""

import json
import os
import signal
import subprocess
import time

import pytest

try:
    from ament_index_python.packages import get_package_prefix
    from geometry_msgs.msg import TwistStamped
    from nav2_msgs.msg import CollisionMonitorState
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
    from std_msgs.msg import Header
except ImportError:
    rclpy = None

pytestmark = pytest.mark.skipif(rclpy is None, reason='needs ROS sourced: colcon test')

SOURCE_TIMEOUT = 0.5
SETTINGS = {
    'min_points': 4, 'source_timeout': SOURCE_TIMEOUT, 'stop_pub_timeout': 5.0,
    'bands': [{'name': 'forward', 'speed': [0.0, 1.5], 'turn': [-1.0, 1.0],
               'points': [[2.7, 0.7], [2.7, -0.7], [0.0, -0.7], [0.0, 0.7]]}],
    'sources': [{'name': 'cubes', 'topic': '/test/cubes', 'kind': 'pointcloud',
                 'min_range': 0.0, 'mount': [0.0, 0.0, 0.0, 0.0],
                 'min_height': 0.1, 'max_height': 2.0}]}
FAR = [(8.0, 0.0, 0.5)] * 6
NEAR = [(2.2, 0.1 * i, 0.5) for i in range(6)]


def test_points_in_the_box_and_a_silent_source_both_stop_it():
    domain = os.environ.get('AAV_TEST_DOMAIN') or str(180 + os.getpid() % 40)
    os.environ.update(ROS_DOMAIN_ID=domain, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    binary = os.path.join(get_package_prefix('aav_stop_zone'), 'lib', 'aav_stop_zone',
                          'stop_zone')
    names = {'cmd_in': '/test/in', 'cmd_out': '/test/out', 'state': '/test/state',
             'status': '/test/status', 'box': '/test/box', 'settings': json.dumps(SETTINGS)}
    node = subprocess.Popen(
        [binary, '--ros-args', *(w for k, v in names.items() for w in ('-p', f"{k}:='{v}'"))],
        start_new_session=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    rclpy.init()
    try:
        me = rclpy.create_node('stop_zone_test')
        out, states = [], []
        me.create_subscription(TwistStamped, '/test/out', lambda m: out.append(
            (time.monotonic(), m.twist.linear.x)), 10)
        me.create_subscription(CollisionMonitorState, '/test/state', states.append, 10)
        command = me.create_publisher(TwistStamped, '/test/in', 10)
        cubes = me.create_publisher(PointCloud2, '/test/cubes', qos_profile_sensor_data)

        def drive(seconds, points):
            """Send 0.8 m/s at 20 Hz, and the cloud (None: silent); return what came out."""
            start = time.monotonic()
            while time.monotonic() - start < seconds and node.poll() is None:
                stamp = me.get_clock().now().to_msg()
                if points is not None:
                    cubes.publish(create_cloud_xyz32(
                        Header(stamp=stamp, frame_id='base_link'), points))
                msg = TwistStamped()
                msg.header.stamp = stamp
                msg.twist.linear.x = 0.8
                command.publish(msg)
                rclpy.spin_once(me, timeout_sec=0.05)
                rclpy.spin_once(me, timeout_sec=0.0)
            return [(t - start, v) for t, v in out if t >= start]

        end = time.monotonic() + 20.0
        while time.monotonic() < end and not any(v == 0.8 for _, v in out):
            drive(0.5, FAR)
            assert node.poll() is None, node.stdout.read().decode()
        assert all(v == 0.8 for t, v in drive(1.0, FAR) if t > 0.3)

        blocked = drive(1.0, NEAR)
        assert blocked and all(v == 0.0 for t, v in blocked if t > 0.3), blocked
        assert states[-1].action_type == CollisionMonitorState.STOP
        assert states[-1].polygon_name != 'invalid source'

        drive(1.5, FAR)             # clear again: it goes on
        assert out[-1][1] == 0.8
        silent = drive(2.0, None)   # the sensor dies
        assert all(v == 0.0 for t, v in silent if t > SOURCE_TIMEOUT + 0.4), silent
        assert states[-1].action_type == CollisionMonitorState.STOP
        assert states[-1].polygon_name == 'invalid source'
        me.destroy_node()
    finally:
        rclpy.try_shutdown()
        if node.poll() is None:
            os.killpg(node.pid, signal.SIGINT)
            try:
                node.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(node.pid, signal.SIGKILL)
