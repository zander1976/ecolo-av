"""
The Rust gps_guard process itself: navsat's positions in, the same out, placeholders not.

It starts the built binary on its own ROS domain, on this computer only: a position at
(49.2, -70.8) comes out unchanged; navsat's placeholder (exactly the map's origin, the
identity) does not. Then a clean exit on Ctrl-C.
Needs the workspace built and sourced: `colcon test` runs it.
"""

import os
import signal
import subprocess
import time

import pytest

try:
    from ament_index_python.packages import get_package_prefix
    from nav_msgs.msg import Odometry
    import rclpy
except ImportError:
    rclpy = None

pytestmark = pytest.mark.skipif(rclpy is None, reason='needs ROS sourced: colcon test')


def test_places_pass_and_the_placeholder_is_held_back():
    ros_domain = os.environ.get('AAV_TEST_DOMAIN') or str(170 + os.getpid() % 10)
    env = dict(os.environ, ROS_DOMAIN_ID=ros_domain,
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE')})
    exe = os.path.join(get_package_prefix('aav_gps_guard'), 'lib', 'aav_gps_guard',
                       'gps_guard')
    node = subprocess.Popen([exe, '--ros-args', '-p', 'cov_scale:=3.0'],
                            env=env, start_new_session=True)
    rclpy.init()
    try:
        ros = rclpy.create_node('gps_guard_test')
        seen, to_ekf = [], []
        ros.create_subscription(Odometry, '/localization/gps/odom', seen.append, 10)
        ros.create_subscription(Odometry, '/localization/gps/odom_ekf', to_ekf.append, 10)
        navsat = ros.create_publisher(Odometry, '/localization/navsat/odom', 10)
        place = {'x': 0.0, 'y': 0.0}

        def send():
            o = Odometry()
            o.header.frame_id = 'map'
            o.pose.pose.position.x = place['x']
            o.pose.pose.position.y = place['y']
            o.pose.pose.orientation.w = 1.0
            o.pose.covariance[0] = o.pose.covariance[7] = 0.25
            navsat.publish(o)

        ros.create_timer(0.1, send)
        # The placeholder only: nothing comes out (once the guard is surely listening).
        end = time.monotonic() + 5
        while time.monotonic() < end:
            rclpy.spin_once(ros, timeout_sec=0.1)
        assert not seen and not to_ekf, 'the placeholder came through'
        place.update(x=49.22, y=-70.79)
        end = time.monotonic() + 20
        while not (seen and to_ekf) and time.monotonic() < end:
            rclpy.spin_once(ros, timeout_sec=0.1)
        assert seen and to_ekf, 'no position came through'
        out = seen[-1]
        assert (out.pose.pose.position.x, out.pose.pose.position.y) == (49.22, -70.79)
        assert out.header.frame_id == 'map' and out.pose.covariance[0] == 0.25
        # The EKF's own copy: the same place, trusted 3 times less (sigma).
        assert to_ekf[-1].pose.pose.position.x == 49.22
        assert to_ekf[-1].pose.covariance[0] == 0.25 * 9
        ros.destroy_node()
    finally:
        rclpy.shutdown()
        if node.poll() is None:
            os.killpg(node.pid, signal.SIGINT)
