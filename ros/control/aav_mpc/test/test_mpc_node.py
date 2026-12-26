"""
The mpc node itself (the audit's A52): a path drives it, silent odometry stops it.

It starts the built node with the car's own parameters, on its own ROS domain. Standing on
a straight path it asks for a forward speed. The odometry then goes silent: within
odom_timeout and a little it asks for 0 or nothing more, and the goal ends. Needs the
workspace built and sourced: `colcon test` runs it.
"""

import os
import signal
import subprocess
import tempfile
import time

import pytest

try:
    from aav_description import vehicle
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped
    from nav2_msgs.action import FollowPath
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.action import ActionClient
    from tf2_msgs.msg import TFMessage
    import yaml
except ImportError:
    rclpy = None

pytestmark = pytest.mark.skipif(rclpy is None, reason='needs ROS sourced: colcon test')


def parameters(folder):
    """Write the node's parameters as navigation.launch.py works them out; return the files."""
    # From the source: aav_navigation depends on this package, so it can't be asked for here.
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, *['..'] * 3, 'plan', 'aav_navigation', 'config',
                           'nav2.yaml')) as f:
        nav2 = yaml.safe_load(f)
    path = os.path.join(folder, 'car.yaml')
    with open(path, 'w') as f:
        yaml.safe_dump({'mpc': {'ros__parameters': vehicle.mpc_params(
            nav2, vehicle.load())}}, f)
    return [os.path.join(get_package_share_directory('aav_mpc'), 'config', 'mpc.yaml'), path]


def test_a_path_drives_it_and_silent_odometry_stops_it():
    domain = os.environ.get('AAV_TEST_DOMAIN') or str(180 + os.getpid() % 40)
    os.environ.update(ROS_DOMAIN_ID=domain, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    binary = os.path.join(get_package_prefix('aav_mpc'), 'lib', 'aav_mpc', 'mpc')
    folder = tempfile.TemporaryDirectory(prefix='mpc-test-')
    files = [w for p in parameters(folder.name) for w in ('--params-file', p)]
    node = subprocess.Popen([binary, '--ros-args', *files], start_new_session=True,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    rclpy.init()
    try:
        me = rclpy.create_node('mpc_test')
        asked = []
        me.create_subscription(TwistStamped, '/cmd_vel_nav', lambda m: asked.append(
            (time.monotonic(), m.twist.linear.x)), 10)
        odom = me.create_publisher(Odometry, '/localization/odom/local', 10)
        tf = me.create_publisher(TFMessage, '/tf', 10)
        client = ActionClient(me, FollowPath, '/follow_path')

        def run(seconds, talking=True):
            end = time.monotonic() + seconds
            while time.monotonic() < end and node.poll() is None:
                now = me.get_clock().now().to_msg()
                t = TransformStamped()
                t.header.stamp, t.header.frame_id, t.child_frame_id = now, 'map', 'odom'
                t.transform.rotation.w = 1.0
                tf.publish(TFMessage(transforms=[t]))
                if talking:
                    m = Odometry()
                    m.header.stamp, m.header.frame_id = now, 'odom'
                    m.child_frame_id = 'base_link'
                    m.pose.pose.orientation.w = 1.0
                    odom.publish(m)
                for _ in range(3):
                    rclpy.spin_once(me, timeout_sec=0.01)

        end = time.monotonic() + 20.0
        while time.monotonic() < end and not client.server_is_ready():
            run(0.3)
            assert node.poll() is None, node.stdout.read().decode()
        run(1.0)
        goal = FollowPath.Goal()
        goal.path.header.frame_id = 'map'
        for i in range(81):
            p = PoseStamped()
            p.header.frame_id = 'map'
            p.pose.position.x = 0.25 * i
            p.pose.orientation.w = 1.0
            goal.path.poses.append(p)
        sent = client.send_goal_async(goal)
        run(2.0)
        assert sent.done() and sent.result().accepted
        assert asked and max(v for _, v in asked) > 0.05, asked[-5:]
        over = sent.result().get_result_async()
        silent = time.monotonic()
        run(3.0, talking=False)
        late = [v for t, v in asked if t > silent + 1.5]
        assert all(abs(v) < 1e-6 for v in late), late[:5]
        assert abs(asked[-1][1]) < 1e-6, 'the last thing it asked for was not 0'
        assert over.done(), 'the goal still runs with no odometry'
        me.destroy_node()
    finally:
        rclpy.try_shutdown()
        folder.cleanup()
        if node.poll() is None:
            os.killpg(node.pid, signal.SIGINT)
            try:
                node.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(node.pid, signal.SIGKILL)
