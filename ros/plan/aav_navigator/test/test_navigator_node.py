"""
The navigator node itself, held by the stop zone: it waits, then backs up where it may.

A made-up planner, follower and local costmap (the audit's A52, and its A36 and A37). The
follower can't get on while the stop zone says STOP. The navigator must first stand
(held_wait), then ask the follower for a line straight back, no longer than the costmap
shows clear behind the car; with something right behind, for no line back at all. Needs the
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
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from nav2_msgs.action import (ComputePathThroughPoses, ComputePathToPose, FollowPath,
                                  NavigateToPose)
    from nav2_msgs.msg import CollisionMonitorState, Costmap
    from nav2_msgs.srv import ClearEntireCostmap, IsPathValid
    from nav_msgs.msg import Path
    import rclpy
    from rclpy.action import ActionClient, ActionServer
    from rclpy.executors import MultiThreadedExecutor
    from tf2_msgs.msg import TFMessage
except ImportError:
    rclpy = None

pytestmark = pytest.mark.skipif(rclpy is None, reason='needs ROS sourced: colcon test')

REAR, WANTED = 0.4, 4.0
SETTINGS = {'retries': 6, 'wait': 0.2, 'held_wait': 1.5,
            'backup': {'distance': WANTED, 'speed': 0.25, 'rear': REAR, 'half_width': 0.6}}


class World:
    """The planner, the follower, the costmaps, /tf and the stop zone, all made up."""

    def __init__(self, behind):
        """behind: m from base_link back to the thing behind the car."""
        self.node = rclpy.create_node('navigator_test')
        self.followed = []          # (when, the path's poses)
        self.behind = behind
        n = self.node
        ActionServer(n, ComputePathToPose, '/test/plan', self.plan)
        ActionServer(n, ComputePathThroughPoses, '/test/plan_through', self.plan)
        ActionServer(n, FollowPath, '/test/follow', self.follow)
        for which in ('local', 'global'):
            n.create_service(ClearEntireCostmap, f'/test/clear_{which}', lambda _, r: r)
        n.create_service(IsPathValid, '/is_path_valid', self.valid)
        self.tf = n.create_publisher(TFMessage, '/tf', 10)
        self.zone = n.create_publisher(CollisionMonitorState, '/safety/stop_zone/state', 10)
        self.costs = n.create_publisher(Costmap, '/drivers/nav/costmap/local_raw', 1)
        n.create_timer(0.1, self.tell)
        self.client = ActionClient(n, NavigateToPose, '/navigate_to_pose')

    def valid(self, _, answer):
        answer.is_valid = True
        return answer

    def tell(self):
        now = self.node.get_clock().now().to_msg()
        frames = []
        for parent, child in (('map', 'odom'), ('odom', 'base_link')):
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = now, parent, child
            t.transform.rotation.w = 1.0
            frames.append(t)
        self.tf.publish(TFMessage(transforms=frames))
        self.zone.publish(CollisionMonitorState(action_type=CollisionMonitorState.STOP,
                                                polygon_name='StopZone'))
        m = Costmap()
        m.header.stamp, m.header.frame_id = now, 'odom'
        m.metadata.resolution = 0.1
        m.metadata.size_x = m.metadata.size_y = 200
        m.metadata.origin.position.x = m.metadata.origin.position.y = -10.0
        cells = bytearray(200 * 200)
        column = int((10.0 - self.behind) / 0.1)
        for row in range(90, 111):
            cells[row * 200 + column] = 254
        m.data = list(cells)
        self.costs.publish(m)

    def plan(self, goal):
        goal.succeed()
        result = ComputePathToPose.Result()
        path = Path()
        path.header.frame_id = 'map'
        for i in range(41):
            p = PoseStamped()
            p.header.frame_id = 'map'
            p.pose.position.x = 0.5 * i
            p.pose.orientation.w = 1.0
            path.poses.append(p)
        result.path = path
        return result

    def follow(self, goal):
        xs = [p.pose.position.x for p in goal.request.path.poses]
        self.followed.append((time.monotonic(), xs))
        if xs[-1] < 0.0:            # the back up: driven
            goal.succeed()
            return FollowPath.Result()
        time.sleep(0.3)             # forward: held, no progress
        goal.abort()
        result = FollowPath.Result()
        result.error_code = FollowPath.Result.FAILED_TO_MAKE_PROGRESS
        return result


def drive(behind, seconds):
    """Return (the forward tries, the lines back) the follower was asked for, held."""
    domain = os.environ.get('AAV_TEST_DOMAIN') or str(180 + os.getpid() % 40)
    os.environ.update(ROS_DOMAIN_ID=domain, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    binary = os.path.join(get_package_prefix('aav_navigator'), 'lib', 'aav_navigator',
                          'navigator')
    given = {'settings': json.dumps(SETTINGS), 'planner_action': '/test/plan',
             'planner_through_action': '/test/plan_through', 'follow_action': '/test/follow',
             'clear_local': '/test/clear_local', 'clear_global': '/test/clear_global',
             'backup_action': '', 'navsat_file': ''}
    node = subprocess.Popen(
        [binary, '--ros-args', *(w for k, v in given.items() for w in ('-p', f"{k}:='{v}'"))],
        start_new_session=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    rclpy.init()
    try:
        world = World(behind)
        executor = MultiThreadedExecutor(4)
        executor.add_node(world.node)
        end = time.monotonic() + 20.0
        while time.monotonic() < end and not (world.client.server_is_ready()
                                              and world.costs.get_subscription_count()):
            executor.spin_once(timeout_sec=0.1)
            assert node.poll() is None, node.stdout.read().decode()
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.05)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x = 20.0
        goal.pose.pose.orientation.w = 1.0
        world.client.send_goal_async(goal)
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.05)
        assert node.poll() is None, node.stdout.read().decode()
        executor.shutdown()
        return ([f for f in world.followed if f[1][-1] > 0.0],
                [f for f in world.followed if f[1][-1] < 0.0])
    finally:
        rclpy.try_shutdown()
        if node.poll() is None:
            os.killpg(node.pid, signal.SIGINT)
            try:
                node.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(node.pid, signal.SIGKILL)


def test_held_it_waits_then_backs_up_only_as_far_as_it_is_clear():
    forward, back = drive(behind=2.8, seconds=8.0)
    assert forward and back, (forward, back)
    first, line = back[0]
    # It stood for held_wait first, and tried forward again before going back.
    assert first - forward[0][0] > 1.5 and len([f for f in forward if f[0] < first]) >= 2
    # 2.4 m from the bumper to the thing, 0.4 m kept.
    assert 1.7 <= -line[-1] <= 2.1, line[-1]


def test_with_something_right_behind_it_never_backs_up():
    forward, back = drive(behind=0.9, seconds=8.0)
    assert len(forward) >= 2 and not back, (forward, back)
