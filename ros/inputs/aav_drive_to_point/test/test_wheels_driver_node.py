"""
The point driver's process with by:=wheels: a turn driven by the count alone, and its stops.

The test is the car: it moves as the commands say and publishes the count
(/localization/odom/local). Nothing else runs: no GPS, no map. Needs the workspace built and
sourced: `colcon test` runs it, on a ROS domain of its own.
"""

import math
import os
import signal
import subprocess
import time

import pytest

try:
    from aav_interfaces.action import DriveToPoint
    from aav_interfaces.msg import DataSource, SensorSource
    from ament_index_python.packages import get_package_prefix
    from ament_index_python.resources import has_resource
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.qos import DurabilityPolicy, QoSProfile
except ImportError:
    rclpy = None

pytestmark = pytest.mark.skipif(
    rclpy is None or not has_resource('packages', 'aav_drive_to_point'),
    reason='needs the workspace built and sourced: colcon test')

DT = 0.02


class Car:
    """A car that obeys at once, and counts its wheels from a start that isn't 0."""

    def __init__(self):
        domain = os.environ.get('AAV_TEST_DOMAIN') or str(180 + os.getpid() % 10)
        os.environ.update(ROS_DOMAIN_ID=domain, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
        exe = os.path.join(get_package_prefix('aav_drive_to_point'), 'lib',
                           'aav_drive_to_point', 'point_driver')
        self.driver = subprocess.Popen(
            [exe, '--ros-args', '-r', '__node:=wheels_driver', '-p', 'by:=wheels'],
            start_new_session=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        rclpy.init()
        self.node = rclpy.create_node('wheels_driver_test')
        self.count = self.node.create_publisher(Odometry, '/localization/odom/local', 10)
        self.mux = self.node.create_publisher(TwistStamped, '/control/cmd_vel', 10)
        self.slot = self.node.create_publisher(TwistStamped, '/drivers/scripted/cmd_vel', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.source = self.node.create_publisher(DataSource, '/system/source', latched)
        self.node.create_subscription(TwistStamped, '/drivers/scripted/cmd_vel', self.hears, 50)
        self.client = ActionClient(self.node, DriveToPoint, '/drive_by_wheels')
        self.reset()

    def reset(self):
        self.x, self.y, self.yaw = 40.0, -7.0, 2.0
        self.v = self.w = self.fastest = 0.0
        self.heard, self.counting = 0.0, True

    def hears(self, msg):
        self.v, self.w = msg.twist.linear.x, msg.twist.angular.z
        self.fastest = max(self.fastest, self.v)
        self.heard = time.monotonic()
        self.mux.publish(msg)           # twist_mux passes it

    def is_a(self, kind):
        self.source.publish(DataSource(
            announcer='test', sensors=[SensorSource(name='wheels', source=kind)]))

    def step(self):
        rclpy.spin_once(self.node, timeout_sec=DT / 4)
        now = time.monotonic()
        if now - self.heard > 0.5:
            self.v = self.w = 0.0       # ego stops on silence
        if now < getattr(self, 'next', 0.0):
            return
        self.next = now + DT
        self.x += self.v * DT * math.cos(self.yaw)
        self.y += self.v * DT * math.sin(self.yaw)
        self.yaw += self.w * DT
        if self.counting:
            m = Odometry()
            m.header.frame_id = 'odom'
            m.pose.pose.position.x, m.pose.pose.position.y = self.x, self.y
            m.pose.pose.orientation.z = math.sin(self.yaw / 2)
            m.pose.pose.orientation.w = math.cos(self.yaw / 2)
            m.twist.twist.linear.x = self.v
            self.count.publish(m)

    def run(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.step()

    def wait(self, future, seconds, each=None):
        end = time.monotonic() + seconds
        while not future.done() and time.monotonic() < end:
            self.step()
            if each is not None:
                each()
        assert future.done(), 'no answer'
        return future.result()

    def drive(self, ahead, left, seconds=60.0, each=None, **fields):
        """Send a goal; return its result, and where the car went from its start."""
        x, y, yaw = self.x, self.y, self.yaw
        goal = DriveToPoint.Goal(x=float(ahead), y=float(left), **fields)
        handle = self.wait(self.client.send_goal_async(goal), 10.0)
        assert handle.accepted
        result = self.wait(handle.get_result_async(), seconds, each).result
        dx, dy = self.x - x, self.y - y
        return result, (math.cos(yaw) * dx + math.sin(yaw) * dy,
                        -math.sin(yaw) * dx + math.cos(yaw) * dy)

    def close(self):
        self.node.destroy_node()
        rclpy.shutdown()
        os.killpg(self.driver.pid, signal.SIGINT)
        try:
            self.driver.wait(10)
        except subprocess.TimeoutExpired:
            os.killpg(self.driver.pid, signal.SIGKILL)
            self.driver.wait()


@pytest.fixture(scope='module')
def the_car():
    car = Car()
    car.is_a(SensorSource.SIM)
    assert car.client.wait_for_server(timeout_sec=15)
    yield car
    car.close()


@pytest.fixture
def car(the_car):
    the_car.reset()
    the_car.is_a(SensorSource.SIM)
    # A new place for the count, and any last driver's word forgotten.
    the_car.run(1.0)
    return the_car


def test_ahead_and_left_by_the_count_alone(car):
    result, (ahead, left) = car.drive(6, 3, cruise_speed=1.0)
    assert result.success, result.message
    assert math.hypot(ahead - 6, left - 3) < 0.5, (ahead, left)
    assert 0.9 < car.fastest <= 1.0


def test_behind_and_too_far_never_move_it(car):
    for ahead, left, why in ((-5, 0, 'ahead'), (60, 0, 'at most 50 m')):
        result, _ = car.drive(ahead, left)
        assert not result.success and why in result.message, result.message
    assert car.fastest == 0.0


def test_a_count_that_starts_again_stops_it(car):
    began = time.monotonic()

    def restarts():
        if time.monotonic() - began > 2.0 and car.x != 0.0 and not jumped:
            jumped.append(True)
            car.x = car.y = car.yaw = 0.0

    jumped = []
    result, _ = car.drive(20, 0, each=restarts)
    assert not result.success and 'jumped' in result.message, result.message


def test_a_silent_count_stops_it(car):
    began = time.monotonic()
    result, _ = car.drive(
        20, 0, each=lambda: setattr(car, 'counting', time.monotonic() - began < 2.0))
    assert not result.success and 'stale' in result.message, result.message


def test_it_gives_way_to_the_scripted_driver_in_its_slot(car):
    began = time.monotonic()
    theirs = TwistStamped()
    theirs.twist.linear.x = 0.123

    def scripted():
        if time.monotonic() - began > 2.0:
            car.slot.publish(theirs)

    result, _ = car.drive(20, 0, each=scripted)
    assert not result.success and 'someone else' in result.message, result.message
    # And it doesn't start while they drive.
    car.slot.publish(theirs)
    result, _ = car.drive(20, 0, each=lambda: car.slot.publish(theirs))
    assert not result.success and 'someone else' in result.message, result.message


def test_the_real_car_asks_a_person_and_goes_slowly(car):
    car.is_a(SensorSource.REAL)
    car.run(0.5)
    result, _ = car.drive(4, 0, cruise_speed=2.0)
    assert not result.success and 'confirm' in result.message, result.message
    result, (ahead, _) = car.drive(4, 0, cruise_speed=2.0, confirmed=True)
    assert result.success, result.message
    assert abs(ahead - 4) < 0.5 and 0.45 < car.fastest <= 0.5
