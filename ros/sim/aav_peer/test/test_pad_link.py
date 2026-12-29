"""
A controller on the world domain reaches a virtual car only once that car picked it.

A pretend pad says its sticks on a world domain of its own; pad_link runs on a car's private
one. Nothing comes through before a pick; then the sticks do; after "nobody", nothing again.
On the real car's domain pad_link refuses to start. Needs the workspace built and sourced.
"""

import os
import signal
import subprocess
import time

import pytest

try:
    from diagnostic_msgs.msg import DiagnosticStatus
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile
    from sensor_msgs.msg import Joy
    from std_msgs.msg import String
except ImportError:
    rclpy = None

pytestmark = pytest.mark.skipif(rclpy is None, reason='needs ROS sourced: colcon test')


@pytest.fixture
def domains():
    """Return the car's domain and the world's, none another run's (see test_world_link)."""
    base = os.environ.get('AAV_TEST_DOMAIN')
    if base is None:
        yield 176 + os.getpid() % 12, 188 + os.getpid() % 12
        return
    import domain_coordinator
    with domain_coordinator.domain_id() as other:
        yield int(base), other


def start(domain, world):
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain),
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    env.pop('ROS_STATIC_PEERS', None)
    return subprocess.Popen(
        ['ros2', 'run', 'aav_peer', 'pad_link', '--ros-args', '-p', f'world_domain:={world}',
         '-p', 'world_range:=LOCALHOST'],
        env=env, start_new_session=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)


def stop(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(15)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


class Side:
    """A node on one domain, spun by hand."""

    def __init__(self, name, domain):
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
        self.context = Context()
        rclpy.init(context=self.context, domain_id=domain)
        self.node = rclpy.create_node(name, context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)


def test_a_pad_drives_only_the_car_that_picked_it(domains):
    car_domain, world_domain = domains
    link = start(car_domain, world_domain)
    pad, car = Side('pretend_pad', world_domain), Side('pretend_car', car_domain)
    try:
        sticks = pad.node.create_publisher(Joy, '/world/controllers/lab_mac/joy', 10)
        got, says = [], {}
        # Kept: a subscription nobody holds is dropped.
        held = [
            car.node.create_subscription(Joy, '/drivers/joy/joy',
                                         lambda m: got.append(m.axes[1]), 10),
            car.node.create_subscription(
                DiagnosticStatus, '/drivers/joy/pads',
                lambda m: says.update(picked=m.message, there=[v.key for v in m.values]), 10)]
        pick = car.node.create_publisher(String, '/drivers/joy/pick', QoSProfile(depth=1))

        def run(seconds, until=lambda: False):
            end = time.monotonic() + seconds
            while time.monotonic() < end and not until():
                sticks.publish(Joy(axes=[0.0, 0.5], buttons=[1]))
                for side in (pad, car):
                    side.executor.spin_once(timeout_sec=0.02)
            return until()

        assert run(20.0, lambda: says.get('there') == ['lab_mac']), says
        run(1.0)
        assert got == [] and says['picked'] == ''    # there, and nobody picked it
        pick.publish(String(data='lab_mac'))
        assert run(10.0, lambda: len(got) > 3), says
        assert set(got) == {0.5}
        assert run(3.0, lambda: says['picked'] == 'lab_mac')
        pick.publish(String(data='somebody_else'))   # not there: the pick stays
        got.clear()
        assert run(3.0, lambda: len(got) > 3)
        pick.publish(String(data=''))
        assert run(5.0, lambda: says['picked'] == '')
        got.clear()
        run(1.0)
        assert got == []
        assert held
    finally:
        pad.close()
        car.close()
        stop(link)


def test_never_on_the_real_cars_domain():
    link = start(42, 199)
    try:
        said = link.communicate(timeout=20)[0].decode()
    finally:
        stop(link)
    assert link.returncode != 0 and "the real car's" in said
