"""
A camera and a lidar on the world domain feed the virtual car that names their computer.

Pretend drivers say a picture and a scan on a world domain of its own, for two computers;
sensor_link on a car's private one brings only the named computer's, byte for byte, and goes
quiet with it. On the real car's domain it refuses to start. Needs the workspace built.
"""

import os
import signal
import subprocess
import time

import pytest

try:
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from sensor_msgs.msg import CompressedImage, PointCloud2
except ImportError:
    rclpy = None

pytestmark = pytest.mark.skipif(rclpy is None, reason='needs ROS sourced: colcon test')

CAMERA = '/vehicle/sim/real/camera/front_left/image_raw/compressed'
LIDAR = '/vehicle/sim/real/lidar/points'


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


def start(domain, world, *extra):
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain),
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    env.pop('ROS_STATIC_PEERS', None)
    return subprocess.Popen(
        ['ros2', 'run', 'aav_peer', 'sensor_link', '--ros-args', '-p', f'world_domain:={world}',
         '-p', 'world_range:=LOCALHOST', *extra],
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


def test_only_the_named_computers_sensors_come_through(domains):
    car_domain, world_domain = domains
    link = start(car_domain, world_domain, '-p', 'camera_from:=lab_mac',
                 '-p', 'lidar_from:=lab_mac')
    there, car = Side('pretend_drivers', world_domain), Side('pretend_car', car_domain)
    try:
        said = {}
        for computer in ('lab_mac', 'somebody_else'):
            at = f'/world/sensors/{computer}'
            said[computer] = (
                there.node.create_publisher(CompressedImage,
                                            f'{at}/camera/image_raw/compressed', 1),
                there.node.create_publisher(PointCloud2, f'{at}/lidar/points', 1))
        pictures, scans = [], []
        # Kept: a subscription nobody holds is dropped.
        held = [car.node.create_subscription(CompressedImage, CAMERA,
                                             lambda m: pictures.append(bytes(m.data)), 10),
                car.node.create_subscription(PointCloud2, LIDAR,
                                             lambda m: scans.append(m.width), 10)]

        def run(seconds, talk=True, until=lambda: False):
            end = time.monotonic() + seconds
            while time.monotonic() < end and not until():
                for n, (camera, lidar) in enumerate(said.values() if talk else ()):
                    # As big as a real JPEG: many packets.
                    camera.publish(CompressedImage(format='jpeg', data=bytes([n]) * 80_000))
                    lidar.publish(PointCloud2(width=n + 1, height=1))
                for side in (there, car):
                    side.executor.spin_once(timeout_sec=0.03)
            return until()

        assert run(20.0, until=lambda: len(pictures) > 5 and len(scans) > 5)
        assert set(pictures) == {bytes([0]) * 80_000} and set(scans) == {1}
        run(1.0, talk=False)
        pictures.clear()
        scans.clear()
        run(1.0, talk=False)            # the sensors go quiet: so does the link
        assert (pictures, scans) == ([], [])
        assert held
    finally:
        there.close()
        car.close()
        stop(link)


@pytest.mark.parametrize('domain, extra, why', [
    (42, ('-p', 'lidar_from:=lab_mac'), "the real car's"),
    (199, (), 'name a computer'),
    (199, ('-p', 'camera_from:=a/b'), "no computer's name")])
def test_it_refuses_to_start(domain, extra, why):
    link = start(domain, 200, *extra)
    try:
        said = link.communicate(timeout=20)[0].decode()
    finally:
        stop(link)
    assert link.returncode != 0 and why in said
