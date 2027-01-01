"""
What one car sees, another is warned of; and what it was told, it passes on once.

Van and car each run world_link and world_hints on a private domain of their own, and share a
world domain, LOCALHOST. The van's list has a person; the car's has none: it is warned. Then
it sees them itself, and the warning goes. A pretend third vehicle, on the world domain only,
hears the car pass the van's person on, and tells of one it was told of itself. Last, the
car's lidar sees past a place the third warns of: that warning fades, and stays. Needs the
workspace built and sourced: `colcon test`.
"""

import contextlib
import math
import os
import signal
import subprocess
import time

import pytest

try:
    from aav_interfaces.msg import Hint, Hints, PeerInfo, Thing, Things, Warnings
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Header
except ImportError:
    rclpy = None

pytestmark = pytest.mark.skipif(rclpy is None, reason='needs ROS sourced: colcon test')

WHO = ['-p', 'sim_time:=false', '-p', 'world_range:=LOCALHOST', '-p', 'map_id:=lot@00000000',
       '-p', 'datum_lat:=45.38', '-p', 'datum_lon:=-75.69']
PERSON = 1
LIDAR = ['-p', 'lidar_topic:=/sensors/lidar/points', '-p', 'lidar_xyz:=[0.0, 0.0, 1.5]']


@pytest.fixture(scope='module')
def domains():
    """Hold the van's domain, the car's and the world's, as test_world_link.py does."""
    base = os.environ.get('AAV_TEST_DOMAIN')
    if base is None:
        base = 176 + os.getpid() % 25
        yield base, base + 1, base + 2
        return
    import domain_coordinator
    with contextlib.ExitStack() as held:
        more = [held.enter_context(domain_coordinator.domain_id()) for _ in range(2)]
        yield (int(base), *more)


def start(program, name, private, world, *more):
    env = dict(os.environ, ROS_DOMAIN_ID=str(private), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    env.pop('ROS_STATIC_PEERS', None)
    return subprocess.Popen(
        ['ros2', 'run', 'aav_peer', program, '--ros-args', '-p', f'peer:=test/{name}',
         '-p', f'world_domain:={world}', *WHO, *more],
        env=env, start_new_session=True)


def stop(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(15)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


class Node:
    """A stand-in on one domain."""

    def __init__(self, name, domain):
        self.context = Context()
        rclpy.init(context=self.context, domain_id=domain)
        self.node = rclpy.create_node(name, context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)

    def now(self):
        return self.node.get_clock().now().to_msg()

    def spin(self):
        for _ in range(5):
            self.executor.spin_once(timeout_sec=0.0)

    def close(self):
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)


class Car(Node):
    """
    A car's own domain: its places and its list in, its warnings out.

    It stands at (x, 0) on the map, facing along it; its odom starts there: (0, 0).
    """

    def __init__(self, domain, x):
        super().__init__('car_stand_in', domain)
        self.x, self.sees, self.warned = x, [], None
        self.doubt = 0.1        # m: how unsure it is of its own place
        self.beams = None       # m: how far its lidar's beams go before they hit the road
        self.lidar = self.node.create_publisher(PointCloud2, '/sensors/lidar/points', 10)
        self.places = [(self.node.create_publisher(Odometry, f'/localization/odom/{n}', 10), at)
                       for n, at in (('global', x), ('local', 0.0))]
        self.things = self.node.create_publisher(Things, '/world/things', 10)
        self.node.create_subscription(Warnings, '/world/warnings', self.hear, 10)

    def hear(self, m):
        self.warned = m.warnings

    def tick(self):
        for publisher, at in self.places:
            m = Odometry()
            m.header.stamp = self.now()
            m.pose.pose.position.x = at
            m.pose.pose.orientation.w = 1.0
            m.pose.covariance[0] = m.pose.covariance[7] = self.doubt ** 2
            publisher.publish(m)
        m = Things()
        m.header.stamp, m.header.frame_id = self.now(), 'odom'
        for number, x in enumerate(self.sees, 1):
            m.things.append(Thing(id=number, kind='person', x=x - self.x, length=0.5, width=0.5,
                                  height=1.8, position_sigma=0.2, confidence=0.9,
                                  last_seen=self.now()))
        self.things.publish(m)
        if self.beams is not None:
            around = [math.radians(a / 4) for a in range(-120, 121)]
            self.lidar.publish(point_cloud2.create_cloud_xyz32(
                Header(stamp=self.now(), frame_id='lidar_link'),
                [(self.beams * math.cos(a), self.beams * math.sin(a), -1.5) for a in around]))
        self.spin()


class Third(Node):
    """A pretend vehicle on the world domain: its note, its own hints, and all it hears."""

    def __init__(self, domain):
        super().__init__('third_stand_in', domain)
        best = QoSProfile(depth=64, reliability=ReliabilityPolicy.BEST_EFFORT)
        kept = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.note = self.node.create_publisher(PeerInfo, '/world/peers', kept)
        self.hints = self.node.create_publisher(Hints, '/world/hints', best)
        self.heard, self.tells = [], []
        self.node.create_subscription(Hints, '/world/hints', self.heard.append, best)

    def tick(self):
        self.note.publish(PeerInfo(stamp=self.now(), peer='test/third', boot=1, contract=1,
                                   map_id='lot@00000000', datum_lat=45.38, datum_lon=-75.69))
        m = Hints(stamp=self.now(), peer='test/third')
        for observer, hops, x in self.tells:
            h = Hint(observer=observer, number=1, kind=PERSON, seen_at=self.now(), hops=hops,
                     position_sigma=0.2, confidence=0.9)
            h.pose.position.x, h.pose.orientation.w = x, 1.0
            h.size.x, h.size.y, h.size.z = 0.5, 0.5, 1.8
            m.hints.append(h)
        self.hints.publish(m)
        self.spin()

    def passed_on_by(self, peer):
        """Return (observer, hops) of each hint in `peer`'s newest message."""
        said = [m for m in self.heard if m.peer == peer]
        return sorted((h.observer, h.hops) for h in said[-1].hints) if said else None


def run_until(nodes, seconds, done):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        for node in nodes:
            node.tick()
        if done():
            return True
        time.sleep(0.05)
    return False


def places(car):
    return None if car.warned is None else sorted(round(w.pose.position.x) for w in car.warned)


def test_a_warning_fades_where_the_car_sees_past_it_and_never_goes(domains):
    _, car_d, world = domains
    programs = [start('world_link', 'car', car_d, world),
                start('world_hints', 'car', car_d, world, *LIDAR)]
    every = []

    def told(good):
        return bool(car.warned) and len(car.warned) == 1 and good(car.warned[0])

    try:        # from here on, whatever fails, the programs are stopped
        every += [Car(car_d, -20.0), Third(world)]
        car, third = every
        third.tells = [('test/third', 0, -8.0)]      # 12 m ahead
        assert run_until(every, 25.0, lambda: told(lambda w: w.trust > 0.5)), car.warned
        car.beams = 9.0         # they stop short of it: it can't tell
        assert not run_until(every, 4.0, lambda: told(lambda w: w.empty > 0.0)), car.warned
        strong = car.warned[0].trust
        car.beams = 20.0        # they go through it, to the road behind
        assert run_until(every, 8.0, lambda: told(lambda w: w.empty > 0.99)), car.warned
        assert 0.1 * strong < car.warned[0].trust < 0.4 * strong
        assert run_until(every, 3.0, lambda: not told(lambda w: w.empty > 0.5)) is False, \
            'it stays, and stays faint'
        car.doubt = 5.0         # a plain GPS: they may stand where it didn't look
        assert run_until(every, 5.0, lambda: told(lambda w: w.empty < 0.01)), car.warned
        car.doubt = 0.1
        assert run_until(every, 8.0, lambda: told(lambda w: w.empty > 0.99)), car.warned
        car.beams = 9.0         # hidden again: somebody may have walked there
        assert run_until(every, 5.0, lambda: told(lambda w: w.empty < 0.01)), car.warned
    finally:
        for p in programs:
            stop(p)
        for node in every:
            node.close()


def test_what_one_sees_another_is_warned_of(domains):
    van_d, car_d, world = domains
    programs = [start(p, n, d, world) for n, d in (('van', van_d), ('car', car_d))
                for p in ('world_link', 'world_hints')]
    every = []
    try:        # from here on, whatever fails, the programs are stopped
        every += [Car(van_d, 0.0), Car(car_d, -20.0), Third(world)]
        van, car, third = every
        van.sees = [10.0]
        assert run_until(every, 25.0, lambda: places(car) == [10]), places(car)
        w = car.warned[0]
        assert (w.observers, w.degree, w.kind) == (['test/van'], 2, PERSON)
        assert math.isclose(w.pose.position.x, 10.0, abs_tol=0.1)
        assert 0.4 < w.trust < 0.9, w.trust
        assert places(van) == [], 'the van sees them itself: no warning'

        # The car passes it on, once, still signed by the van.
        assert run_until(every, 5.0, lambda: third.passed_on_by('test/car') == [('test/van', 1)])

        # Told by the third of one it was told of: fainter, and passed on no further.
        third.tells = [('test/far', 1, 40.0)]
        assert run_until(every, 5.0, lambda: places(car) == [10, 40]), places(car)
        far = max(car.warned, key=lambda w: w.pose.position.x)
        assert (far.observers, far.degree) == (['test/far'], 3)
        assert far.trust < min(w.trust for w in car.warned if w is not far)
        assert third.passed_on_by('test/car') == [('test/van', 1)]

        # Passed on twice already: never shown.
        third.tells = [('test/further', 2, 60.0)]
        assert not run_until(every, 1.5, lambda: 60 in places(car))

        # The car sees the person itself: its own eyes win.
        car.sees = [10.2]
        assert run_until(every, 8.0, lambda: 10 not in places(car)), places(car)

        # Out of the car's sight, and the van gone: the warning fades, then goes.
        car.sees = []
        assert run_until(every, 5.0, lambda: 10 in places(car)), places(car)
        stop(programs[1])
        begun = time.monotonic()
        assert run_until([car, third], 8.0, lambda: places(car) == []), places(car)
        assert 3.0 < time.monotonic() - begun < 6.5
    finally:
        for p in programs:
            stop(p)
        for node in every:
            node.close()
