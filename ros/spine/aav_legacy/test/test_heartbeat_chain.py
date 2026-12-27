"""
The heartbeat chain on ROS (TODO 50): the output mux makes the counter, the bridge relays it.

The real nodes, on a private ROS domain on this computer: sensor_mux (source real),
output_mux (target car) and legacy_uart_bridge (frame_version 2), whose serial port is a
pseudo-terminal this test reads, byte for byte what the ESP32 would get.

  all REAL, ego at 50 Hz       -> the counter moves in the frames, as the mux sent it
  nobody has armed it          -> every frame a stop, not armed
  ego stops                    -> frames still come at 50 Hz: stops, the counter frozen
  ego back, or an e-stop over  -> still stops, until a person arms it again
  Gazebo announces SIM as well -> the gate shuts: not one heartbeat, the counter never moves

The bridge (aav_legacy's, the only one since the Python went on 17 Dec) and the muxes
(aav_io_mux's) are Rust, each a process: the Rust-to-Rust heartbeat chain.
"""

import fcntl
import os
import random
import time

from conftest import ros_nodes, RustNode
import pytest

try:
    from aav_interfaces.msg import DataSource, Heartbeat, SensorSource
    from aav_legacy.legacy_protocol import FRAME_V2_LEN, SYNC, unpack_frame_v2
    from ackermann_msgs.msg import AckermannDriveStamped
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Bool, String
    from std_srvs.srv import SetBool
    HAVE_ROS = True
except ImportError:
    HAVE_ROS = False

pytestmark = pytest.mark.skipif(not HAVE_ROS, reason='needs ROS 2 and the built workspace')

LATCHED = None if not HAVE_ROS else QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def frames_in(data):
    """Return the version 2 frames in a byte stream, and the bytes after the last one."""
    frames, at = [], 0
    while True:
        at = data.find(bytes([SYNC]), at)
        if at < 0 or len(data) - at < FRAME_V2_LEN:
            return frames, data[at:] if at >= 0 else b''
        try:
            frames.append(unpack_frame_v2(data[at:at + FRAME_V2_LEN]))
            at += FRAME_V2_LEN
        except ValueError:
            at += 1


class Run:
    """The muxes, the bridge on a pseudo-terminal, and a test node, spun together."""

    def __init__(self, gazebo=False):
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
        self.master, slave = os.openpty()
        port = os.ttyname(slave)
        self.slave = slave
        fcntl.fcntl(self.master, fcntl.F_SETFL,
                    fcntl.fcntl(self.master, fcntl.F_GETFL) | os.O_NONBLOCK)
        args = ['--ros-args', '-p', 'sensor_mux:startup:=0.0', '-p', 'sensor_mux:source:=real',
                '-p', 'output_mux:target:=car', '-p', 'output_mux:settle:=0.5',
                '-p', f'legacy_uart_bridge:port:={port}',
                '-p', 'legacy_uart_bridge:frame_version:=2']
        domain = int(os.environ.get('AAV_TEST_DOMAIN') or random.randint(150, 230))
        rclpy.init(args=args, domain_id=domain)
        self.executor = SingleThreadedExecutor()
        self.nodes = [RustNode('aav_io_mux', 'sensor_mux', args, domain),
                      RustNode('aav_io_mux', 'output_mux', args, domain),
                      RustNode('aav_legacy', 'legacy_uart_bridge', args, domain)]
        self.test = rclpy.create_node('heartbeat_test')
        self.nodes.append(self.test)
        self.heartbeats = []
        self.state = ''
        self.buffer = b''
        self.frames = []
        self.ego = self.test.create_publisher(AckermannDriveStamped, '/ego/actuator_cmd', 10)
        self.test.create_subscription(Heartbeat, '/control/car/heartbeat',
                                      lambda m: self.heartbeats.append(m.counter), 100)
        self.test.create_subscription(String, '/safety/output_mux/state', self.on_state, 10)
        self.estop = self.test.create_publisher(Bool, '/safety/estop', 10)
        self.arming = self.test.create_client(SetBool, '/spine/arm')
        if gazebo:
            self.gazebo = rclpy.create_node('sim_adapter')
            self.nodes.append(self.gazebo)
            pub = self.gazebo.create_publisher(DataSource, '/system/source', LATCHED)
            pub.publish(DataSource(announcer='sim_adapter', sensors=[SensorSource(
                name='camera_front_left', topic='/sensors/camera/front_left/image_raw',
                source=SensorSource.SIM)]))
        for n in ros_nodes(self.nodes):
            self.executor.add_node(n)

    def on_state(self, msg):
        self.state = msg.data

    def read_serial(self):
        try:
            while True:
                chunk = os.read(self.master, 4096)
                if not chunk:
                    break
                self.buffer += chunk
        except BlockingIOError:
            pass
        found, self.buffer = frames_in(self.buffer)
        self.frames.extend(found)

    def spin(self, seconds, drive=False):
        """
        Spin everything for this long, ego sending at 50 Hz if `drive`.

        Return the frames the bridge wrote meanwhile.
        """
        start = len(self.frames)
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if drive:
                cmd = AckermannDriveStamped()
                cmd.drive.speed = 0.6
                self.ego.publish(cmd)
            self.executor.spin_once(timeout_sec=0.02)
            self.read_serial()
        return self.frames[start:]

    def arm(self, on=True, seconds=10.0):
        """Stand in for the person at the ARM button; return (success, message)."""
        deadline = time.monotonic() + seconds
        while not self.arming.service_is_ready() and time.monotonic() < deadline:
            self.spin(0.1, drive=True)
        future = self.arming.call_async(SetBool.Request(data=on))
        while not future.done() and time.monotonic() < deadline:
            self.spin(0.05, drive=True)
        answer = future.result()
        return answer.success, answer.message

    def until(self, done, seconds=10.0):
        """Spin, ego driving, until `done()` or this long; return whether it came."""
        deadline = time.monotonic() + seconds
        while not done() and time.monotonic() < deadline:
            self.spin(0.1, drive=True)
        return done()

    def arm_once_heard(self, seconds=10.0):
        """
        Arm as a person does: when it says no, press again, up to this long.

        The gate can be OPEN before the bridge has heard its first command (each finds the
        others in its own time), and it rightly refuses until then.
        """
        deadline = time.monotonic() + seconds
        ok, message = self.arm()
        while not ok and time.monotonic() < deadline:
            self.spin(0.2, drive=True)
            ok, message = self.arm()
        return ok, message

    def close(self):
        for n in self.nodes:
            n.destroy_node()
        self.executor.shutdown()
        rclpy.shutdown()
        os.close(self.master)
        os.close(self.slave)


@pytest.fixture
def run(request):
    r = Run(**getattr(request, 'param', {}))
    yield r
    r.close()


def changes(frames):
    return sum(a.counter != b.counter for a, b in zip(frames, frames[1:]))


def test_the_counter_comes_from_the_mux_and_the_bridge_only_relays_it(run):
    # The gate opens after 0.5 s of all clear. The Rust nodes are processes that must
    # start and find each other first (once 1.5 s wasn't enough under load, 18 Nov), so
    # wait for OPEN, up to 10 s, rather than a fixed time.
    assert run.until(lambda: run.state.startswith('OPEN')), run.state
    # Nobody has armed it: ego drives, the gate is open, and every frame is still a stop.
    waiting = run.spin(0.5, drive=True)
    assert waiting and not any(f.armed for f in waiting)
    ok, message = run.arm_once_heard()
    assert ok, message
    run.spin(0.3, drive=True)
    # What it proves: while the mux passes commands on, the counter in the frames moves
    # (most frames carry a new one), and every counter is one the mux sent. Counted over
    # 100 frames, not over a fixed 2 s: under load a frame or a heartbeat comes late, and
    # 2 s once held 39 changes where it wanted more than 40 (5 Dec). A frozen counter
    # still gives 0 changes, and one the bridge made up still fails the subset check.
    driving, began = [], time.monotonic()
    while len(driving) < 100 and time.monotonic() - began < 10.0:
        driving += run.spin(0.25, drive=True)
    took = time.monotonic() - began
    assert len(driving) >= 100, f'{len(driving)} frames in {took:.1f} s'
    assert len(driving) / took > 15         # ~50 frames a second; it keeps sending
    assert changes(driving) > 0.4 * len(driving), f'{changes(driving)} of {len(driving)}'
    assert all(f.armed and not f.estop for f in driving[5:])

    # Ego stops: the bridge keeps sending, stops now, and the counter stays put.
    run.spin(0.5)
    # Every counter in a frame is one the mux sent: the bridge makes none up. Against all it
    # sent since the start, and after a wait: a frame or a counter may come late (#78).
    assert {f.counter for f in driving} <= set(run.heartbeats)
    quiet = run.spin(1.0)
    # 50 a second on a laptop; GitHub's Mac (a slow VM, one executor for four nodes) wrote
    # 12 and 23 (25 Oct). What matters: it keeps sending, and the counter stays put.
    assert len(quiet) > 10
    assert changes(quiet) == 0
    assert all(not f.armed and f.accel == -1.0 and f.speed == 0.0 for f in quiet)

    # Ego comes back: the car waits for a person (the audit of 23 Dec, row 1.4).
    run.spin(0.5, drive=True)
    back = run.spin(1.0, drive=True)
    assert back and not any(f.armed for f in back)
    # Armed again; then an e-stop pressed and let go leaves it disarmed too.
    ok, message = run.arm_once_heard()
    assert ok, message
    run.spin(0.3, drive=True)
    assert all(f.armed for f in run.spin(0.5, drive=True))
    run.estop.publish(Bool(data=True))
    run.spin(0.3, drive=True)
    ok, message = run.arm()
    assert not ok and 'e-stop' in message
    run.estop.publish(Bool(data=False))
    after = run.spin(1.0, drive=True)[20:]
    assert after and not any(f.armed or f.estop for f in after)


@pytest.mark.parametrize('run', [{'gazebo': True}], indirect=True)
def test_a_shut_gate_sends_no_heartbeat(run):
    frames = run.spin(3.0, drive=True)
    assert run.state.startswith('STOP'), run.state
    assert run.heartbeats == []
    assert len(frames) > 100
    assert {f.counter for f in frames} == {0}   # never heard one, never made one
    assert not any(f.armed for f in frames)
    ok, message = run.arm()
    assert not ok and message.startswith('the safety gate is shut'), message


def test_a_bag_that_plays_the_commands_beside_the_car_disarms_it(run):
    # The audit of 23 Dec, 1.9: ros2 bag play of /control/car/* beside a running car.
    assert run.until(lambda: run.state.startswith('OPEN')), run.state
    ok, message = run.arm_once_heard()
    assert ok, message
    assert any(f.armed for f in run.spin(1.0, drive=True))
    player = rclpy.create_node('rosbag2_player')
    try:
        player.create_publisher(Heartbeat, '/control/car/heartbeat', 10)
        assert run.until(lambda: run.frames and not run.frames[-1].armed), 'still armed'
        assert not any(f.armed for f in run.spin(0.5, drive=True))
        ok, message = run.arm()
        assert not ok and 'rosbag2_player' in message, message
    finally:
        player.destroy_node()
    ok, message = run.arm_once_heard()      # gone: a person may arm it again
    assert ok, message
