"""
A simulated source can't drive the real car's backend (docs/plan.md S-4).

The real nodes, on a private ROS domain on this computer: sensor_mux (source real),
output_mux (target car) and spine_bridge (source real: the real car's CAN backend). Each
is a Rust program of its own: aav_io_mux's muxes and aav_spine's bridge. Ego's commands go in on
/ego/actuator_cmd; what reaches the car is spine_bridge's DRIVE_CMD frames on /can/tx.

  all REAL                      -> DRIVE_CMD frames flow
  Gazebo announces SIM as well  -> no DRIVE_CMD frame at all, the output mux says STOP,
                                   and /spine/arm is refused with its reason (Ben, 24 Oct);
                                   Gazebo gone and the stop cleared: OPEN, and it arms
  a simulator's own ego         -> spine_bridge doesn't even listen to /ego/actuator_cmd
  role sensors (only the wheel  -> the mux still opens, and not one frame on /can/tx (no
  nodes on CAN: can-plan.md)       publisher there at all); it announces only the wheels
  STANDS on the car             -> target car: no frame. target stands (the digital twin,
                                   step 6), its interlock beating: frames flow; the
                                   interlock false: no frame, STOP
"""

import os
import signal
import subprocess
import time

import pytest

try:
    from aav_interfaces.msg import DataSource, SensorSource
    from aav_io_mux.domains import free_domain
    from ackermann_msgs.msg import AckermannDriveStamped
    from ament_index_python.packages import get_package_prefix
    from can_msgs.msg import Frame
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Bool, String
    from std_srvs.srv import SetBool, Trigger
    HAVE_ROS = True
except ImportError:
    HAVE_ROS = False

pytestmark = pytest.mark.skipif(not HAVE_ROS, reason='needs ROS 2 and the built workspace')

LATCHED = None if not HAVE_ROS else QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
ARGS = ['--ros-args', '-p', 'sensor_mux:startup:=0.0', '-p', 'sensor_mux:source:=real',
        '-p', 'output_mux:target:=car', '-p', 'output_mux:settle:=0.5']
# firmware/can/aav.dbc: DRIVE_CMD's id, and the byte whose bit 0 is Armed.
DRIVE_CMD_ID, ARMED_BYTE = 0x100, 6
# How long the Rust programs may take to start and be seen.
START = 20.0
# Our own nodes. Any other on the domain is another run's (cross-talk): its frames on
# /can/tx, or its announcements, would make this test's counts meaningless. The domain is
# probed empty first (domains.free_domain); this catches a run that arrives later.
OURS = {'sensor_mux', 'output_mux', 'spine_bridge', 'guard_test', 'sim_adapter',
        'stands_twin', 'interlock'}
IMU = '/sensors/imu/data_raw'
# target:=stands: STANDS on the IMU only, the interlock from the node 'interlock'.
STANDS_ARGS = ['-p', 'output_mux:target:=stands', '-p', f'output_mux:stands_topics:={IMU}',
               '-p', 'output_mux:stands_publisher:=interlock',
               '-p', f'sensor_mux:stands_topics:={IMU}']


def program(package, executable, args, domain):
    """Start a built Rust node in its own process group, on this run's domain."""
    path = os.path.join(get_package_prefix(package), 'lib', package, executable)
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    return subprocess.Popen([path, *args], env=env, stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL, start_new_session=True)


def stop(process):
    """Stop a program by its process group: Ctrl-C, then a kill if it stays."""
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


class Run:
    """The muxes (Rust programs), a spine_bridge and a test node, spun together."""

    def __init__(self, gazebo=False, role='spine', gazebo_after=0.0, target='car'):
        domain = int(os.environ.get('AAV_TEST_DOMAIN') or free_domain())
        rclpy.init(domain_id=domain)
        self.executor = SingleThreadedExecutor()
        args = ARGS + (STANDS_ARGS if target == 'stands' else [])
        self.muxes = [program('aav_io_mux', 'sensor_mux', args, domain),
                      program('aav_io_mux', 'output_mux', args, domain)]
        self.interlock = None     # (publisher, value): the stands interlock, when it beats
        self.beat_at = 0.0
        self.nodes = []
        self.process = program(
            'aav_spine', 'spine_bridge',
            ['--ros-args', '-p', 'source:=real', '-p', f'role:={role}'], domain)
        self.test = rclpy.create_node('guard_test')
        self.nodes.append(self.test)
        self.drive_frames = 0
        self.last_drive_frame = None
        self.gazebo_at = None
        self.armed_frames = 0
        self.can_frames = 0
        self.announced = {}
        self.state = ''
        self.states = []          # every state line, in order
        self.foreign = set()      # nodes seen that aren't this run's
        self.looked = 0.0
        self.arm_client = self.test.create_client(SetBool, '/spine/arm')
        self.clear_client = self.test.create_client(Trigger, '/safety/output_mux/clear')
        self.ego = self.test.create_publisher(AckermannDriveStamped, '/ego/actuator_cmd', 10)
        self.test.create_subscription(Frame, '/can/tx', self.on_frame, 100)
        self.test.create_subscription(String, '/safety/output_mux/state', self.on_state, 10)
        self.test.create_subscription(DataSource, '/system/source', self.on_source, LATCHED)
        for n in self.nodes:
            self.executor.add_node(n)
        if gazebo and not gazebo_after:
            self.start_gazebo()
        self.wait_for_bridge()
        self.wait_for_muxes()
        if gazebo and gazebo_after:
            self.drive(gazebo_after)
            self.start_gazebo()

    def start_gazebo(self):
        """Announce SIM, as sim_adapter does: under its name, so it counts as alive."""
        self.gazebo_at = time.monotonic()
        self.gazebo = rclpy.create_node('sim_adapter')
        self.nodes.append(self.gazebo)
        self.executor.add_node(self.gazebo)
        pub = self.gazebo.create_publisher(DataSource, '/system/source', LATCHED)
        pub.publish(DataSource(announcer='sim_adapter', sensors=[SensorSource(
            name='camera_front_left', topic='/sensors/camera/front_left/image_raw',
            source=SensorSource.SIM)]))

    def announce_stands(self):
        """Announce STANDS on the IMU, as the stands model will (step 7)."""
        node = rclpy.create_node('stands_twin')
        self.nodes.append(node)
        self.executor.add_node(node)
        pub = node.create_publisher(DataSource, '/system/source', LATCHED)
        pub.publish(DataSource(announcer='stands_twin', sensors=[SensorSource(
            name='imu', topic=IMU, source=SensorSource.STANDS)]))
        self.stands_announcer = (node, pub)

    def start_interlock(self, value=True):
        """Start the stands interlock: /safety/stands from the node 'interlock', 10 Hz."""
        if self.interlock is None:
            node = rclpy.create_node('interlock')
            self.nodes.append(node)
            self.executor.add_node(node)
            self.interlock = [node.create_publisher(Bool, '/safety/stands', 10), value]
        self.interlock[1] = value

    def look_for_others(self):
        """Note any node that isn't this run's, or one of ours twice (another run's)."""
        names = [n for n, _ in self.test.get_node_names_and_namespaces()]
        self.foreign |= {n for n in names if n not in OURS or names.count(n) > 1}

    def bridge_topics(self):
        try:
            return {name for name, _ in
                    self.test.get_subscriber_names_and_types_by_node('spine_bridge', '/')}
        except Exception:   # not discovered yet
            return set()

    def wait_for_bridge(self):
        """Spin until the bridge is up and listening to the output mux."""
        end = time.monotonic() + START
        while time.monotonic() < end and '/control/car/actuator_cmd' not in self.bridge_topics():
            assert self.process.poll() is None, 'spine_bridge stopped'
            self.executor.spin_once(timeout_sec=0.1)

    def wait_for_muxes(self):
        """Spin until the output mux has said its state once: both muxes are programs."""
        end = time.monotonic() + START
        while time.monotonic() < end and not self.state:
            assert all(m.poll() is None for m in self.muxes), 'a mux stopped'
            self.executor.spin_once(timeout_sec=0.1)
        assert self.state, 'the output mux never said its state'

    def bridge_publishers(self):
        try:
            return {name for name, _ in
                    self.test.get_publisher_names_and_types_by_node('spine_bridge', '/')}
        except Exception:   # not discovered yet
            return set()

    def on_source(self, msg):
        self.announced[msg.announcer] = {s.name for s in msg.sensors}

    def on_frame(self, f):
        self.can_frames += 1
        if f.id == DRIVE_CMD_ID:
            self.drive_frames += 1
            self.last_drive_frame = time.monotonic()
            self.armed_frames += bool(f.data[ARMED_BYTE] & 1)

    def on_state(self, msg):
        self.state = msg.data
        if not self.states or self.states[-1] != msg.data:
            self.states.append(msg.data)

    def drive(self, seconds):
        """Send ego's command at 50 Hz for this long, spinning everything."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            cmd = AckermannDriveStamped()
            cmd.drive.speed = 0.5
            self.ego.publish(cmd)
            if self.interlock and time.monotonic() - self.beat_at >= 0.1:
                self.beat_at = time.monotonic()
                self.interlock[0].publish(Bool(data=self.interlock[1]))
            self.executor.spin_once(timeout_sec=0.02)
            if time.monotonic() - self.looked > 0.5:
                self.looked = time.monotonic()
                self.look_for_others()

    def call(self, client, request):
        """Call a service, driving meanwhile; return (success, message)."""
        end = time.monotonic() + START
        while not client.service_is_ready():
            assert time.monotonic() < end, f'no {client.srv_name}'
            self.drive(0.1)
        future = client.call_async(request)
        while not future.done():
            assert time.monotonic() < end, f'no answer from {client.srv_name}'
            self.drive(0.02)
        return future.result().success, future.result().message

    def arm(self):
        return self.call(self.arm_client, SetBool.Request(data=True))

    def clear(self):
        return self.call(self.clear_client, Trigger.Request())

    def close(self):
        for process in [self.process, *self.muxes]:
            stop(process)
        for n in self.nodes:
            n.destroy_node()
        self.executor.shutdown()
        rclpy.shutdown()


@pytest.fixture
def run(request):
    r = Run(**request.param)
    yield r
    try:
        r.look_for_others()
        assert not r.foreign, f'another run shares this ROS domain: {sorted(r.foreign)}'
    finally:
        r.close()


@pytest.mark.parametrize('run', [{}], indirect=True)
def test_all_real_reaches_the_cars_backend(run):
    run.drive(4.0)
    assert run.state == 'OPEN - car: every source REAL'
    assert run.drive_frames > 20 and run.armed_frames == 0


@pytest.mark.parametrize('run', [{'gazebo': True}], indirect=True)
def test_a_simulated_source_cant_drive_the_real_backend(run):
    run.drive(4.0)
    assert run.state.startswith('STOP - target car needs REAL'), run.state
    assert 'camera_front_left is SIM (sim_adapter)' in run.state
    assert run.drive_frames == 0, (run.drive_frames, run.states, sorted(run.foreign))
    # Ben, 24 Oct: the bridge refuses to arm while the gate is shut, and says why.
    success, message = run.arm()
    assert not success, message
    assert message.startswith('the safety gate is shut: STOP - target car needs REAL'), message
    assert run.armed_frames == 0
    # Gazebo goes, a person clears the stop, the gate opens: now it arms.
    run.nodes.remove(run.gazebo)
    run.executor.remove_node(run.gazebo)
    run.gazebo.destroy_node()
    end = time.monotonic() + START
    while not run.clear()[0]:
        assert time.monotonic() < end, run.state
        run.drive(0.5)
    while not run.state.startswith('OPEN'):
        assert time.monotonic() < end, run.state
        run.drive(0.1)
    run.drive(0.5)
    assert run.arm() == (True, 'armed')
    run.drive(0.5)
    assert run.armed_frames > 5


@pytest.mark.parametrize('run', [{'gazebo': True, 'gazebo_after': 3.0}], indirect=True)
def test_a_simulator_starting_late_stops_the_real_backend_at_once(run):
    # The start-up race, from the other side (24 Oct): Gazebo starts once the car's gate
    # is OPEN and its commands flow, as a person starting it on the car's network would.
    assert 'OPEN - car: every source REAL' in run.states, run.states
    before = run.drive_frames
    assert before > 20, run.states
    run.drive(3.0)
    assert run.state.startswith('STOP - target car needs REAL'), run.states
    # Its announcement stops the frames within a moment: the mux at once, then the
    # bridge's 0.1 s timeout.
    assert run.last_drive_frame - run.gazebo_at < 1.0, (
        run.drive_frames - before, run.states, sorted(run.foreign))


@pytest.mark.parametrize('run', [{}], indirect=True)
def test_an_announcer_seen_before_its_announcement_holds_the_gate(run):
    # Across processes the graph can show a node on /system/source up to 30 ms before
    # its announcement arrives (24 Oct). Until it does, the gate waits: it may say SIM.
    run.drive(3.0)
    assert run.state == 'OPEN - car: every source REAL', run.states
    node = rclpy.create_node('sim_adapter')
    run.nodes.append(node)
    run.executor.add_node(node)
    pub = node.create_publisher(DataSource, '/system/source', LATCHED)   # nothing said yet
    run.drive(1.5)
    assert run.state.startswith('WAIT - car: '), run.states
    assert 'sim_adapter publishes /system/source, its announcement not heard yet' in (
        run.state), run.states
    held = run.drive_frames
    run.drive(1.0)
    assert run.drive_frames == held, 'frames while the announcement was missing'
    pub.publish(DataSource(announcer='sim_adapter', sensors=[SensorSource(
        name='imu', topic='/sensors/imu/data_raw', source=SensorSource.SIM)]))
    run.drive(1.0)
    assert run.state.startswith('STOP - target car needs REAL - imu is SIM'), run.states


@pytest.mark.parametrize('run', [{}], indirect=True)
def test_the_real_backend_never_hears_ego_directly(run):
    run.drive(1.0)
    topics = run.bridge_topics()
    assert '/ego/actuator_cmd' not in topics
    assert '/control/car/actuator_cmd' in topics


@pytest.mark.parametrize('run', [{'role': 'sensors'}], indirect=True)
def test_the_can_sensors_path_never_drives(run):
    # Today's wiring: legacy_uart_bridge drives through the Motor Pi, and the Orin's CAN
    # bus has only sensors on it, so its spine_bridge only listens, and no actuator.
    run.drive(4.0)
    assert run.state == 'OPEN - car: every source REAL'
    assert run.can_frames == 0
    assert '/can/tx' not in run.bridge_publishers()
    assert '/vehicle/odom' in run.bridge_publishers()
    assert run.announced.get('spine_bridge') == {'odometry', 'wheels'}


@pytest.mark.parametrize('run', [{}], indirect=True)
def test_stands_data_cant_drive_the_real_car_on_target_car(run):
    # STANDS is never REAL: target car (the default) stops on it, whatever beats.
    run.drive(3.0)
    assert run.state == 'OPEN - car: every source REAL', run.states
    run.start_interlock(True)
    run.announce_stands()
    run.drive(2.0)
    assert run.state.startswith('STOP - target car needs REAL - imu is STANDS'), run.states
    held = run.drive_frames
    run.drive(1.0)
    assert run.drive_frames == held


@pytest.mark.parametrize('run', [{'target': 'stands'}], indirect=True)
def test_the_car_on_its_stands_drives_only_while_its_interlock_beats(run):
    # target:=stands (the digital twin, step 6): WAIT before the interlock is heard.
    run.announce_stands()
    run.drive(3.0)
    assert run.state.startswith('WAIT - stands: waiting for the stands interlock'), run.states
    assert run.drive_frames == 0
    # It beats: OPEN, ego's commands reach the real car's backend on its stands.
    run.start_interlock(True)
    end = time.monotonic() + START
    while not run.state.startswith('OPEN'):
        assert time.monotonic() < end, run.states
        run.drive(0.1)
    assert run.state == 'OPEN - stands: every source REAL or STANDS', run.states
    before = run.drive_frames
    run.drive(1.0)
    assert run.drive_frames > before + 20
    # The bridge arms on target stands too: its commands are the car's.
    assert run.arm() == (True, 'armed')
    # The interlock says false: STOP, latched, and the frames stop.
    run.start_interlock(False)
    run.drive(1.0)
    assert run.state.startswith('STOP - target stands'), run.states
    assert 'the stands interlock says false' in run.state
    held = run.drive_frames
    run.drive(1.0)
    assert run.drive_frames == held, 'frames after the interlock said false'
