import json
import math
import os
import random
import signal
import subprocess
import tempfile
import time

import pytest

try:
    from ament_index_python.packages import (
        get_package_prefix, get_package_share_directory, PackageNotFoundError)
    from diagnostic_msgs.msg import DiagnosticStatus
    from geometry_msgs.msg import TwistStamped
    import rclpy
    from sensor_msgs.msg import Joy, LaserScan
    from std_msgs.msg import Bool
    from std_srvs.srv import SetBool, Trigger
    from rclpy.executors import SingleThreadedExecutor
    HAVE_ROS = True
except ImportError:
    HAVE_ROS = False

pytestmark = pytest.mark.skipif(
    not HAVE_ROS, reason='needs ROS 2 and the built workspace')


def workspace_command(own, package, executable, args=()):
    """
    Return the command that starts a workspace node in the whole workspace's setup.

    This package can't depend on aav_safety (aav_safety already depends on aav_legacy: a
    cycle), so under colcon test neither the index nor the libraries the Rust binary links
    are this test's: it starts through the install folder's setup.bash, colcon's layout.
    """
    install = os.path.dirname(get_package_prefix(own))
    try:
        prefix = get_package_prefix(package)
    except PackageNotFoundError:
        prefix = os.path.join(install, package)
    exe = os.path.join(prefix, 'lib', package, executable)
    setup = os.path.join(install, 'setup.bash')
    if not os.path.exists(setup):
        return [exe, *args]
    quoted = ' '.join("'" + a.replace("'", "'\\''") + "'" for a in args)
    return ['bash', '-c', f'source "{setup}" && exec "{exe}" {quoted}']


def keeper_command(own):
    """Return the command that starts estop_keeper (aav_safety): workspace_command's."""
    return workspace_command(own, 'aav_safety', 'estop_keeper')


# The guard's zone in the test: a 1 m box ahead and behind, one scan source.
GUARD_SETTINGS = {
    'polygon': 'StopZone', 'min_points': 3, 'source_timeout': 1.0,
    'stop_pub_timeout': 2.0,
    'bands': [
        {'name': 'forward', 'points': [[0.0, 0.8], [2.0, 0.8], [2.0, -0.8], [0.0, -0.8]],
         'speed': [0.0, 10.0], 'turn': [-10.0, 10.0]},
        {'name': 'backward', 'points': [[-2.0, 0.8], [0.0, 0.8], [0.0, -0.8], [-2.0, -0.8]],
         'speed': [-10.0, 0.0], 'turn': [-10.0, 10.0]}],
    'sources': [{'name': 'scan', 'topic': '/test/guard/scan', 'kind': 'scan'}],
}


SPEED = {
    'joy': 0.10,
    'rc': 0.20,
    'keyboard': 0.30,
    'tests': 0.40,
    'scripted': 0.50,
    'buttons': 0.60,
    'replay': 0.70,
    'point': 0.80,
    'nav': 0.90,
    'ai': 1.00,
}


class Run:
    """A test ROS node and a real twist_mux process."""

    def __init__(self, guarded=False):
        self.guarded = guarded      # the guard runs: its lock's silence holds the programs
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
        self.domain = int(os.environ.get('AAV_TEST_DOMAIN') or random.randint(150, 230))

        rclpy.init(domain_id=self.domain)

        self.executor = SingleThreadedExecutor()
        self.test = rclpy.create_node('mux_runtime_test')
        self.pubs = {name: self.test.create_publisher(TwistStamped, f'/drivers/{name}/cmd_vel',
                                                      10) for name in SPEED}
        self.out = []
        self.test.create_subscription(TwistStamped, '/control/cmd_vel',
                                      lambda m: self.out.append(m.twist.linear.x), 100)
        # command_mux_state (aav_mux_state): who it says is driving, beside twist_mux.
        self.said = []
        self.test.create_subscription(
            DiagnosticStatus, '/control/command_mux/state',
            lambda m: self.said.append({kv.key: kv.value for kv in m.values}), 100)
        self.stop_sign = self.test.create_publisher(Bool, '/perception/stop_sign', 10)
        self.estop = self.test.create_publisher(Bool, '/safety/estop', 10)
        self.clear = self.test.create_client(Trigger, '/safety/estop/clear')
        self.back = self.test.create_client(Trigger, '/safety/hand/give_back')
        self.talks = self.test.create_client(SetBool, '/safety/hand/set_only_talks')
        self.keeper = None
        self.guard = []
        self.scan = self.test.create_publisher(LaserScan, '/test/guard/scan', 10)
        self.pad = self.test.create_publisher(Joy, '/drivers/joy/joy', 10)
        self.guard_lock = []
        self.test.create_subscription(Bool, '/safety/program_stop_hold/lock',
                                      lambda m: self.guard_lock.append(m.data), 10)
        self.executor.add_node(self.test)
        self.mux = None
        self.state = None

    def start_mux(self):
        """
        Start twist_mux with the car's config; no watchdog or geofence here: their locks off.

        And command_mux_state beside it, given the same files in the same order.
        """
        config = os.path.join(get_package_share_directory(
            'aav_command_mux'), 'config')
        files = [os.path.join(config, f) for f in
                 ('twist_mux.yaml', 'no_sensor_lock.yaml', 'no_geofence_lock.yaml',
                  *(() if self.guarded else ('no_programs_lock.yaml',)))]
        exe = os.path.join(get_package_prefix('twist_mux'),
                           'lib', 'twist_mux', 'twist_mux')
        env = dict(os.environ, ROS_DOMAIN_ID=str(self.domain))
        params = [a for f in files for a in ('--params-file', f)]
        self.mux = subprocess.Popen(
            [exe, '--ros-args', *params, '-r', 'cmd_vel_out:=/control/cmd_vel'],
            env=env, start_new_session=True, stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL)
        state = os.path.join(get_package_prefix('aav_mux_state'),
                             'lib', 'aav_mux_state', 'command_mux_state')
        # Its log goes to a file, for the failure messages.
        self.state_log = tempfile.TemporaryFile(mode='w+')
        self.state = subprocess.Popen(
            [state, '--ros-args', '-p', f'config_files:=[{",".join(files)}]'],
            env=env, start_new_session=True, stdout=self.state_log,
            stderr=subprocess.STDOUT)

    def start_keeper(self):
        """Start estop_keeper (aav_safety): the e-stop's owner, whose silence locks."""
        command = keeper_command('aav_command_mux')
        env = dict(os.environ, ROS_DOMAIN_ID=str(self.domain))
        self.keeper = subprocess.Popen(
            command, env=env, start_new_session=True, stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL)

    def start_guard(self):
        """
        Start the guard (aav_stop_zone guard:=true) and its hold, as navigation.launch.py.

        stop_hold is remapped to the guard's topics, as the launch file does.
        """
        env = dict(os.environ, ROS_DOMAIN_ID=str(self.domain))
        zone = workspace_command('aav_command_mux', 'aav_stop_zone', 'stop_zone', (
            '--ros-args', '-r', '__node:=program_stop_zone',
            '-p', f"settings:='{json.dumps(GUARD_SETTINGS)}'",
            '-p', 'cmd_in:=/control/cmd_vel', '-p', 'cmd_out:=/drivers/guard/cmd_vel',
            '-p', 'guard:=true',
            '-p', 'state:=/safety/program_stop_zone/state',
            '-p', 'status:=/safety/program_stop_zone/status',
            '-p', 'box:=/safety/program_stop_zone/box'))
        hold = workspace_command('aav_command_mux', 'aav_safety', 'stop_hold', (
            '--ros-args', '-r', '__node:=program_stop_hold',
            '-r', '/safety/stop_zone/state:=/safety/program_stop_zone/state',
            '-r', '/safety/stop_hold/lock:=/safety/program_stop_hold/lock',
            '-p', 'zone_timeout:=1.0'))
        for command in (zone, hold):
            self.guard.append(subprocess.Popen(
                command, env=env, start_new_session=True, stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL))

    def hold_pad(self, seconds, held, *drivers):
        """Spin, the pad saying `held` at 20 Hz and the drivers sending; what came out."""
        out = set()
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.pad.publish(Joy(axes=[0.0] * 6, buttons=[int(held)] + [0] * 7))
            out |= self.spin(0.05, *drivers)
        return out

    def crash_guard(self, which):
        """End the guard's zone (0) or its hold (1) as a panic would."""
        os.killpg(self.guard[which].pid, signal.SIGABRT)
        self.guard[which].wait()

    def send_scan(self, ahead):
        """One scan: a wall 1 m ahead (`ahead`), or nothing within 20 m."""
        msg = LaserScan()
        msg.header.stamp = self.test.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.angle_min, msg.angle_max = -0.2, 0.2
        msg.angle_increment = 0.04
        msg.range_min, msg.range_max = 0.1, 30.0
        msg.ranges = [1.0 if ahead else math.inf] * 11
        self.scan.publish(msg)

    def drive_seeing(self, seconds, ahead, *drivers):
        """Spin, scans at 10 Hz and the drivers at 20 Hz; return what came out."""
        out = set()
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.send_scan(ahead)
            out |= self.spin(0.1, *drivers)
        return out

    def stop_keeper(self):
        """Stop estop_keeper, as a crash would."""
        os.killpg(self.keeper.pid, signal.SIGKILL)
        self.keeper.wait()

    def call_clear(self, seconds=5.0):
        """Call /safety/estop/clear as a person would; return its answer."""
        return self.call(self.clear, Trigger.Request(), seconds)

    def call(self, client, request, seconds=5.0):
        """Call a service of the keeper's as a person would; return its answer."""
        assert client.wait_for_service(timeout_sec=seconds), f'no {client.srv_name}'
        future = client.call_async(request)
        end = time.monotonic() + seconds
        while not future.done() and time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.05)
        return future.result()

    def give_back(self):
        """Give the car back to the computer, as a person does; return the answer."""
        return self.call(self.back, Trigger.Request())

    def last_said(self):
        """Return what command_mux_state said last ({} if nothing yet)."""
        return self.said[-1] if self.said else {}

    def until_said(self, driver, *sending, seconds=3.0):
        """Spin, the named drivers sending, until command_mux_state names `driver`."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.spin(0.1, *sending)
            if self.last_said().get('driver') == driver:
                return True
        return False

    def state_says(self):
        """Return the state's last words and its log, for a failure message."""
        self.state_log.seek(0)
        alive = 'running' if self.state.poll() is None else f'exited {self.state.returncode}'
        return f'said {self.last_said()}; command_mux_state {alive}: {self.state_log.read()}'

    def spin(self, seconds, *drivers):
        """Spin this long, the named drivers each sending at 20 Hz; return what came out."""
        start = len(self.out)
        end, next_send = time.monotonic() + seconds, 0.0
        while time.monotonic() < end:
            if time.monotonic() >= next_send:
                next_send = time.monotonic() + 0.05
                for name in drivers:
                    msg = TwistStamped()
                    msg.header.stamp = self.test.get_clock().now().to_msg()
                    msg.twist.linear.x = SPEED[name]
                    self.pubs[name].publish(msg)
            self.executor.spin_once(timeout_sec=0.01)
        return {round(v, 2) for v in self.out[start:]}

    def until_mux_passes(self, driver, seconds=15.0):
        """Wait until twist_mux is up and passes this driver's commands."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if SPEED[driver] in self.spin(0.3, driver):
                return True
        return False

    def close(self):
        for proc in (self.mux, self.state, self.keeper, *self.guard):
            if proc is None or proc.poll() is not None:
                continue
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(5)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
        self.test.destroy_node()
        self.executor.shutdown()
        rclpy.shutdown()


@pytest.fixture
def run(request):
    r = Run(guarded=getattr(request, 'param', False))

    try:
        r.start_mux()
        r.start_keeper()
        assert r.until_mux_passes(
            'joy'), 'twist_mux never passed the joystick'
        r.spin(0.7)
        yield r
    finally:
        r.close()


def test_joystick_overrides_every_source(run):
    for driver, speed in SPEED.items():
        run.spin(0.6)
        # Wait until it comes through (on a loaded machine the first commands take a
        # moment), then check that it alone does.
        assert run.until_mux_passes(driver, 5.0), f'{driver} never reached the mux output'
        output = run.spin(0.3, driver)

        # Nothing but its own commands (that they arrive is the wait's check above).
        assert output <= {speed}, (
            f'{driver} did not reach the mux output; '
            f'expected {speed}, actual {output}'
        )
        # command_mux_state names the same driver twist_mux passed.
        assert run.until_said(driver, driver), f'twist_mux passed {driver}; {run.state_says()}'
    run.spin(0.6)
    # All start at once: the first message to land passes for an instant (a race), so
    # let every one be heard first, then the joystick must win.
    run.spin(0.3, *SPEED)
    output = run.spin(1.0, *SPEED)

    assert output == {SPEED['joy']}


def test_silent_source_times_out(run):
    # The keyboard first, until it comes through; then both: the keyboard must win.
    # (Both starting at once after a silence is a race: the first message to land passes.)
    assert run.until_mux_passes('keyboard', 5.0), 'the keyboard never reached the output'
    output = run.spin(0.5, 'keyboard', 'scripted')

    assert output == {SPEED['keyboard']}

    output = run.spin(1.0, 'scripted')

    assert output == {SPEED['scripted']}


def test_the_state_names_who_twist_mux_passes_and_who_a_lock_holds(run):
    # Navigation alone: twist_mux passes it, and the state says nav.
    assert run.until_mux_passes('nav', 5.0), 'navigation never reached the output'
    assert run.until_said('nav', 'nav'), run.state_says()
    # A stop sign (lock 30) holds navigation (20): nothing passes, the state says why.
    run.stop_sign.publish(Bool(data=True))
    run.spin(0.3, 'nav')
    output = run.spin(0.5, 'nav')
    assert output == set(), f'the stop sign should hold navigation, got {output}'
    assert run.until_said('none', 'nav'), run.state_says()
    said = run.last_said()
    assert said.get('held') == 'nav', said
    assert said.get('locks') == 'stop_sign 30', said
    # The keyboard (90) is above the lock: it drives, and the state says so.
    assert run.until_mux_passes('keyboard', 5.0)
    assert run.until_said('keyboard', 'keyboard', 'nav'), run.state_says()
    assert run.last_said().get('held') == 'nav', run.state_says()
    run.stop_sign.publish(Bool(data=False))


def test_the_estop_is_a_state_only_a_person_clears(run):
    # 23 Dec audit 1.3: a press holds everyone, the joystick too; a stray false does
    # nothing; only the clear service lets go.
    assert run.until_mux_passes('joy', 5.0)
    run.estop.publish(Bool(data=True))
    run.spin(0.3, 'joy')
    assert run.spin(0.5, 'joy') == set(), 'a pressed e-stop must hold the joystick'
    for _ in range(5):
        run.estop.publish(Bool(data=False))
    run.spin(0.3, 'joy')
    assert run.spin(0.7, 'joy') == set(), 'a false on /safety/estop must not clear it'
    run.estop.publish(Bool(data=True))  # someone still pressing
    run.spin(0.2)
    refused = run.call_clear()
    assert not refused.success, 'a clear within 1 s of a press is refused'
    run.spin(1.0)
    answer = run.call_clear()
    assert answer.success, answer.message
    assert run.until_mux_passes('joy', 5.0), 'cleared, the joystick drives again'


def test_a_silent_estop_keeper_locks_everyone(run):
    # The keeper says the state at 10 Hz; twist_mux's estop_state lock has a 0.5 s timeout.
    assert run.until_mux_passes('joy', 5.0)
    run.stop_keeper()
    run.spin(0.8, 'joy')
    assert run.spin(0.7, 'joy') == set(), 'a dead keeper must lock everyone'


def test_a_joystick_lost_while_held_never_hands_the_car_to_a_program(run):
    # 27 Dec: a person held a script back with the deadman; the pad unplugged, the script
    # drove 0.5 s later. Lost isn't let go.
    both = ('joy', 'scripted')
    assert SPEED['scripted'] in run.hold_pad(1.0, False, 'scripted'), 'nobody holds: it drives'
    run.hold_pad(0.5, True, *both)
    assert run.hold_pad(0.5, True, *both) == {SPEED['joy']}, 'the person outranks it'
    # Let go, and heard: still the person's (29 Dec), until they give it back.
    assert SPEED['scripted'] not in run.hold_pad(1.5, False, 'scripted'), 'let go: it waits'
    assert run.give_back().success
    assert SPEED['scripted'] in run.hold_pad(0.7, False, 'scripted'), 'given back: it drives'
    # Unplugged while held: nothing from the pad, nothing for its slot.
    run.hold_pad(1.0, True, *both)
    lost = run.spin(2.0, 'scripted')
    assert SPEED['scripted'] not in lost, f'the script drove with the pad lost: {lost}'
    # Plugged in again, nobody holding: still held. A person at the keyboard drives.
    assert SPEED['scripted'] not in run.hold_pad(1.0, False, 'scripted')
    assert SPEED['keyboard'] in run.hold_pad(0.6, False, 'keyboard')
    # Held, driving, let go and given back: the script may drive.
    run.hold_pad(0.6, True, *both)
    run.hold_pad(0.7, False, 'scripted')
    assert run.give_back().success
    assert SPEED['scripted'] in run.hold_pad(0.7, False, 'scripted'), 'back, and given back'
    # The nodes behind a live pad dead: held. The e-stop's clear forgets the dead pad, but
    # doesn't give the car away: a person does.
    run.hold_pad(1.0, True, *both)
    assert SPEED['scripted'] not in run.hold_pad(1.5, True, 'scripted')
    run.spin(0.5, 'scripted')
    assert run.call_clear().success
    assert SPEED['scripted'] not in run.spin(1.0, 'scripted'), 'cleared is not given back'
    assert run.give_back().success
    run.spin(0.3, 'scripted')
    assert SPEED['scripted'] in run.spin(0.5, 'scripted'), 'a person gave it back'


def test_the_car_stays_a_persons_until_it_is_given_back(run):
    # 29 Dec: a person took the joystick and let go; navigation drove on 0.5 s later. The
    # RC's right stick has always kept the car.
    assert SPEED['nav'] in run.hold_pad(1.0, False, 'nav'), 'a pad lying there takes nothing'
    run.hold_pad(0.5, True, 'joy', 'nav')
    refused = run.give_back()
    assert not refused.success and 'let go' in refused.message, 'not while they hold it'
    assert run.hold_pad(2.0, False, 'nav') <= {SPEED['joy']}, 'let go: navigation waits'
    assert run.last_said().get('locks') == 'hand_kept 61', run.state_says()
    assert SPEED['keyboard'] in run.hold_pad(0.6, False, 'keyboard'), 'a person still drives'
    assert run.give_back().success
    assert SPEED['nav'] in run.hold_pad(0.7, False, 'nav'), 'given back: it drives'


def test_a_computer_that_only_talks_never_drives(run):
    # 29 Dec: a person drives in traffic, the computer plans beside them.
    assert run.call(run.talks, SetBool.Request(data=True)).success
    run.spin(0.7, 'nav')
    for driver in ('nav', 'point', 'scripted', 'tests'):
        assert run.spin(0.6, driver) == set(), f'{driver} drove, though it only talks'
    run.hold_pad(0.6, True, 'joy', 'nav')
    run.hold_pad(0.7, False, 'nav')
    assert run.spin(1.0, 'nav') == set(), 'let go of the joystick: it still only talks'
    assert not run.give_back().success, 'not while it only talks'
    assert run.call(run.talks, SetBool.Request(data=False)).success
    assert run.spin(1.0, 'nav') == set(), 'the switch off is not the car given back'
    assert run.give_back().success
    assert SPEED['nav'] in run.spin(1.0, 'nav')


def guard_up(run):
    """Start the guard and wait until its lock is open."""
    run.start_guard()
    end = time.monotonic() + 15.0
    while time.monotonic() < end and not (run.guard_lock and not run.guard_lock[-1]):
        run.drive_seeing(0.3, False)
    assert run.guard_lock and not run.guard_lock[-1], "the guard's hold never opened"


@pytest.mark.parametrize('run', [True], indirect=True)
@pytest.mark.parametrize('which', [0, 1], ids=['zone', 'hold'])
def test_a_crashed_guard_holds_every_program_never_a_person(run, which):
    # 27 Dec: the guard stops a program only by its lock. Its zone or its hold dead, the
    # last word was "clear": a script drove on at a wall. Silence must hold it.
    guard_up(run)
    assert SPEED['scripted'] in run.drive_seeing(1.5, False, 'scripted'), 'clear: it drives'
    run.crash_guard(which)
    run.drive_seeing(2.0, True, 'scripted')
    for driver in ('tests', 'scripted', 'buttons'):
        out = run.drive_seeing(0.8, True, driver)
        assert out == set(), f'{driver} drove at a wall with the guard dead: {out}'
    assert SPEED['keyboard'] in run.drive_seeing(0.8, True, 'keyboard'), 'a person still drives'


@pytest.mark.parametrize('run', [True], indirect=True)
def test_the_guard_holds_every_program_never_a_person(run):
    # Ben, 24 Dec (the audit's A14, A16, A57): the stop zone judges what twist_mux passes,
    # so the actuator tests (60), a script (50) and the buttons (45) stop for an obstacle,
    # as navigation does; a person (90) still drives.
    guard_up(run)
    for driver in ('tests', 'scripted', 'buttons'):
        assert SPEED[driver] in run.drive_seeing(1.0, False, driver), f'{driver}, clear'
        run.drive_seeing(0.5, True, driver)
        held = run.drive_seeing(1.0, True, driver)
        assert held <= {0.0}, f'{driver} must be held with a wall ahead, got {held}'
        assert held == {0.0}, 'zeros, not silence: ego brakes at once (27 Dec)'
        assert run.guard_lock[-1], 'the lock says true'
        assert SPEED['keyboard'] in run.drive_seeing(0.6, True, 'keyboard', driver), (
            'a person drives through the guard')
        # Gone: the hold lets go after 1 s clear, the guard judging the last command again.
        run.drive_seeing(1.8, False)
        assert SPEED[driver] in run.drive_seeing(1.5, False, driver), (
            f'{driver} drives again once the way stays clear')
