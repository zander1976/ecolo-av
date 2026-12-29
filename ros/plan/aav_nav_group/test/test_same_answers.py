"""
The same answers: the navigation group against the five programs it replaces.

Step 2 (and step 3's parameter check) of docs/designs/2026-12-14_navigation-group.md.
navigation.launch.py starts twice on the test's own ROS domain, this computer only:
first `nav_group:=false` (costmap, planner, navigator, velocity_smoother and mpc, each
its own program), then `nav_group:=true` (aav_nav_group's nav_group, all five inside).
Both runs get the same inputs, on the test's clock (use_sim_time): the example lot's
map, the car standing at the origin (map = odom), an empty lidar scan, and one goal,
15 m ahead and 2 m left, through /navigate_to_pose. Then the two runs must give:

| What | How alike |
|---|---|
| every parameter of each of the five nodes | equal, name by name (step 3) |
| the global and local costmaps (raw, 0-255), from the goal on | the same cells, byte for byte |
| the first plan (/plan) | the same poses, to the bit (its stamp is each run's clock) |
| the follower's command (cmd_vel_nav) | the same at each tick both heard, to 1e-6 (*) |
| the smoother's (/drivers/nav/cmd_vel) | each tick, within the other's two ticks each side (**) |

The clock moves 0.05 s a step and waits for the follower's answer and the smoother's, so
neither skips a tick on a slow computer. The follower's are matched by their stamp less
the goal's, the smoother's by the tick they came out on.
(*) Each stream lined up by one offset of its own for the whole run: a late first plan
starts one run's stream later.
(**) The smoother's timer is due on the very tick the follower answers, so whether it has
that answer yet, or still the one before, is a race the two programs may settle
differently on any tick. Its command then lies between its neighbours', never outside
them; a different sum drifts out of that band within a few ticks.

Needs the workspace built and sourced: `colcon test` runs it.
"""

import os
import signal
import subprocess
import tempfile
import time

import pytest

try:
    from action_msgs.msg import GoalStatus
    from ament_index_python.packages import get_package_share_directory
    from builtin_interfaces.msg import Time
    from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped
    from nav2_msgs.action import NavigateToPose
    from nav2_msgs.msg import Costmap
    from nav_msgs.msg import Odometry, Path as PathMsg
    from rcl_interfaces.srv import GetParameters, ListParameters
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.serialization import serialize_message
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
except ImportError:
    rclpy = None

pytestmark = pytest.mark.skipif(rclpy is None, reason='needs ROS sourced: colcon test')

NODES = ('costmap', 'planner', 'navigator', 'velocity_smoother', 'mpc')
T0 = 1000.0
STEP = 0.05
GOAL = (15.0, 2.0)
# Clock steps after the goal is sent: 6 s of the car's time.
STEPS = 120
LATEST = 200         # ticks the first plan may take: 10 s


def stamp_of(t):
    """Return a time in s as a stamp."""
    sec = int(t)
    return Time(sec=sec, nanosec=int(round((t - sec) * 1e9)))


def nanos(stamp):
    """Return a stamp in ns."""
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class Rig:
    """The test's node: the clock, the car standing still, and what it hears."""

    def __init__(self):
        self.node = rclpy.create_node('nav_group_same_answers')
        self.k = 0
        self.goal_ns = 0
        self.reset()
        reliable = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
        self.subs = [
            self.node.create_subscription(Costmap, '/drivers/nav/costmap/global_raw',
                                          lambda m: self.grid('global', m), reliable),
            self.node.create_subscription(Costmap, '/drivers/nav/costmap/local_raw',
                                          lambda m: self.grid('local', m), reliable),
            self.node.create_subscription(PathMsg, '/plan', self.plan, reliable),
            self.node.create_subscription(TwistStamped, '/cmd_vel_nav',
                                          lambda m: self.cmd('follower', m), reliable),
            self.node.create_subscription(TwistStamped, '/drivers/nav/cmd_vel',
                                          lambda m: self.cmd('smoother', m), reliable),
        ]
        self.clock = self.node.create_publisher(Clock, '/clock', 10)
        self.tf = self.node.create_publisher(TFMessage, '/tf', 100)
        self.odom = self.node.create_publisher(Odometry, '/localization/odom/local', 10)
        self.scan = self.node.create_publisher(LaserScan, '/sensors/lidar/scan',
                                               qos_profile_sensor_data)
        self.goals = ActionClient(self.node, NavigateToPose, '/navigate_to_pose')

    def reset(self):
        self.grids = {'global': set(), 'local': set()}
        self.plans = []
        self.cmds = {'follower': {}, 'smoother': {}}
        self.listening = True

    def grid(self, which, msg):
        self.grids[which].add(bytes(msg.data))

    def plan(self, msg):
        # The poses only: the stamps are each run's own clock.
        self.plans.append([(p.pose.position.x, p.pose.position.y, p.pose.orientation.z,
                            p.pose.orientation.w) for p in msg.poses])

    def cmd(self, which, msg):
        if not self.listening:
            return
        t = msg.twist
        # By the time since the goal, in ms: the same tick in both runs.
        since = round((nanos(msg.header.stamp) - self.goal_ns) / 1e6)
        if which == 'smoother':
            # Its stamp is the command it smoothed, and two ticks may smooth the same one:
            # kept by the tick it came out on instead.
            since = self.since()
        self.cmds[which][since] = (
            t.linear.x, t.linear.y, t.angular.z)

    def since(self):
        """Return the clock's time since the goal, in ms."""
        return round((nanos(stamp_of(self.now())) - self.goal_ns) / 1e6)

    def tick(self):
        """Move the clock one step; the car stands at the origin."""
        self.k += 1
        stamp = stamp_of(self.now())
        self.clock.publish(Clock(clock=stamp))
        transforms = []
        for parent, child in (('map', 'odom'), ('odom', 'base_link')):
            tf = TransformStamped()
            tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, parent, child
            tf.transform.rotation.w = 1.0
            transforms.append(tf)
        self.tf.publish(TFMessage(transforms=transforms))
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id = stamp, 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.orientation.w = 1.0
        self.odom.publish(odom)
        scan = LaserScan()
        scan.header.stamp, scan.header.frame_id = stamp, 'base_link'
        scan.angle_min, scan.angle_max = -3.14159265, 3.14159265
        scan.angle_increment = 2 * 3.14159265 / 720
        scan.range_min, scan.range_max = 0.3, 30.0
        scan.ranges = [float('inf')] * 720
        self.scan.publish(scan)

    def now(self):
        """Return the clock's time, s."""
        return T0 + STEP * self.k

    def spin(self, seconds, until=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)
            if until is not None and until():
                return True
        return until is None

    def parameters(self, name):
        """Return one node's every parameter, name -> value message bytes."""
        lister = self.node.create_client(ListParameters, f'/{name}/list_parameters')
        getter = self.node.create_client(GetParameters, f'/{name}/get_parameters')
        try:
            assert lister.wait_for_service(timeout_sec=20.0), f'{name}: no parameters'
            future = lister.call_async(ListParameters.Request())
            assert self.spin(20.0, future.done), f'{name}: list_parameters'
            names = sorted(future.result().result.names)
            future = getter.call_async(GetParameters.Request(names=names))
            assert self.spin(20.0, future.done), f'{name}: get_parameters'
            return {n: bytes(serialize_message(v))
                    for n, v in zip(names, future.result().values)}
        finally:
            self.node.destroy_client(lister)
            self.node.destroy_client(getter)


def tail(log):
    """Return the launch's last words."""
    log.flush()
    with open(log.name) as f:
        return f.read()[-3000:]


def play(rig, nav_group):
    """Launch navigation, drive it with the rig's clock and one goal, return what it said."""
    rig.reset()
    share = get_package_share_directory('aav_navigation')
    command = ['ros2', 'launch', 'aav_navigation', 'navigation.launch.py',
               'use_sim_time:=true', f'map:={share}/maps/example_lot.yaml',
               'tracker:=mpc', f'nav_group:={str(nav_group).lower()}']
    log = tempfile.NamedTemporaryFile('w+', prefix='nav_group_test_', suffix='.log',
                                      delete=False)
    proc = subprocess.Popen(command, start_new_session=True, stdout=log,
                            stderr=subprocess.STDOUT)
    try:
        # Ticks until the costmaps are out and the navigator takes goals.
        ready = False
        for _ in range(1200):
            rig.tick()
            rig.spin(0.05)
            assert proc.poll() is None, tail(log)
            if rig.grids['global'] and rig.grids['local'] and \
                    rig.goals.server_is_ready():
                ready = True
                break
        assert ready, ('navigation never got ready: '
                       f'{[k for k, v in rig.grids.items() if not v]} {tail(log)}')
        params = {name: rig.parameters(name) for name in NODES}
        # The costmaps compared are those published from the goal on. Before, a costmap
        # may still go out once before the map reached it (19 Dec, a busy pixi run test:
        # the five programs' run sent an all-free local costmap the group's didn't); that
        # is the start's timing, not an answer.
        rig.grids = {'global': set(), 'local': set()}
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = stamp_of(rig.now())
        rig.goal_ns = nanos(goal.pose.header.stamp)
        goal.pose.pose.position.x, goal.pose.pose.position.y = GOAL
        goal.pose.pose.orientation.w = 1.0
        sent = rig.goals.send_goal_async(goal)
        assert rig.spin(20.0, sent.done) and sent.result().accepted, 'goal refused'
        # STEPS ticks from the follower's first answer, not from the goal: on a slow runner
        # the plan came 5.8 s after the goal, and 4 answers were left to compare (CI x86,
        # 29 Dec).
        answered = 0
        for _ in range(LATEST + STEPS):
            if answered >= STEPS:
                break
            answered += bool(rig.cmds['follower'])
            rig.tick()
            stamp = rig.since()
            # The follower's answer to this tick (once it follows a plan), then the
            # smoother's (once it has had a command): the clock never outruns either.
            following = rig.spin(1.0, lambda s=stamp: s in rig.cmds['follower'])
            if following and rig.cmds['smoother']:
                rig.spin(1.0, lambda s=stamp: s in rig.cmds['smoother'])
            rig.spin(0.02)
        handle = sent.result()
        # The stop that answers the cancel carries the last tick's stamp: it isn't an
        # answer to that tick, and with the runs lined up a few ticks apart it would
        # face the other run's driving command (CI x86, 21 Dec: offset 9, tick 6000).
        rig.listening = False
        handle.cancel_goal_async()
        rig.spin(1.0)
        assert handle.status != GoalStatus.STATUS_ABORTED, f'the goal failed: {tail(log)}'
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(20)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait()
        log.close()
        os.remove(log.name)
    return params, rig.grids, rig.plans, rig.cmds


def same(x, y):
    """Two commands equal to 1e-6 in every part."""
    return all(abs(p - q) <= 1e-6 for p, q in zip(x, y))


EDGE = 0.001        # m/s, rad: 0.06 degrees of steering


def between(stamp, a, g):
    """
    Each run's command at `stamp` lies, part by part, in the other's two ticks each side.

    The smoother may smooth this tick's command or the one before (the module docstring's
    race), so it may be a tick ahead or behind along a ramp, or part way. Where the steering
    turns back, the late one keeps a trace of the peak: up to 0.0008 rad outside (GitHub's
    runners, 27 Dec, 2 ticks of 118), so the band is EDGE wider.
    """
    def inside(cmd, other):
        keys = sorted(other)
        i = keys.index(stamp)
        near = [other[k] for k in keys[max(0, i - 2):i + 3]]
        return all(min(n[k] for n in near) - EDGE <= cmd[k] <= max(n[k] for n in near) + EDGE
                   for k in range(len(cmd)))
    return inside(g[stamp], a) and inside(a[stamp], g)


def aligned(a, g, most=LATEST):
    """
    Return g re-keyed onto a's ticks by the whole-tick offset that matches most.

    The follower answers once its first plan is in; on a busy computer (CI's ARM, 20 Dec)
    one run's plan may come later, so its whole stream starts later (22 Dec: 21 ticks). The
    answers must still be the same, only shifted: one offset for the whole run, at most
    `most` ticks (50 ms each), and the stamps are ms since the goal.
    """
    keys = sorted(g)
    best, best_hits = 0, -1
    for d in range(-most, most + 1):
        hits = sum(1 for i, s in enumerate(keys) if 0 <= i + d < len(keys)
                   and keys[i + d] in a and same(a[keys[i + d]], g[s]))
        if hits > best_hits:
            best, best_hits = d, hits
    return {keys[i + best]: g[s] for i, s in enumerate(keys)
            if 0 <= i + best < len(keys)}, best


def test_the_group_answers_as_the_five_programs():
    domain = os.environ.get('AAV_TEST_DOMAIN') or str(160 + os.getpid() % 40)
    os.environ.update(ROS_DOMAIN_ID=domain, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    rclpy.init()
    try:
        rig = Rig()
        alone = play(rig, False)
        rig.k += 200
        group = play(rig, True)
        rig.node.destroy_node()
    finally:
        rclpy.try_shutdown()
    (params_a, grids_a, plans_a, cmds_a), (params_g, grids_g, plans_g, cmds_g) = alone, group

    for name in NODES:
        assert sorted(params_a[name]) == sorted(params_g[name]), (
            f'{name}: different parameters: '
            f'{sorted(set(params_a[name]) ^ set(params_g[name]))[:5]}')
        differ = [p for p in params_a[name] if params_a[name][p] != params_g[name][p]]
        assert not differ, f'{name}: different values: {differ[:5]}'
    for which in ('global', 'local'):
        assert grids_a[which] and grids_g[which], f'no {which} costmap after the goal'
        assert grids_a[which] == grids_g[which], f'the {which} costmaps differ'
    assert plans_a and plans_g, 'no plan'
    assert plans_a[0] == plans_g[0], 'the first plans differ'
    for which in ('follower', 'smoother'):
        a, g = cmds_a[which], cmds_g[which]
        # Each by its own offset for the whole run: the smoother can sit a tick off where
        # the follower doesn't (CI x86, 21 Dec: 49 of 84).
        g, shift = aligned(a, g)
        print(f'{which}: the group run lined up {shift} ticks over')
        both = sorted(set(a) & set(g))
        print(f'{which}: {len(a)} alone, {len(g)} in the group, {len(both)} both')
        assert len(both) >= 0.8 * min(len(a), len(g)) > 0, f'{which}: few common ticks'
        assert any(abs(a[s][0]) > 0.05 for s in both), f'{which}: the car never moves'
        differ = [s for s in both if not same(a[s], g[s])]
        if which == 'smoother':
            print(f'smoother: {len(differ)} ticks not equal, '
                  f'{len([s for s in differ if not between(s, a, g)])} out of the band')
            differ = [s for s in differ if not between(s, a, g)]
        assert not differ, (f'{which}: {len(differ)} of {len(both)} commands differ, '
                            f'first {a[differ[0]]} vs {g[differ[0]]}')


def test_a_stream_starting_late_is_lined_up():
    """A run whose follower starts 21 ticks late (CI's ARM, 22 Dec) lines up exactly."""
    ramp = [(min(1.0, 0.05 * i), 0.0, 0.01 * i) for i in range(120)]
    a = {50 * i: ramp[i] for i in range(120)}
    g = {50 * (i + 21): ramp[i] for i in range(99)}
    lined, shift = aligned(a, g)
    assert shift == -21
    assert all(same(a[s], lined[s]) for s in lined)


def test_a_smoother_tick_part_way_along_a_ramp_is_in_the_band():
    """A slipped tick between the other run's neighbours passes; one outside them doesn't."""
    a = {50 * i: (0.1 * i, 0.0, 0.0) for i in range(10)}
    g = dict(a)
    g[250] = (0.47, 0.0, 0.0)
    assert between(250, a, g)
    g[250] = (0.9, 0.0, 0.0)
    assert not between(250, a, g)


def test_a_different_ramp_leaves_the_band():
    """A smoother a tenth slower than the other is caught, lined up as well as can be."""
    a = {50 * i: (min(1.0, 0.05 * i), 0.0, 0.0) for i in range(60)}
    g = {50 * i: (min(1.0, 0.045 * i), 0.0, 0.0) for i in range(60)}
    g, _ = aligned(a, g)
    assert [s for s in sorted(set(a) & set(g)) if not between(s, a, g)]
