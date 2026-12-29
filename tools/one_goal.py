"""
Send a virtual car one goal, wait for its end, and never leave it running behind you.

Used by tools/go_there.py and tools/drive_pattern.py, the programs behind the web page's WHO
DRIVES card (the Garage, step 4). `ros2 action send_goal` can be stopped before its goal is
accepted, and then nobody cancels it: here a Ctrl-C waits for the answer, cancels, and then
waits until the driver has let go (29 Dec).
"""

import signal
import time

FIND = 15.0      # s to hear the car and find its driver
ANSWER = 4.0     # s for the driver to answer a goal, or a cancel
LET_GO = 9.0     # s to slow down and end after a cancel; aav_web's TIDY is longer
SAY_EVERY = 2.0  # s between two lines of progress


class NoCarError(Exception):
    """There is no virtual car to send a goal to; its words say why."""


class OneGoal:
    """A node that sends one goal to one action server on a virtual car."""

    def __init__(self, name, action_type, action):
        """Make the node; `name` is its own, `action` the driver's."""
        from aav_interfaces.msg import DataSource
        import rclpy
        from rclpy.action import ActionClient
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from rclpy.signals import SignalHandlerOptions
        # Ours, not rclpy's: a Ctrl-C must still be able to cancel the goal.
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.stopped = False
        for s in (signal.SIGINT, signal.SIGTERM):
            signal.signal(s, self._stop)
        self.node = rclpy.create_node(name)
        self._sources = {}
        self.node.create_subscription(
            DataSource, '/system/source',
            lambda m: self._sources.__setitem__(m.announcer, {s.source for s in m.sensors}),
            QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._client = ActionClient(self.node, action_type, action)
        self._action = action

    def _stop(self, *_):
        self.stopped = True

    def close(self):
        """Take the node down."""
        import rclpy
        self.node.destroy_node()
        rclpy.shutdown()

    def wait(self, ready, seconds, heed_stop=True):
        """Spin until `ready()`, for `seconds` at most; return whether it is."""
        import rclpy
        until = time.monotonic() + seconds
        while not ready() and not (heed_stop and self.stopped) and time.monotonic() < until:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        return ready()

    def find(self, heard=lambda: True):
        """Wait for the car (and `heard()`); raise NoCarError unless it is a virtual one."""
        from aav_interfaces.msg import SensorSource
        if not self.wait(lambda: self._sources and heard() and self._client.server_is_ready(),
                         FIND):
            raise NoCarError(f'no car heard here, or nobody serves {self._action}')
        if set().union(*self._sources.values()) != {SensorSource.SIM}:
            raise NoCarError('this is not a virtual car alone (/system/source)')

    def run(self, goal, within, say=lambda: None, feedback=None):
        """
        Send `goal` and wait for its end.

        Return its result (the action's own, with `.status`), or None: refused, stopped or
        not done `within` seconds. Whatever happens, it has let go, or said that it hasn't.
        """
        if self.stopped:
            return None
        sent = self._client.send_goal_async(goal, feedback_callback=feedback)
        if not self.wait(sent.done, ANSWER, heed_stop=False):
            print('FAIL: the driver did not answer', flush=True)
            return None
        handle = sent.result()
        if not handle.accepted:
            print('FAIL: the driver refused it', flush=True)
            return None
        ended = handle.get_result_async()
        until, due = time.monotonic() + within, 0.0
        while not ended.done() and not self.stopped and time.monotonic() < until:
            self.wait(ended.done, 0.1)
            if time.monotonic() >= due:
                say()
                due = time.monotonic() + SAY_EVERY
        if ended.done():
            return ended.result()
        print('stopping' if self.stopped else f'FAIL: not done in {within:.0f} s: stopping',
              flush=True)
        self.wait(handle.cancel_goal_async().done, ANSWER, heed_stop=False)
        if self.wait(ended.done, LET_GO, heed_stop=False):
            print('it has let go', flush=True)
        else:
            print('FAIL: IT HAS NOT LET GO: use the e-stop', flush=True)
        return None
