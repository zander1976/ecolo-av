"""
The e-stop as a bridge sees it (the audit, 23 Dec, row 1.3); the Rust bridges' rule.

aav_safety's estop_keeper owns the e-stop and says it on /safety/estop/state ten times a
second. Once heard it decides: true, or silent for longer than SILENT, is pressed, and a
false on /safety/estop no longer clears anything. A press on /safety/estop brakes at once
and holds for SILENT while the keeper takes it. Never heard: /safety/estop alone, as
before. No ROS: times are seconds on any steady clock.
"""

SILENT = 0.5


class EstopView:
    """What a bridge has heard of the e-stop."""

    def __init__(self):
        self._raw = False
        self._press = None
        self._state = None

    def raw(self, now, data):
        """Note a message on /safety/estop at `now`."""
        self._raw = bool(data)
        if data:
            self._press = now

    def state(self, now, data):
        """Note a message on /safety/estop/state at `now`."""
        self._state = (bool(data), now)

    def pressed(self, now):
        """Return True while the car must brake."""
        def within(at):
            return now - at <= SILENT
        pressed_now = self._press is not None and within(self._press)
        if self._state is None:
            return self._raw
        pressed, at = self._state
        return pressed or not within(at) or pressed_now
