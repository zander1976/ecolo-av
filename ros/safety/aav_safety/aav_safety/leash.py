"""
The goal leash (TODO 116): a goal's owner that goes quiet loses its goals. No ROS here.

The language driver (aav_language) runs on a laptop and sends goals to drivers on the car
(/scripted_drive, /follow_gps_waypoints). A ROS action carries on when its client
vanishes, so a laptop dropping off the WiFi mid-drive left the car driving a goal
nobody could see or stop but the safety driver. The owner beats; the leash, on the car,
trips when the beats stop, and stays tripped:

    beats (1, 2, 3...) ─► armed ─► silent over `timeout` s ─► tripped: cancel the goals,
                                                              and again at every check
    beat 0 (goodbye: the owner closed cleanly, cancelling its own) ─► disarmed

Tripped, it cancels at every check, not once: a goal that reaches the server after the
first cancel (sent just before the laptop went quiet, or a second goal from a half-alive
laptop) is cancelled too. A trip is a cancel, so the car slows to a stop the driver's own
way: not an e-stop (a laptop dropping off is no reason to brake hard on the road). The
next beat re-arms it; a goodbye beat (0) clears it.
"""

from dataclasses import dataclass, field
from typing import Optional

GOODBYE = 0


@dataclass
class Leash:
    """Watches one owner's beats. `timeout` s of silence while armed trips it."""

    timeout: float = 1.0
    last: Optional[float] = field(default=None)
    tripped: bool = False

    @property
    def armed(self) -> bool:
        return self.last is not None

    def beat(self, value: int, now: float) -> None:
        """Take a beat from the owner: a count arms it, GOODBYE disarms it (nothing cancelled)."""
        self.last = None if value == GOODBYE else now
        self.tripped = False

    def check(self, now: float) -> bool:
        """
        Return True if the goals must be cancelled now.

        True the moment an armed owner has been silent over `timeout` s, and at every check
        after, until the next beat: so no later goal slips through.
        """
        if self.tripped:
            return True
        if self.last is None or now - self.last <= self.timeout:
            return False
        self.last = None
        self.tripped = True
        return True
