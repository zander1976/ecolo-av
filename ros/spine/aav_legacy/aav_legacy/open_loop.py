"""
The open mode's brake (`speed_loop.mode: open`): slow down when ego slows down. No ROS here.

The 2025-26 mapping only ever sent less throttle, and a light brake below stop_speed: asked
to stop from 1 m/s, the car coasted. Here the car's speed is the wheels' (/vehicle/odom)
while they turn, else a guess that never runs ahead of a slow car: it falls by `coast_decel`
from the last speed asked. Too fast by `brake_band`, or asked to stop while it rolls: throttle
off, `slow_brake`. Asked the other way: it brakes to a stand first.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

STANDSTILL = 0.05     # m/s: slower than this, the car stands


@dataclass
class OpenConfig:
    """The open mode's brake: levels 0..1, speeds m/s. All GUESSES until test 4.3."""

    slow_brake: float = 0.5    # the brake while slowing, 0..1; 0: never (the 2025-26 mapping)
    brake_band: float = 0.25   # m/s too fast before it brakes; it lets go within `release`
    release: float = 0.05      # m/s
    coast_decel: float = 0.7   # m/s^2: how fast the guess falls with no wheel speed


class OpenLoop:
    """The car's speed as far as it is known, and whether to brake."""

    def __init__(self, config: OpenConfig):
        self.cfg = config
        self.reset()

    def reset(self) -> None:
        """Forget: a stop it didn't make."""
        self.speed = 0.0        # m/s, its size
        self.way = 1.0          # +1 forward, -1 back
        self.braking = False

    def update(self, target: float, measured: Optional[float], dt: float,
               stop_speed: float) -> bool:
        """Return True to brake this tick: ego asks `target` m/s, the wheels read `measured`."""
        if self.speed < STANDSTILL and abs(target) >= stop_speed:
            self.way = -1.0 if target < 0.0 else 1.0
        want = max(0.0, target * self.way)
        if measured is not None and abs(measured) >= STANDSTILL:
            self.speed = abs(measured)
        else:
            self.speed = max(want, self.speed - self.cfg.coast_decel * dt)
        if self.cfg.slow_brake <= 0.0:
            return False
        over = self.speed - want
        if want < stop_speed:
            self.braking = self.speed >= STANDSTILL
        elif over > self.cfg.brake_band:
            self.braking = True
        elif over <= self.cfg.release:
            self.braking = False
        return self.braking
