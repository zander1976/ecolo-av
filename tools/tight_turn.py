"""
The tight-turn check's maths (sim_check.py --tight-turn): does ego slow the car for a turn.

T5.4's done-test, from the proposal: "in the simulator, a tight turn command slows the car
to the computed speed". No ROS: tested in tools/tests/test_tight_turn.py.

One run: a scripted drive asks for TURN_SPEED on a circle of curvature TURN_CURVATURE.
ego must cap the speed at the turn's speed, the fastest that keeps the sideways
acceleration (v^2 x k) under its limit (aav_ego dynamics.py, curve_speed):

```text
  speed ▲  asked ─ ─ ─ ─ ─ ─ ─ ─ ─ ─   TURN_SPEED, never reached
        │       ┌──────────────────   the turn's speed: ego's cap
        │      ╱  steady: the last half of the hold, judged here
        └─────┴────────────────────▶ t
```

The computed speed comes from the same files ego reads (vehicle.yaml, ego.yaml) and the
same function ego runs, so a change to the body or the limit moves the check with it.
At the car's 1 m/s cap this year the limit can't bind (full lock at 1 m/s is about
0.3 m/s^2 sideways), so the check drives faster, in the simulator only (sim_speed:=3).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import os
from typing import Optional, Sequence, Tuple

import _source_tree
from aav_ego import dynamics

ROOT = str(_source_tree.ROOT)

TURN_SPEED = 3.0        # m/s asked: over the turn's speed, so ego must slow the car
TURN_CURVATURE = 0.3    # 1/m: a 3.3 m radius, inside full lock (about 2.9 m)
TURN_HOLD = 15.0        # s the scripted driver holds the speed it asked for
SIM_SPEED = 3           # ego's cap for the run (sim_speed:=), so TURN_SPEED isn't capped first
BAND = 0.05             # the steady speed within 5 % of the computed one; the peak under +5 %
MIN_SAMPLES = 10        # fewer steady samples than this: no verdict

# (t, x, y, yaw, v): the probe's truth track (sim_check.py on_truth)
Sample = Tuple[float, float, float, float, float]

BODY_KEYS = ('mass', 'track', 'cg_height', 'tyre_grip', 'full_throttle_accel',
             'full_brake_decel')


def body_from(ego_params: dict, ego_yaml: dict) -> dynamics.Body:
    """Return ego's Body: vehicle.yaml's numbers (vehicle.ego_params) and ego.yaml's."""
    return dynamics.Body(payload=float(ego_yaml.get('payload', 0.0)),
                         max_lateral_accel=float(ego_yaml['max_lateral_accel']),
                         **{k: ego_params[k] for k in BODY_KEYS})


def files_body(root: str = ROOT) -> dynamics.Body:
    """Return the Body ego builds from this checkout's vehicle.yaml and ego.yaml."""
    import yaml
    from aav_description import vehicle
    cfg = vehicle.load(os.path.join(root, 'ros', 'bringup', 'aav_description', 'config',
                                    'vehicle.yaml'))
    with open(os.path.join(root, 'ros', 'ego', 'aav_ego', 'config', 'ego.yaml')) as f:
        ego = yaml.safe_load(f)['ego']['ros__parameters']
    return body_from(vehicle.ego_params(cfg), ego)


def turn_speed(body: dynamics.Body, curvature: float = TURN_CURVATURE) -> float:
    """Return the speed (m/s) ego should hold on this turn: its own curve_speed."""
    return dynamics.curve_speed(body, curvature)


def path_curvature(samples: Sequence[Sample]) -> Optional[float]:
    """Return the curvature (1/m) the car drove: the heading turned over the distance."""
    turned = sum(_angle(b[3] - a[3]) for a, b in zip(samples, samples[1:]))
    distance = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(samples, samples[1:]))
    return turned / distance if distance > 0.5 else None


@dataclass
class Verdict:
    ok: Optional[bool]      # None: no verdict (too few samples)
    detail: str


def judge(samples: Sequence[Sample], expected: float, asked: float = TURN_SPEED,
          curvature: float = TURN_CURVATURE,
          commands: Optional[Sequence[Tuple[float, float]]] = None) -> Verdict:
    """
    Judge one held turn: samples (the truth) from the drive's start to its slowing.

    commands: ego's (stamp, speed) to the simulator over the same time. T5.4 is ego's
    job, so with them the verdict is on ego's steady command (the mean over the last
    half within BAND of the turn's speed, none more than BAND over it); the truth's
    speed, which also carries the simulated speed loop's error (TODO 163), is reported.
    Without them the truth is judged the same way.
    """
    if expected >= asked:
        return Verdict(None, f'the turn allows {expected:.2f} m/s, over the {asked:g} asked: '
                             'it tests nothing')
    if len(samples) < 2 * MIN_SAMPLES:
        return Verdict(None, f'only {len(samples)} samples')
    half = samples[0][0] + (samples[-1][0] - samples[0][0]) / 2.0
    steady = [s for s in samples if s[0] >= half]
    if len(steady) < MIN_SAMPLES:
        return Verdict(None, f'only {len(steady)} steady samples')
    mean = sum(s[4] for s in steady) / len(steady)
    peak = max(s[4] for s in samples)
    k = path_curvature(steady)
    sideways = mean * mean * abs(k) if k is not None else math.nan
    drove = f'{k:.3f}' if k is not None else '?'
    truth = (f'the car: steady {mean:.2f} m/s, peak {peak:.2f}, drove {drove} 1/m, '
             f'{sideways:.2f} m/s^2 sideways')
    judged, judged_peak, who = mean, peak, 'the car'
    if commands is not None:
        start, end = samples[0][0], samples[-1][0]
        held = [v for t, v in commands if half <= t <= end]
        if len(held) < MIN_SAMPLES:
            return Verdict(None, f"only {len(held)} of ego's commands; {truth}")
        judged = sum(held) / len(held)
        judged_peak = max(v for t, v in commands if start <= t <= end)
        who = 'ego'
    ok = (abs(judged - expected) <= BAND * expected
          and judged_peak <= (1.0 + BAND) * expected)
    lead = (f'ego asked {judged:.2f} m/s (peak {judged_peak:.2f}); ' if who == 'ego' else '')
    return Verdict(ok, f'asked {asked:g} m/s at {curvature:g} 1/m, computed {expected:.2f}: '
                       f'{lead}{truth} ({who} {100.0 * (judged - expected) / expected:+.1f} %)')


def _angle(a: float) -> float:
    """Wrap an angle to (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))
