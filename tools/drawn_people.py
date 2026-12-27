#!/usr/bin/env python3
"""
People nobody wrote a test for (audit of 23 Dec, A56). No ROS.

The simulator's walkers were always the same: 1.8 m tall, 1 m/s, straight across, in plain
sight. Here a seed draws each one: a child or a tall adult, slow or jogging, at an angle,
from either side, some stepping out from behind a parked box as the car comes.

    pixi run sim-check --people-drawn 4            four people, the seed said
    pixi run sim-check --people-drawn 4 --people-seed 812     those four again

Each steps out so that, at the car's speed then, they and the car would meet. The car must
keep 0.3 m clear ahead of itself while it moves, and then reach its goal
(people_measures.judge). Used by sim_check.py; tested in tools/tests/test_drawn_people.py.
"""

from dataclasses import dataclass
import math
import os
import random

HEIGHT = (1.1, 1.95)        # m: from a child of about five
SPEED = (0.5, 2.0)          # m/s: a slow walk to a jog
ANGLE = math.radians(35.0)  # off straight across, at most, either way
AHEAD = (14.0, 24.0)        # m past the bumper
SIDE = (3.5, 5.5)           # m from the lane's middle
HIDDEN = 0.4                # the share that steps out from behind something
BOX_BEFORE = 1.6            # m nearer the car than the person: what hides them
BOX_SIDE = 3.0              # m from the lane's middle


@dataclass(frozen=True)
class Person:
    """One drawn person: metres and m/s against the car (ahead; left positive)."""

    name: str
    height: float
    width: float
    ahead: float
    side: float
    along_v: float
    side_v: float
    hidden: bool

    def case(self, model, goal=35.0):
        """Return it as a row of sim_check.py's PEOPLE."""
        return (model, self.ahead, self.side, self.along_v, self.side_v, goal)

    def box(self):
        """Return where what hides them stands (m ahead, m left), or None."""
        if not self.hidden:
            return None
        return self.ahead - BOX_BEFORE, math.copysign(BOX_SIDE, self.side)

    def words(self):
        """Say who it is, for the result line."""
        side = 'left' if self.side > 0 else 'right'
        return (f'{self.height:.2f} m tall, {math.hypot(self.along_v, self.side_v):.1f} m/s, '
                f'from {abs(self.side):.1f} m {side}, {self.ahead:.0f} m ahead'
                f'{", from behind a box" if self.hidden else ""}')


def draw(seed, n):
    """Return the `n` people of `seed`; the first few are the same whatever `n`."""
    rng = random.Random(seed)
    out = []
    for i in range(n):
        height = rng.uniform(*HEIGHT)
        side = rng.choice((-1.0, 1.0)) * rng.uniform(*SIDE)
        speed, angle = rng.uniform(*SPEED), rng.uniform(-ANGLE, ANGLE)
        out.append(Person(
            name=f'drawn-{i + 1}', height=round(height, 2),
            width=round(0.16 + 0.17 * height, 2),       # 0.35 m a child, 0.49 m an adult
            ahead=round(rng.uniform(*AHEAD), 1), side=round(side, 1),
            along_v=round(speed * math.sin(angle), 2),
            side_v=round(-math.copysign(speed * math.cos(angle), side), 2),
            hidden=rng.random() < HIDDEN))
    return out


def sdf(person):
    """Return the person's model: a post of their height and width, on the ground."""
    size = f'{person.width} {person.width} {person.height}'
    box = f'<geometry><box><size>{size}</size></box></geometry>'
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{person.name}">
    <static>true</static>
    <link name="link">
      <pose>0 0 {person.height / 2.0} 0 0 0</pose>
      <visual name="visual">{box}
        <material><diffuse>0.1 0.45 0.85 1</diffuse><ambient>0.1 0.45 0.85 1</ambient></material>
      </visual>
      <collision name="collision">{box}</collision>
    </link>
  </model>
</sdf>
"""


def write(person, folder):
    """Write its model into `folder` and return the file, for the simulator to spawn."""
    path = os.path.join(folder, person.name, 'model.sdf')
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        f.write(sdf(person))
    return path


def seed_from(args, draw_seed=None):
    """Return (how many, their seed) from sim_check's words, saying the seed; (0, None): none."""
    if '--people-drawn' not in args:
        return 0, None
    at = args.index('--people-drawn')
    count = args[at + 1] if at + 1 < len(args) else ''
    if not count.isdigit() or not int(count):
        raise SystemExit('--people-drawn takes how many: --people-drawn 4')
    given = args[args.index('--people-seed') + 1] if '--people-seed' in args[:-1] else ''
    if '--people-seed' in args and not given.isdigit():
        raise SystemExit('--people-seed takes a whole number')
    seed = int(given) if given else (
        draw_seed or random.SystemRandom().randrange)(1, 100_000)
    print(f'INFO  {count} people drawn, seed {seed} (--people-seed {seed} repeats them)',
          flush=True)
    return int(count), seed
