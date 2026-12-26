"""
A car the stack wasn't told about, for a scored run (audit of 23 Dec, A47).

Ravensim's car and the MPC share one model and vehicle.yaml's guesses, so a wrong number
cancels out: the stack drives the car it imagines. Here Ravensim's car gets its own
actuators, drawn each launch, while every driver still reads vehicle.yaml:

    AAV_HIDDEN_CAR=draw pixi run sim-check --obstacle     a new car, its seed said
    AAV_HIDDEN_CAR=7203 pixi run sim-check --obstacle     that car again

Unset (the default): vehicle.yaml's car, as the older scores. Used by sim_check.py and
controller_compare.py. An `actuators:=` given by hand (`--launch`) comes later, so it wins.
"""

import os
import random
import sys

# Each number: vehicle.yaml's times a factor in (from, to), or, with '+', a value itself.
# Wider than we expect of the real car: the drives of 4 Dec already gave a 5 degree
# steering offset and a top speed a third of the guess.
SPREAD = {
    'max_accel': ('x', 0.5, 1.5),
    'throttle_lag': ('x', 0.5, 3.0),
    'throttle_dead_time': ('+', 0.0, 0.3),
    'max_brake': ('x', 0.6, 1.3),
    'brake_lag': ('x', 0.5, 2.0),
    'brake_dead_time': ('+', 0.0, 0.2),
    'drag': ('x', 0.5, 3.0),
    'steer_rate': ('x', 0.6, 2.0),
    'steer_lag': ('x', 0.5, 3.0),
    'steer_dead_time': ('+', 0.0, 0.15),
    'steer_offset': ('+', -0.05, 0.05),
}


def draw(told, seed):
    """Return the hidden car's numbers for `seed`; told: vehicle.yaml's `actuators`."""
    rng = random.Random(seed)
    out = {}
    for name, (how, low, high) in SPREAD.items():
        value = rng.uniform(low, high)
        out[name] = round(value * float(told[name]) if how == 'x' else value, 4)
    return out


def launch_args(told, environ=None):
    """Return sim.launch.py's `actuators:=` for one run, and say the car; [] if not asked."""
    environ = os.environ if environ is None else environ
    given = environ.get('AAV_HIDDEN_CAR', '').strip()
    if not given:
        return []
    if given != 'draw' and not given.isdigit():
        raise SystemExit(f'AAV_HIDDEN_CAR={given}: draw, or a whole number')
    seed = int(given) if given.isdigit() else random.SystemRandom().randrange(1, 100_000)
    numbers = ','.join(f'{k}={v}' for k, v in draw(told, seed).items())
    print(f'INFO  hidden car {seed} (AAV_HIDDEN_CAR={seed} drives it again): {numbers}',
          file=sys.stdout, flush=True)
    return [f'actuators:={numbers}']
