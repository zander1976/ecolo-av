"""
The sensors' noise for a scored run: measured, and drawn anew each time.

Until 26 Dec every scored run used plain noise and seed 1, so "3 runs" were one sample (the
audit of 23 Dec, A49). Now each launch draws its own seed, says it, and can repeat it:

    AAV_NOISE_SEED=41822 pixi run sim-check        that run's noise again
    AAV_SENSOR_NOISE=plain pixi run sim-check      the plain noise of the older scores

Used by sim_check.py and controller_compare.py; hard_stop.py draws its own (`--seed`).
A `noise_seed:=` or `sensor_noise:=` given by hand (`--launch`) comes later on the command
line, so it wins.
"""

import os
import random

NOISES = ('measured', 'plain')


def launch_args(environ=None, draw=None):
    """Return sim.launch.py's noise arguments for one run, and say them."""
    environ = os.environ if environ is None else environ
    noise = environ.get('AAV_SENSOR_NOISE', '').strip() or NOISES[0]
    if noise not in NOISES:
        raise SystemExit(f'AAV_SENSOR_NOISE={noise}: {" or ".join(NOISES)}')
    given = environ.get('AAV_NOISE_SEED', '').strip()
    if given and not given.isdigit():
        raise SystemExit(f'AAV_NOISE_SEED={given}: a whole number')
    seed = int(given) if given else (draw or random.SystemRandom().randrange)(1, 100_000)
    print(f'INFO  sensor noise: {noise}, seed {seed} (AAV_NOISE_SEED={seed} repeats it)',
          flush=True)
    return [f'sensor_noise:={noise}', f'noise_seed:={seed}']
