"""
A Rust node on the car ends at its first panic, never lives on with a dead thread.

rclrs runs a Worker's callbacks on their own thread. A panic there kills the thread, and the
node lives on hearing nothing (ros2-rust issue 613). `panic = "abort"` in the release profile,
which colcon builds, ends the whole program instead: the locks and timeouts then see it gone
and stop the car (`pixi run sim-check --crashes` ends each one while the car drives).
"""

from pathlib import Path
import tomllib

ROOT = Path(__file__).resolve().parents[2]
# The simulator's and a laptop's screens, never on the car (aav_sim_cameras catches its own
# panic, for a computer with no GPU).
NOT_ON_THE_CAR = {'aav_dev_window', 'aav_drone', 'aav_ghost', 'aav_peer', 'aav_sim_cameras',
                  'aav_sim_nodes', 'aav_simulator', 'aav_spine_sim', 'aav_world'}


def test_every_rclrs_workspace_on_the_car_aborts_at_a_panic():
    seen, without = set(), []
    for manifest in sorted(ROOT.glob('ros/*/*/Cargo.toml')):
        data = tomllib.loads(manifest.read_text())
        package = manifest.parent.name
        if 'rclrs' not in data.get('patch', {}).get('crates-io', {}) or package in NOT_ON_THE_CAR:
            continue
        seen.add(package)
        if data.get('profile', {}).get('release', {}).get('panic') != 'abort':
            without.append(package)
    assert {'aav_ego', 'aav_stop_zone', 'aav_watchdog', 'aav_stands'} <= seen
    assert not without, f'[profile.release] panic = "abort" is missing: {without}'
