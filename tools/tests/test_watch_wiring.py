"""
Which Rust nodes watch themselves (aav_watch; docs/designs/2026-12-21_watching-ros.md).

Step 6 wired every Rust ROS node with watch-rclrs but the safety locks, which wait for
step 5's numbers (the design's W10), and a few others, each skipped for a reason below.
These checks keep it so: a lock that starts watching itself, or a new node that is in
neither list, fails here until someone decides.
"""

from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[2]

# A crate is a ROS node's when its sources make a publisher, subscription or timer.
ROS = re.compile(r'\bcreate_(?:publisher|subscription|timer_repeating)\b')

# The safety locks and the e-stop's way to the car: never wired until step 5 says so.
LOCKS = {
    'ros/safety/aav_stop_zone/crates/stop-zone-node': 'the stop zone',
    'ros/safety/aav_watchdog/crates/watchdog-node': 'the sensor watchdog',
    'ros/safety/aav_io_mux/crates/io-mux-node': 'the output mux and the sensor mux (twist_mux '
                                                'beside them)',
    'ros/safety/aav_safety/crates/safety-node': 'the geofence, the stop hold, the goal leash',
    'ros/safety/aav_joy_alive/crates/joy-alive-node': "the joystick's deadman",
    'ros/safety/aav_self_test/crates/self-test-node': 'the boot self-test, which gates arming',
    'ros/control/aav_ego/crates/ego-node': "ego's limits (look_ahead shares its program)",
    'ros/spine/aav_spine/crates/bridge-node': "the e-stop's way to the spine (CAN)",
    'ros/spine/aav_legacy/crates/legacy-node': "the e-stop's way to the 2025-26 ESP32",
    'ros/sim/aav_spine_sim/crates/spine-sim': "the spine's stand-in, the e-stop path's twin",
}

# Not locks, not wired yet: the screens (their own frame loops, on the Pi or a laptop,
# not in the run step 5 measures), and the libraries.
LATER = {
    'ros/bringup/aav_watch/crates/car-timer': "the clock of every node's timers, a library",
    'ros/bringup/aav_watch/crates/map-loaded': 'says which map a node loaded, a library',
    'ros/bringup/aav_watch/crates/watch-rclrs': 'the watch itself',
    'ros/hud/aav_hud/crates/debug-app': 'a screen',
    'ros/hud/aav_hud/crates/hud-app': 'a screen',
    'ros/hud/aav_hud/crates/map-app': 'a screen',
    'ros/hud/aav_hud/crates/panel-feed': 'a screen',
    'ros/hud/aav_hud/crates/web-app': "a screen (it reads every node's health)",
    'ros/view/aav_dev_window/crates/feed-ros': 'a screen',
    'ros/view/aav_world/crates/world-app': 'a screen',
}


def node_crates():
    """Return each Rust crate under ros/ that is a ROS node's, with its sources' text."""
    found = {}
    for src in sorted((ROOT / 'ros').glob('*/*/crates/*/src')):
        text = '\n'.join(p.read_text(errors='replace') for p in sorted(src.rglob('*.rs')))
        if ROS.search(text):
            found[src.parent.relative_to(ROOT).as_posix()] = text
    return found


def test_no_safety_lock_watches_itself():
    crates = node_crates()
    for crate, what in LOCKS.items():
        assert crate in crates, f'{crate} moved: update this list'
        assert 'watch_rclrs' not in crates[crate], (
            f'{crate} ({what}) is a safety lock: not wired until step 5 (W10)')


def test_every_other_node_watches_itself():
    unwired = [crate for crate, text in node_crates().items()
               if 'watch_rclrs' not in text and crate not in LOCKS and crate not in LATER]
    assert not unwired, f'wire these with watch-rclrs, or list them here: {unwired}'


def test_the_lists_name_only_real_crates():
    crates = node_crates()
    for crate in LATER:
        assert crate in crates, f'{crate} moved: update this list'
