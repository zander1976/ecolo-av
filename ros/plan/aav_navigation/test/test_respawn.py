"""
Every node of our own in navigation.launch.py (and its follower's) comes back after it dies.

Nav2's servers were lifecycle nodes with a bond; ours are plain nodes, so the launch file
respawns them (audit 2026-11-14, "No lifecycle, bond or respawn"). No ROS needed: the
launch file is read as text.
"""

from pathlib import Path
import re

LAUNCH = Path(__file__).resolve().parents[1] / 'launch' / 'navigation.launch.py'
# The follower is its slot's part (the digital twin, step 2): a file of its own, which
# navigation.launch.py includes.
FOLLOWER = LAUNCH.with_name('part_follower.launch.py')
# Ours, in Nav2's place, with a Node call of their own: the map server (aav_costmap), the
# stop zone, the behaviour planner, the navigation group.
OURS = ('aav_costmap', 'aav_stop_zone', 'aav_behaviour', 'aav_nav_group')
# The navigation nodes start through nav_part (each its own program, or a part of the
# navigation group, aav_nav_group) and the follower through follower_spec: their Node calls
# take the package as a name, so these are checked by what they pass.
NAV_PARTS = ('aav_costmap', 'aav_planner', 'aav_navigator', 'aav_smoother')
FOLLOWERS = ('aav_mpc',)


def node_calls(text):
    """Return each Node(...) call's text, by its package."""
    calls = {}
    for match in re.finditer(r"Node\(\s*package='(\w+)'", text):
        depth, i = 0, match.start() + len('Node')
        while True:
            depth += {'(': 1, ')': -1}.get(text[i], 0)
            i += 1
            if depth == 0:
                break
        calls.setdefault(match.group(1), []).append(text[match.start():i])
    return calls


def test_each_of_our_nodes_respawns():
    calls = node_calls(LAUNCH.read_text() + FOLLOWER.read_text())
    for package in OURS:
        assert package in calls, f'{package} is not started by navigation.launch.py'
        for call in calls[package]:
            assert 'respawn=True' in call, f'{package} does not respawn'


def test_the_navigation_nodes_respawn_alone_or_in_the_group():
    launch, follower = LAUNCH.read_text(), FOLLOWER.read_text()
    for package in NAV_PARTS:
        assert re.search(rf"nav_part\([^)]*'{package}'", launch, re.S), package
    for package in FOLLOWERS:
        assert f"'{package}'" in follower, package
    # nav_part's own Node, and the follower's: both respawn.
    part = launch[launch.index('def nav_part('):launch.index('def nav_group_action(')]
    assert 'respawn=True' in part
    own = follower[follower.index('def follower('):follower.index('def follower_spec(')]
    assert 'respawn=True' in own
