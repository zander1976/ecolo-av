"""
The repository's root, and our ROS packages' Python straight from the source tree.

A tool that needs one of our ROS packages imports this first:

    from _source_tree import ROOT
    from aav_description import vehicle

Then it runs with no colcon build and no ROS sourced. The name starts with `_` so it sorts
before every `aav_` package, as flake8's import order wants. The tools' own folder stays
first on the path; the packages' folders come next, ahead of a built copy (with
`colcon build --symlink-install` that copy is the same files).
"""

from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]

# Each folder holds the package of the same name: ros/<area>/<package>/<package>/.
PACKAGES = (
    'bringup/aav_description',
    'can_bridge/aav_legacy',
    'drivers/aav_actuator_tests',
    'drivers/aav_diffusion_planner',
    'drivers/aav_routes',
    'ego/aav_ego',
    'localization/aav_kiss_icp',
    'perception/aav_detector',
    'perception/aav_lidar',
    'safety/aav_safety',
    'sim/aav_bench',
    'sim/aav_carla',
    'sim/aav_sim_models',
)

sys.path[1:1] = [folder for folder in (str(ROOT / 'ros' / p) for p in PACKAGES)
                 if folder not in sys.path]
