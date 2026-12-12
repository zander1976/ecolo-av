"""
The tools' tests import the tools, and our ROS packages from source, as the tools do.

pytest loads this file before the tests beside it, so they import plainly, with no path
lines of their own: from tools/test.sh, or one test file alone.
"""

import importlib
from pathlib import Path
import sys

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS))
importlib.import_module('_source_tree')   # our ROS packages' source folders
# The actuator tests' pretend car (fake_car.py), for the ladder's rung tests. Last, so
# none of its test files can stand in for one of ours.
sys.path.append(str(TOOLS.parent / 'ros' / 'drivers' / 'aav_actuator_tests' / 'test'))
