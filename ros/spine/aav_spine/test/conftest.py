"""
Import the yardstick modules from source.

The Python modules in aav_spine/ beside test/ are the Rust's yardstick, and
firmware/can/gen_test_vectors.py's codec: never installed, so no Python goes to the car.
"""

from pathlib import Path
import sys

HERE = Path(__file__).resolve().parents[1]
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
