"""
The tools' tests import the tools, and our ROS packages from source, as the tools do.

pytest loads this file before the tests beside it, so they import plainly, with no path
lines of their own: from tools/test.sh, or one test file alone.
"""

import atexit
import importlib
import os
from pathlib import Path
import shutil
import sys
import tempfile

import pytest

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS))
importlib.import_module('_source_tree')   # our ROS packages' source folders
# The actuator tests' pretend car (fake_car.py), for the ladder's rung tests. Last, so
# none of its test files can stand in for one of ours.
sys.path.append(str(TOOLS.parent / 'ros' / 'inputs' / 'aav_actuator_tests' / 'test'))


# A tool's run writes its record into the results store (tools/results.py): never the real
# one from a test. Each test session gets its own store, removed with it.
if 'AAV_RESULTS_DIR' not in os.environ:
    _store = tempfile.mkdtemp(prefix='aav-results-test-')
    os.environ['AAV_RESULTS_DIR'] = _store
    atexit.register(shutil.rmtree, _store, True)


@pytest.fixture(scope='module')
def browser():
    """Headless Chromium for the web page's tests; skips where there is none."""
    sync = pytest.importorskip('playwright.sync_api', reason='no Playwright here')
    with sync.sync_playwright() as p:
        try:
            b = p.chromium.launch()
        except sync.Error as e:   # no Chromium downloaded here
            pytest.skip(f'no headless Chromium: {e}')
        yield b
        b.close()
