"""
Comments that switch a check off may only get fewer (Ben, 10 Dec).

A new `noqa`, `#[allow(...)]` or `shellcheck disable` hides a problem, and the next person
copies it. If this fails, fix the code instead. Removed some? Lower the number here.
Rust's `#[expect(...)]` counts too, but is the one to use: Rust says when it's not needed.
"""

from collections import Counter
from pathlib import Path
import re
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[2]
# E402 and I100 are free: imports after ROS's environment or matplotlib's backend is set,
# or after the path line a script loaded by file (gen_vectors.py) or with -I still needs.
FREE = {'E402', 'I100'}
MOST = {'python': 17, 'rust': 50, 'shell': 19}


def lines(pattern, files):
    if not (ROOT / '.git').exists():
        pytest.skip('not a git checkout')
    out = subprocess.run(['git', 'grep', '-hE', pattern, '--', files, ':!archive',
                          ':!tools/tests/test_suppressions.py'],
                         cwd=ROOT, capture_output=True, text=True)
    return out.stdout.splitlines()


def counts():
    found = Counter()
    for line in lines('# *noqa|# *type: *ignore|# *pylint: *disable', '*.py'):
        codes = re.search(r'noqa: ?([A-Z]+\d+(?:, ?[A-Z]+\d+)*)', line)
        found['python'] += not codes or bool(set(re.split(', ?', codes[1])) - FREE)
    found['rust'] = len(lines(r'#!?\[(allow|expect)\(|cfg_attr\(.*(allow|expect)\(', '*.rs'))
    found['shell'] = len(lines('shellcheck disable', '*.sh'))
    return found


@pytest.mark.parametrize('language', MOST)
def test_no_new_suppressions(language):
    n = counts()[language]
    assert n <= MOST[language], f'{n} in {language}, {MOST[language]} allowed: fix the code'
