"""
What another vehicle says it sees is shown, never driven on (Ben, 28 Dec: "hints not facts").

A hint isn't signed: anybody on the network can invent a person, or a clear road. So nothing
that plans, steers or stops may read /world/warnings or /world/hints: not in the contract,
and not in the source. (docs/designs/2026-12-28_hints-between-vehicles.md)
"""

from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
SCREENS = {'web_views', 'web_cars', 'web_eyes', 'dev_window', 'hud'}
DRIVES = ('plan', 'control', 'safety', 'spine', 'inputs', 'pose', 'perception')
NAMES = ('/world/warnings', '/world/hints', 'msg::Warnings', 'msg::Hints', 'world_hints')


def topics():
    return yaml.safe_load((ROOT / 'docs/interfaces.yaml').read_text())['topics']


def test_only_screens_read_a_warning():
    assert set(topics()['/world/warnings']['sub']) <= SCREENS


def test_a_hint_goes_only_from_one_world_hints_to_another():
    hints = topics()['/world/hints']
    assert hints['domain'] == 'world'
    assert (hints['pub'], hints['sub']) == (['world_hints'], ['world_hints'])


def test_no_package_that_drives_names_them():
    looked = 0
    for area in DRIVES:
        for path in (ROOT / 'ros' / area).rglob('*'):
            if path.suffix not in ('.rs', '.py', '.yaml') or 'target' in path.parts:
                continue
            looked += 1
            text = path.read_text(errors='replace')
            found = [n for n in NAMES if n in text]
            assert not found, f'{path.relative_to(ROOT)} names {found}'
    assert looked > 100, 'the packages moved: this test looks at nothing'
