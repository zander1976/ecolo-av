"""
The map editor's page (map-edit-web) in a real browser, on a map made here.

A parked car boxed and deleted, a road drawn, joined, moved and undone, a stop line, a sign
and a crossing put on it, saved as a new map, and checked by a second person: each by the
mouse and the buttons, then read back from the files.

    pixi run -e webviews python -m pytest tools/tests/test_map_editor_page.py

Skipped where Playwright or its Chromium isn't installed, or the program isn't built
(tools/test.sh's cargo test builds it).
"""

from pathlib import Path
import re
import socket
import subprocess
import time

import pytest

try:
    from playwright.sync_api import sync_playwright
except ImportError:   # the default environment: no browser
    sync_playwright = None

ROOT = Path(__file__).resolve().parents[2]
TARGET = ROOT / 'ros/bringup/aav_description/map-edit-web/target'
PROGRAM = next((p for p in (TARGET / 'debug/map-edit-web', TARGET / 'release/map-edit-web')
                if p.exists()), None)

pytestmark = pytest.mark.skipif(sync_playwright is None or PROGRAM is None,
                                reason='no Playwright, or map-edit-web not built')


def write_map(folder):
    """Write a map as map-drive does: walls round 40 x 24 m, a parked car at x 9-13, y 14-16."""
    folder.mkdir(parents=True)
    points = [(i / 10, y, 1.0) for i in range(400) for y in (0.5, 23.5)]
    points += [(9 + i / 10, 14 + j / 10, 1.2) for i in range(40) for j in range(20)]
    (folder / 'ndt.pcd').write_text(
        '# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
        f'WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(points)}\n'
        'DATA ascii\n' + ''.join(f'{x} {y} {z}\n' for x, y, z in points))
    (folder / 'map2d.pgm').write_bytes(b'P5\n160 96\n255\n' + bytes([254]) * (160 * 96))
    (folder / 'map2d.yaml').write_text(
        'image: map2d.pgm\nmode: trinary\nresolution: 0.25\norigin: [0.0, 0.0, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')


@pytest.fixture
def site(tmp_path):
    write_map(tmp_path / 'bags/lot/map')
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        port = s.getsockname()[1]
    program = subprocess.Popen([PROGRAM, '--repo', tmp_path, '--port', str(port)],
                               stdout=subprocess.PIPE, text=True)
    try:
        assert str(port) in program.stdout.readline()
        yield tmp_path, f'http://localhost:{port}/'
    finally:
        program.kill()
        program.wait()


class Hand:
    """A person at the page: tools by name, places in metres on the map."""

    def __init__(self, page):
        self.page = page

    def tool(self, name):
        self.page.click(f'[data-tool={name}]')

    def at(self, x, y):
        return self.page.evaluate(
            '([x, y]) => { const r = canvas.getBoundingClientRect(), q = px([x, y]);'
            ' return [r.left + q[0], r.top + q[1]]; }', [x, y])

    def click(self, x, y):
        self.page.mouse.click(*self.at(x, y))

    def drag(self, a, b):
        self.page.mouse.move(*self.at(*a))
        self.page.mouse.down()
        self.page.mouse.move(*self.at(*b), steps=4)
        self.page.mouse.up()

    def edits(self, count):
        self.page.wait_for_function('n => map.edits.length === n && !busy', arg=count)


def test_a_person_tidies_a_map_and_draws_its_road(site):
    root, url = site
    with sync_playwright() as p:
        try:
            browser = p.chromium.launch()
        except Exception as e:   # its Chromium not downloaded
            pytest.skip(str(e).splitlines()[0])
        page = browser.new_page(viewport={'width': 1300, 'height': 850})
        errors = []
        page.on('pageerror', lambda e: errors.append(str(e)))
        page.on('dialog', lambda d: d.accept())
        page.goto(url)
        page.wait_for_function('document.getElementById("maps").options.length === 2')
        page.select_option('#maps', 'bags/lot/map')
        page.wait_for_function('map && pics.points && pics.grid')
        hand = Hand(page)

        # The parked car goes.
        hand.tool('box')
        assert page.is_disabled('#del')
        hand.drag((8, 13), (14, 17))
        page.click('#del')
        hand.edits(1)
        assert page.evaluate('map.removed') == 800

        # A road in two pieces, both ways: they are joined.
        hand.tool('lane')
        page.check('#both')
        for x, y in ((3, 8), (18, 8)):
            hand.click(x, y)
        page.click('#lanedone')
        hand.edits(2)
        for x, y in ((18.4, 8.2), (28, 9), (36, 14)):
            hand.click(x, y)
        page.keyboard.press('Enter')
        hand.edits(3)
        assert page.evaluate('map.lanes.map(l => l.next.length)') == [1, 0, 0, 1]

        # A stop line at the end of one lane, a sign, a crossing.
        hand.tool('stop')
        hand.click(17, 6.5)
        hand.edits(4)
        hand.tool('sign')
        hand.click(18, 4)
        hand.edits(5)
        hand.tool('crossing')
        hand.drag((22, 4), (25, 12))
        hand.edits(6)

        # The sign moved, a lane deleted; the lane back again, by the keyboard.
        hand.tool('pick')
        hand.drag((18, 4), (19, 4.5))
        hand.edits(7)
        x, y = page.evaluate('map.signs[0].at_m')
        assert abs(x - 19) < 0.2 and abs(y - 4.5) < 0.2
        hand.click(8, 9.5)
        page.keyboard.press('Delete')
        hand.edits(8)
        assert page.evaluate('map.lanes.length') == 3
        page.keyboard.press('Control+z')
        hand.edits(7)
        page.click('#redo')
        hand.edits(8)
        page.click('#undo')
        hand.edits(7)

        # A stop line where there is no lane: said, and nothing changes.
        hand.tool('stop')
        hand.click(30, 20)
        page.wait_for_function('document.getElementById("said").className === "fail"')
        assert 'no lane here' in page.inner_text('#said')

        # Not without a name; then a new map, checked by somebody else.
        page.click('#save')
        page.wait_for_function('document.getElementById("said").textContent.includes("name")')
        page.fill('#by', 'Ada')
        page.click('#save')
        page.wait_for_function('map.id === "bags/lot/map-edit-1"')
        page.click('#check')
        page.wait_for_function('document.getElementById("said").textContent.includes("Ada")')
        page.fill('#by', 'Bo')
        page.click('#check')
        page.wait_for_function('map.checked_by === "Bo"')
        assert page.is_hidden('#check')
        assert errors == []
        browser.close()

    new, old = root / 'bags/lot/map-edit-1', root / 'bags/lot/map'
    assert sorted(f.name for f in old.iterdir()) == ['map2d.pgm', 'map2d.yaml', 'ndt.pcd']
    assert re.search('^approved_by: Bo$', (new / 'approval.yaml').read_text(), re.M)
    assert re.search('^edited_by: Ada$', (new / 'edits.yaml').read_text(), re.M)
    marks = (new / 'marks.yaml').read_text()
    assert (marks.count('at_m:'), marks.count('region:')) == (1, 1)
    lanes = ''.join(f.read_text() for f in (new / 'chunks/lanemap').glob('*.yaml'))
    assert (lanes.count('left:'), lanes.count('stop:')) == (4, 1), lanes
    assert re.search(r'^POINTS 800$', (new / 'ndt.pcd').read_bytes().decode('latin-1'), re.M)
