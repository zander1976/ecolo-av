"""
The web page's little robot (web/robot.js) in headless Chromium: when it may show.

    pixi run -e webviews python -m pytest tools/tests/test_web_robot.py

Skipped where Playwright or its Chromium isn't installed. AAV_ROBOT_SHOT=FILE: its picture.
"""

import json
import os

import pytest
from test_web_page_tabs import browser, page_html, sync_playwright, WEB  # noqa: F401

pytestmark = pytest.mark.skipif(sync_playwright is None, reason='no Playwright here')


def open_robot(browser, query='?robot=now', width=1440, **said):   # noqa: F811
    """Open the page on a pretend parked car; `said` goes over what its snapshot says."""
    page = browser.new_page(viewport={'width': width, 'height': 900})
    html = page_html().replace('/*ROBOT_JS*/', (WEB.parent / 'robot.js').read_text(), 1)
    row = {'name': 'IMU', 'health': 'OK', 'rate_hz': 100.0, 'age_s': 0.0, 'detail': ''}
    snapshot = {'source': 'SIM', 'estop': False, 'calm': True, 'rows': [row], 'esp32': 'off',
                'ros': {'read': True, 'needed_live': 1, 'needed': 1, 'problems': 0,
                        'topics': []}, 'trimmed_for': 'another tab', **said}

    def serve(route):
        path = route.request.url.split('?')[0]
        if path == 'http://aav.test/':
            route.fulfill(status=200, content_type='text/html', body=html)
        elif path.endswith('/api/snapshot'):
            route.fulfill(status=200, content_type='application/json',
                          body=json.dumps(snapshot))
        else:
            route.fulfill(status=503, body='')
    page.route('**/*', serve)
    page.goto('http://aav.test/' + query)
    page.wait_for_timeout(2500)
    return page


def shows(page):
    """Return whether the robot is on the page."""
    return page.evaluate('() => getComputedStyle(document.getElementById("robot")).display'
                         ' !== "none"')


def test_it_peeks_on_a_quiet_page_and_hides_at_a_touch(browser):   # noqa: F811
    page = open_robot(browser)
    assert shows(page)
    # It covers no word of the side bar, and takes no tap.
    robot, last = page.evaluate("""() => [
      document.getElementById("robot").getBoundingClientRect().top,
      Math.max(...[...document.querySelectorAll(".side > *")]
        .map(x => x.getBoundingClientRect().bottom))]""")
    assert robot >= last
    assert page.evaluate(
        '() => getComputedStyle(document.getElementById("robot")).pointerEvents') == 'none'
    if 'AAV_ROBOT_SHOT' in os.environ:
        page.wait_for_timeout(1000)
        page.screenshot(path=os.environ['AAV_ROBOT_SHOT'])
    page.mouse.move(700, 300)
    page.wait_for_timeout(300)
    assert not shows(page)


@pytest.mark.parametrize('said', [{'calm': False}, {'estop': True, 'calm': False}])
def test_never_while_the_car_moves_or_warns(browser, said):   # noqa: F811
    assert not shows(open_robot(browser, **said))


def test_it_waits_a_minute_and_a_phone_has_no_room(browser):   # noqa: F811
    assert not shows(open_robot(browser, query=''))
    assert not shows(open_robot(browser, width=420))
    page = open_robot(browser, query='?robot=off')
    assert page.evaluate('() => document.getElementById("robot")') is None
