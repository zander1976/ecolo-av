"""
The Orin's web page (aav_web) in a real browser: every tab and sub-tab clicked.

Exactly one of each shows as picked, and it is the one open (Ben, 20 Dec: ROS lit Tests,
Hops lit Places, Drive and Car, and three sub-tabs were red at once).

Headless Chromium through Playwright (pixi's webviews environment):

    pixi run -e webviews python -m pytest tools/tests/test_web_page_tabs.py

Skipped where Playwright or its Chromium isn't installed. The page is served as aav_web
serves it (the shared look put in), with no aav_web behind it: every /api/ call fails, as
when aav_web is gone.
"""

import json
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import pytest

try:
    from playwright.sync_api import sync_playwright
except ImportError:   # the default environment: no browser
    sync_playwright = None

ROOT = Path(__file__).resolve().parents[2]
WEB = ROOT / 'ros' / 'hud' / 'aav_hud' / 'crates' / 'web-app' / 'web' / 'index.html'
LOOK = ROOT / 'firmware' / 'spine' / 'boards' / 'esp32-umod' / 'web'
SYSTEM = ['nodes', 'ros', 'hops', 'parts', 'views']

pytestmark = pytest.mark.skipif(sync_playwright is None, reason='no Playwright here')


def page_html():
    """Return the page as aav_web's `page()` serves it."""
    return (WEB.read_text()
            .replace('/*AAV_CSS*/', (LOOK / 'aav.css').read_text(), 1)
            .replace('<!--AAV_RAVEN-->', (LOOK / 'raven.svg').read_text().rstrip(), 1)
            .replace('/*AAV_JS*/', (LOOK / 'aav.js').read_text(), 1)
            .replace('/*RESULTS_JS*/', (WEB.parent / 'results.js').read_text(), 1))


def open_page(browser, hash_='', about=None):
    """Open the page; `about`: what /api/about answers (else it fails, as every /api/)."""
    page = browser.new_page()
    errors = []
    page.on('pageerror', lambda e: errors.append(str(e)))
    html = page_html()

    def serve(route):
        url = route.request.url.split('#')[0]
        if url.rstrip('/') == 'http://aav.test':
            route.fulfill(status=200, content_type='text/html', body=html)
        elif url.endswith('/api/about') and about is not None:
            route.fulfill(status=200, content_type='application/json', body=json.dumps(about))
        else:
            route.fulfill(status=503, body='')
    page.route('**/*', serve)
    page.goto('http://aav.test/' + hash_)
    return page, errors


def picked(page):
    """Return what shows as picked: the side's top items, its sub-items, the System bar."""
    return page.evaluate("""() => {
      const on = sel => [...document.querySelectorAll(sel)]
        .filter(b => b.classList.contains("on") && b.offsetParent !== null)
        .map(b => b.dataset.top || b.dataset.tab || b.dataset.place || b.dataset.tgroup);
      return {top: on(".side > button"), sub: on(".side .sub button"),
              bar: on("#system-bar button"),
              open: [...document.querySelectorAll("section.on")].map(s => s.id)};
    }""")


def test_every_tab_and_sub_tab_picks_exactly_one(browser):
    page, errors = open_page(browser)
    assert picked(page) == {'top': ['places'], 'sub': ['lab'], 'bar': [], 'open': ['places']}
    # No headings left that look like buttons.
    assert page.locator('.side .grp').count() == 0
    assert page.locator('.side > button').all_inner_texts() == [
        'Places', 'Drive', 'Eyes', 'Car', 'Tests', 'System']
    for top in ['drive', 'car', 'tests', 'system', 'places']:
        page.click(f'.side > button[data-top="{top}"]')
        p = picked(page)
        assert p['top'] == [top], p
        if top == 'system':
            assert p['sub'] == p['bar'] and len(p['bar']) == 1, p
        elif top in ('places', 'tests'):
            assert len(p['sub']) == 1 and p['bar'] == [], p
        else:
            assert p['sub'] == [] and p['bar'] == [], p
    # Each System tab from the bar at the top, then from the side's sub-items.
    for where in ('#system-bar', '.side .sub'):
        for t in SYSTEM:
            page.click('.side > button[data-top="system"]')
            page.click(f'{where} [data-tab="{t}"]')
            p = picked(page)
            assert p == {'top': ['system'], 'sub': [t], 'bar': [t], 'open': [t]}, (where, p)
    # The last System tab is remembered.
    page.click('.side > button[data-top="car"]')
    page.click('.side > button[data-top="system"]')
    assert picked(page)['open'] == ['views']
    # The places and the test groups from the side, from another tab.
    for place in ['hall', 'lot', 'campus', 'lab']:
        page.click('.side > button[data-top="drive"]')
        page.click('.side > button[data-top="places"]')
        page.click(f'.side .sub [data-place="{place}"]')
        p = picked(page)
        assert p == {'top': ['places'], 'sub': [place], 'bar': [], 'open': ['places']}, p
        # The Places tab's own buttons agree.
        assert page.locator('#places .places button.on').all_inner_texts() == [
            page.locator(f'#places [data-place="{place}"]').inner_text()]
    for group in ['hall', 'lot', 'scores', 'perception', 'safety', 'carfits', 'performance',
                  'bench', 'jobs']:
        page.click('.side > button[data-top="tests"]')
        page.click(f'.side .sub [data-tgroup="{group}"]')
        p = picked(page)
        assert p == {'top': ['tests'], 'sub': [group], 'bar': [], 'open': ['tests']}, p
    assert errors == []
    page.close()


@pytest.mark.parametrize('hash_,open_', [('#inside', 'nodes'), ('#system', 'nodes'),
                                         ('#hops', 'hops'), ('#tests', 'tests')])
def test_addresses_open_their_tab(browser, hash_, open_):
    # /#inside, the old name, still opens System.
    page, errors = open_page(browser, hash_)
    p = picked(page)
    assert p['open'] == [open_]
    assert p['top'] == ['system' if open_ in SYSTEM else open_]
    assert errors == []
    page.close()


ABOUT = {'host': 'bens-mac', 'os': 'macos', 'views': False, 'showcase': None}


def test_a_lost_aav_web_is_red_but_calm_between_the_showcases_scenes(browser):
    # The car: aav_web gone is the red alarm.
    page, errors = open_page(browser, about=ABOUT)
    page.wait_for_function('document.getElementById("gone").style.display === "block"')
    gone = page.locator('#gone')
    assert 'NO NEWS FROM aav_web' in gone.inner_text()
    assert 'calm' not in (gone.get_attribute('class') or '')
    page.close()
    # The showcase restarting its simulator: a calm note with its caption.
    page, errors = open_page(browser, about={**ABOUT, 'showcase': 'Scene 2 of 9: a box'})
    page.wait_for_function('document.getElementById("gone").classList.contains("calm")')
    calm = page.locator('#gone').inner_text()
    assert 'Between scenes' in calm and 'Scene 2 of 9' in calm
    assert errors == []
    page.close()


def test_the_views_tab_says_when_it_has_no_views(browser):
    page, errors = open_page(browser, '#views', about=ABOUT)
    page.wait_for_selector('#views-off', state='visible')
    assert 'pixi run web-views' in page.locator('#views-off').inner_text()
    # No black windows: none shown, none loading.
    shown = page.evaluate('[...document.querySelectorAll("#vgrid .slot")]'
                          '.filter(s => !s.hidden).map(s => s.id)')
    assert shown == ['slot-graph']
    assert page.evaluate('[...document.querySelectorAll("iframe.vframe")]'
                         '.every(f => !f.getAttribute("src") || f.src === "about:blank")')
    # The top bar says where the page runs once it knows the source: here, nothing heard.
    assert page.locator('#h-where').inner_text() == 'this Mac'
    assert errors == []
    page.close()


# ---- The Car tab's Monitor (TODO 0.8 5j): fed a pretend car, as aav_web serves it ----


def monitor_view(k, cameras=True):
    """Return the k-th /api/monitor answer: the same run, one second more each time."""
    t = 10.0 + k
    pts = [[round(t - 1 + i / 10, 2), 0.0] for i in range(10)]

    def line(v):
        return [[p[0], v + 0.01 * k] for p in pts]
    cam = [{'name': n, 'hz': 10.0 if cameras else None, 'age_s': 0.0 if cameras else None,
            'picture': False} for n in ('front_left', 'front_right', 'rear')]
    return {
        'id': 7, 'now': t, 'window': 30.0,
        'lines': {'accel_z': line(9.81), 'steer_asked': line(-0.3), 'steer': line(0.3),
                  'speed_asked': line(1.0), 'speed': line(1.0), 'pitch': line(0.01),
                  'pred_pitch': line(0.012), 'lidar_points': line(28800), 'wheel_fl': line(1.0)},
        'actuators': [
            {'name': 'steering', 'unit': 'rad', 'asked': -0.3, 'actual': 0.3, 'verdict': 'STUCK',
             'why': 'asked -0.30, stays at 0.30 for 2.9 s'},
            *[{'name': n, 'unit': u, 'asked': v, 'actual': v, 'verdict': 'OK', 'why': ''}
              for n, u, v in [('throttle', '0-1', 0.1), ('brake', '0-1', 0.0),
                              ('speed', 'm/s', 1.0)]]],
        'imu': {'accel': [0.1, 0.0, 9.81 + 0.01 * k], 'gyro': [0.0, 0.0, 0.2], 'hz': 50.0},
        'wheels': {'speeds': [1.0, 1.0, None, None], 'hz': 100.0},
        'yaw_rate': 0.2,
        'body': {'on': True, 'springs': True, 'say': 'LEVEL · level', 'pitch': 0.01, 'roll': 0.0},
        'gps': {'fix': '3D FIX', 'sigma_m': 0.5, 'satellites': None, 'lat': 45.386, 'lon': -75.696,
                'alt': 70.0, 'hz': 5.0},
        'lidar': {'hz': 10.0, 'count': 28800, 'age_s': 0.0},
        'radar': {'hz': 10.0, 'count': 3, 'age_s': 0.0},
        'cameras': cam, 'battery': None}


def snapshot(cameras=True):
    """Return a snapshot with the sensors table the chips read."""
    rows = [{'name': n, 'health': h, 'age_s': 0.1, 'rate_hz': 10.0, 'detail': ''}
            for n, h in [('IMU', 'OK'), ('wheels', 'OK'), ('GPS', 'STALE'), ('lidar', 'OK'),
                         ('radar', 'OK'), ('camera', 'OK' if cameras else 'NEVER'),
                         ('battery', 'NONE'), ('steering', 'OK'), ('twist_mux', 'IDLE')]]
    return {'source': 'SIM', 'estop': False, 'esp32': 'off', 'ros': {'read': False},
            'rows': rows, 'graphs': [], 'parts': {}, 'drive': {},
            'nodes': {'read': False,
                      'off': [] if cameras else ['/sensors/camera/front_left/image_raw']}}


def open_monitor(browser, cameras=True):
    """Open the page on the Car tab with a pretend car behind /api/; every request kept."""
    page = browser.new_page(viewport={'width': 1440, 'height': 900})
    errors, asked = [], []
    page.on('pageerror', lambda e: errors.append(str(e)))
    html = page_html()

    def serve(route):
        req = route.request
        url = req.url.split('#')[0]
        asked.append((req.method, url))
        if url.rstrip('/') == 'http://aav.test':
            route.fulfill(status=200, content_type='text/html', body=html)
        elif '/api/monitor?' in url:
            k = sum(1 for _, u in asked if '/api/monitor?' in u)
            route.fulfill(status=200, content_type='application/json',
                          body=json.dumps(monitor_view(k, cameras)))
        elif '/api/snapshot' in url:
            # As aav_web answers ?tab=: made for that tab; heavy=0, the heavy parts held.
            snap = snapshot(cameras)
            query = parse_qs(urlparse(url).query)
            if 'tab' in query:
                snap['trimmed_for'] = query['tab'][0]
            if query.get('heavy') == ['0']:
                snap['held'] = True
            route.fulfill(status=200, content_type='application/json', body=json.dumps(snap))
        else:
            route.fulfill(status=503, body='')
    page.route('**/*', serve)
    page.goto('http://aav.test/')
    return page, errors, asked


def monitor_asks(asked):
    return [u for _, u in asked if '/api/monitor?' in u]


def test_the_monitor_fills_every_section_and_updates(browser):
    page, errors, asked = open_monitor(browser)
    page.wait_for_timeout(1200)
    # Not open: not asked (it listens only while the Car tab is open).
    assert monitor_asks(asked) == []
    page.click('.side > button[data-top="car"]')
    page.wait_for_function('window.aavMonitor && window.aavMonitor.now >= 12')
    first = page.evaluate('window.aavMonitor')
    text = {i: page.locator('#' + i).inner_text() for i in [
        'mon-act', 'mon-imu', 'mon-body', 'mon-gps-n', 'mon-lidar-n', 'mon-radar-n',
        'mon-cams', 'mon-bat-n']}
    assert 'STUCK' in text['mon-act'] and 'stays at 0.30' in text['mon-act']
    assert 'IMU 50.0 Hz' in text['mon-imu'] and 'wheels 100.0 Hz' in text['mon-imu']
    assert 'n/m' in text['mon-imu']   # the rear wheels: not measured
    assert 'springs' in text['mon-body']
    assert '3D FIX' in text['mon-gps-n'] and 'not sent' in text['mon-gps-n']
    assert '28800 points' in text['mon-lidar-n'] and '3 targets' in text['mon-radar-n']
    assert text['mon-cams'].count('10.0 Hz') == 3
    assert 'none in the simulator' in text['mon-bat-n']
    # The chips: the table's health, the stuck steering red, the level body.
    chips = page.evaluate('[...document.querySelectorAll("#mon-chips button")]'
                          '.map(b => [b.innerText, b.className, b.dataset.to])')
    assert ['GPS STALE', 'warn', 'mon-gps'] in chips
    assert ['steering STUCK', 'bad', 'mon-actuators'] in chips
    assert ['level body ON', 'ok', 'mon-motion'] in chips
    assert ['battery NONE', 'off', 'mon-battery'] in chips
    # Each section keeps the table's rate and last heard.
    assert 'GPS STALE 10.0 Hz, 0.1 s ago' in page.locator('#mon-gps h3').inner_text()
    # It updates: then only what is new.
    page.wait_for_function(f'window.aavMonitor.now > {first["now"]} + 1')
    later = page.evaluate('window.aavMonitor')
    assert later['lines']['accel_z'] > first['lines']['accel_z']
    assert any('since=7%3A' in u for u in monitor_asks(asked))
    # A chip goes to its graphs.
    page.click('#mon-chips button[data-to="mon-gps"]')
    page.wait_for_timeout(800)
    top = page.evaluate('document.getElementById("mon-gps").getBoundingClientRect().top')
    assert -2 <= top < 100 and page.evaluate('window.scrollY') > 0, top
    # 2 min: the whole window asked again; compact: no pictures; pause says so.
    n = len(monitor_asks(asked))
    page.click('#mon-win button[data-win="120"]')
    page.click('#mon-compact')
    page.wait_for_timeout(1200)
    fresh = monitor_asks(asked)[n:]
    assert any('window=120' in u and 'since=' not in u for u in fresh), fresh
    assert any('pictures=0' in u for u in fresh), fresh
    assert page.evaluate('document.getElementById("car").classList.contains("compact")')
    page.click('#mon-pause')
    assert 'PAUSED' in page.locator('#mon-load').inner_text()
    assert page.locator('#mon-pause').inner_text() == 'RESUME'
    # Read only: nothing but GETs.
    assert all(m == 'GET' for m, _ in asked), [a for a in asked if a[0] != 'GET']
    assert errors == []
    page.evaluate('localStorage.removeItem("aav-monitor-compact")')
    page.close()


def open_with(browser, answers):
    """Open the page on its own car, each address in `answers` answered with its JSON."""
    page = browser.new_page(viewport={'width': 1400, 'height': 900})
    errors, asked, html = [], [], page_html()
    page.on('pageerror', lambda e: errors.append(str(e)))

    def serve(route):
        url = route.request.url.split('#')[0]
        path = urlparse(url).path
        asked.append((route.request.method, url))
        if path == '/':
            route.fulfill(status=200, content_type='text/html', body=html)
        elif path == '/api/snapshot':
            route.fulfill(status=200, content_type='application/json',
                          body=json.dumps({**snapshot(), 'car': {'own': True}, 'drive': {
                              'enabled': True, 'on': True, 'why': '', 'sending': None,
                              'asked_speed': 0.0, 'asked_steer': 0.0},
                              **answers.get('snapshot', {})}))
        elif path in answers:
            route.fulfill(status=200, content_type='application/json',
                          body=json.dumps(answers[path]))
        else:
            route.fulfill(status=503, body='')
    page.route('**/*', serve)
    page.goto('http://aav.test/')
    return page, errors, asked


def test_a_job_can_be_found_and_taken(browser):
    # As docs/jobs.yaml (this environment has no YAML reader; jobs.rs tests the file).
    job = {'part': 'L', 'how': '`pixi run x`, [how](page.md#a)', 'pass': '**9** of 10',
           'left': '', 'who': '', 'done': '', 'ask': 'Does it?', 'time': '1 h', 'fools': '',
           'steps': ['Do `this`', 'Then that'], 'shows': 'It does', 'not': 'It always does',
           'photo': ''}
    part = {'needs': 'a laptop', 'code': ['tools']}
    spec = {'site': 'https://site.test/', 'code': 'https://code.test/',
            'parts': [{**part, 'id': 'L', 'title': 'Your laptop', 'stage': 'laptop'},
                      {**part, 'id': 'H', 'title': 'The hall', 'stage': 'hall'}],
            'jobs': [{**job, 'id': 'L1', 'job': 'Know', 'who': 'Sam', 'done': '2027-01-10'},
                     {**job, 'id': 'L2', 'job': '**Break** every sensor'},
                     {**job, 'id': 'H1', 'job': 'Map it', 'part': 'H', 'left': 'All of it.'}]}
    page, errors, _ = open_with(browser, {'/api/jobs': spec})
    page.click('.side > button[data-top="tests"]')
    page.wait_for_selector('#jb-list .job')
    assert page.locator('#jb-list .job').count() == len(spec['jobs'])
    assert page.locator('#jb-count').inner_text().startswith(f"1 of {len(spec['jobs'])} done")
    # Somebody has the first one: no button on it.
    assert page.locator('#jb-list .job').first.locator('a.take').count() == 0
    page.check('#jb-free')
    page.select_option('#jb-stage', 'laptop')
    assert page.locator('#jb-list .job > b').all_inner_texts() == ['L2']
    take = page.locator('#jb-list a.take').first
    issue = parse_qs(urlparse(take.get_attribute('href')).query)
    assert take.get_attribute('href').startswith('https://code.test/issues/new?')
    assert issue['title'] == ['L2: Break every sensor'] and 'It counts when' in issue['body'][0]
    assert '1. Do this' in issue['body'][0]
    # Its steps unfold, and stay so when the list is drawn again.
    assert not page.locator('#jb-list ol').is_visible()
    page.click('#jb-list summary')
    assert page.locator('#jb-list ol li').all_inner_texts() == ['Do this', 'Then that']
    page.uncheck('#jb-free')
    assert page.locator('#jb-list details[data-job="L2"] ol').is_visible()
    assert page.locator('#jb-list a', has_text='this card').nth(1).get_attribute(
        'href') == 'https://site.test/steps-0-laptop.html#l2'
    text = page.locator('#jb-list').inner_text()
    assert '**' not in text and '`' not in text   # its marks are drawn
    assert page.locator('#jb-list a', has_text='how').first.get_attribute(
        'href') == 'https://site.test/page.html#a'
    # The four first steps are kept on this computer.
    page.check('[data-four="watch"]')
    page.reload()
    page.click('.side > button[data-top="tests"]')
    assert page.is_checked('[data-four="watch"]')
    assert errors == []
    page.close()


def test_a_place_is_picked_and_a_wrong_map_is_red(browser):
    # TODO T4. The Places tab needs only that there is one: its cards are other tests'.
    row = {'kind': 'ndt', 'words': 'Where am I', 'asked': '/m/campus/ndt.pcd',
           'loaded': [{'node': 'ndt', 'path': '/m/campus/ndt.pcd', 'what': '9 points',
                       'ok': True}], 'verdict': 'ok'}
    view = {'id': 'campus', 'how': 'page', 'by_hand': [], 'rows': [row], 'wrong': False,
            'can': True, 'why': '', 'restarting': False, 'said': '',
            'places': [{'id': 'lab', 'words': 'the lab', 'has': [], 'can': False, 'missing': [
                           {'what': 'the empty room', 'job': 'B6', 'how': 'BAKE it'}]},
                       {'id': 'hall', 'words': 'the hall', 'has': ['the map'], 'can': True,
                        'missing': []},
                       {'id': 'mackenzie', 'words': 'mackenzie', 'has': ['the map'],
                        'can': True, 'missing': []}]}
    page, _, asked = open_with(browser, {'/api/places/maps': view,
                                         'snapshot': {'places': {'passes': []}}})
    asking = []

    def answer(dialog):
        asking.append(dialog.message)
        dialog.dismiss() if len(asking) == 1 else dialog.accept()
    page.on('dialog', answer)
    page.click('.side > button[data-top="places"]')
    page.wait_for_function('document.getElementById("mp-st").textContent === "CAMPUS"')
    # The lab has no map: it says which job makes it, and can't be picked.
    page.click('.places button[data-place="lab"]')
    page.wait_for_function('document.getElementById("mp-has").textContent.includes("B6")')
    assert page.is_disabled('#mp-go')
    # The hall: asked first, and a no sends nothing.
    page.click('.places button[data-place="hall"]')
    page.wait_for_function('!document.getElementById("mp-go").disabled')
    page.fill('#mp-x', '1.5')
    page.fill('#mp-yaw', '90')
    page.click('#mp-go')
    page.click('#mp-go')
    page.wait_for_timeout(200)
    assert 'REALLY at: hall' in asking[0]
    posts = [urlparse(u).query for m, u in asked if m == 'POST' and 'places/maps' in u]
    assert posts == ['do=pick&place=hall&x=1.5&y=0&yaw=1.5708']
    # An area of our own.
    page.select_option('#mp-pick', 'mackenzie')
    assert not page.is_disabled('#mp-go')
    # A node on another map: red, with both names.
    row['loaded'][0]['path'] = '/m/old/ndt.pcd'
    row['verdict'], view['wrong'], view['can'], view['why'] = 'wrong', True, False, 'moving'
    page.wait_for_function(
        'document.getElementById("mp-st").textContent.startsWith("WRONG")')
    text = page.locator('#mp-rows').inner_text()
    assert 'WRONG MAP' in text and 'old/ndt.pcd' in text and 'campus/ndt.pcd' in text
    assert page.is_disabled('#mp-go') and 'moving' in page.locator('#mp-say').inner_text()
    page.close()


def test_who_drives_is_picked_started_and_stopped(browser):
    speed = {'name': 'speed', 'words': 'speed, m/s', 'least': 0.2, 'most': 3.0, 'usual': 1.0}
    view = {'offers': [{'driver': 'pattern', 'words': 'A pattern', 'by': 'nothing',
                        'fields': [speed], 'tests': []},
                       {'driver': 'test', 'words': 'A test', 'by': 'nothing', 'fields': [],
                        'tests': [['brake', 'how far it takes to stop']]}],
            'not_now': None, 'running': None, 'seconds': 0, 'stopping': False, 'last': None,
            'lines': []}
    page, errors, asked = open_with(browser, {'/api/drivers': view})
    page.click('.side > button[data-top="drive"]')
    page.wait_for_selector('#wh-pick option[value="pattern"]', state='attached')
    assert page.is_disabled('#wh-go')   # a person drives until one is picked
    page.select_option('#wh-pick', 'pattern')
    page.fill('[data-wh="speed"]', '1.5')
    page.click('#wh-go')
    page.select_option('#wh-pick', 'test')
    page.click('#wh-go')
    view['running'] = 'the brake test'
    page.wait_for_function('!document.getElementById("wh-stop").disabled')
    page.click('#wh-stop')
    page.wait_for_timeout(200)
    # Typing a number never drives the car; stopping always gets through.
    page.select_option('#wh-pick', 'pattern')
    page.press('[data-wh="speed"]', 'ArrowUp')
    page.press('[data-wh="speed"]', '-')
    page.press('[data-wh="speed"]', 's')
    page.wait_for_timeout(200)
    drives = [urlparse(u).query for m, u in asked if m == 'POST' and '/api/drive?' in u]
    assert [q.split('&')[0] for q in drives] == ['do=stop']
    posts = [urlparse(u).query for m, u in asked if m == 'POST' and '/api/drivers?' in u]
    assert posts == ['do=start&driver=pattern&speed=1.5', 'do=start&driver=test&test=brake',
                     'do=stop']
    # A job's TRY IT brings its driver here, picked.
    page.evaluate("""() => { document.getElementById("jb-list").innerHTML =
      '<button data-try="test:brake">TRY</button>';
      show("tests"); document.querySelector("[data-try]").click(); }""")
    page.wait_for_function('document.getElementById("wh-pick").value === "test"')
    assert page.input_value('#wh-test') == 'brake' and page.is_visible('#who')
    # A refusal is said.
    page.evaluate("""() => { const real = window.fetch; window.fetch = (u, o) =>
      o && o.method === "POST" ? Promise.resolve(new Response("only a virtual car", {status: 409}))
                               : real(u, o); }""")
    page.click('#wh-stop')
    page.wait_for_function(
        'document.getElementById("wh-say").textContent.includes("only a virtual car")')
    assert errors == []
    page.close()


def test_the_eyes_draw_a_person_and_a_switch_hides_words(browser):
    person = {'from': 'things', 'colour': [255, 60, 60], 'words': 'person, 7 m',
              'lines': [[0.4, 0.3, 0.6, 0.3], [0.6, 0.3, 0.6, 0.8]], 'top': [0.5, 0.25],
              'foot': [[8.0, -0.3, 8.0, 0.3]]}
    view = {'picture': None, 'detector': True,
            'boxes': [{'words': 'person 91 %', 'sure': True, 'at': [0.4, 0.3, 0.6, 0.8]}],
            'spots': [person], 'lidar': [80, 0, 81, 2], 'radar': None, 'body': [1.4, -0.5, 1.1],
            'lines': [{'id': 1, 'level': 'Info', 'who': 'Driving', 'routine': False,
                       'text': '[navigator] a goal'},
                      {'id': 2, 'level': 'Warn', 'who': 'Driving', 'routine': False,
                       'text': '[ego] too fast'}],
            'who': ['Camera', 'Lanes', 'Driving']}
    page, errors, asked = open_with(browser, {'/api/eyes': view})
    page.wait_for_timeout(500)
    assert not any('/api/eyes' in u for _, u in asked)   # not open: not asked
    page.click('.side > button[data-top="eyes"]')
    page.wait_for_function('eyes.view !== null && eyes.lines.length > 0')
    page.wait_for_timeout(400)
    assert page.locator('#ey-det').inner_text() == 'person 91 %'
    assert '1 thing' in page.locator('#ey-near').inner_text()
    # The person's red is on the picture, and gone with its switch.
    red = """() => { const c = document.getElementById("ey-cam");
      const d = c.getContext("2d").getImageData(0, 0, c.width, c.height).data;
      let n = 0; for (let i = 0; i < d.length; i += 4)
        if (d[i] > 200 && d[i + 1] < 90 && d[i + 2] < 90 && d[i + 3] > 200) n++; return n; }"""
    assert page.evaluate(red) > 100
    page.locator('#ey-see-cam label', has_text='wireframes').locator('input').uncheck()
    page.wait_for_timeout(300)
    assert page.evaluate(red) == 0
    # Hushed: its chatter goes, its warning stays.
    assert 'a goal' in page.locator('#ey-lines').inner_text()
    page.locator('#ey-hear label', has_text='Driving').locator('input').uncheck()
    said = page.locator('#ey-lines').inner_text()
    assert 'a goal' not in said and 'too fast' in said
    assert all(m == 'GET' for m, _ in asked)
    assert errors == []
    page.evaluate('localStorage.removeItem("aav-eyes")')
    page.close()


def test_the_snapshot_asks_for_the_tab_shown(browser):
    page, errors, asked = open_monitor(browser)
    page.wait_for_timeout(600)
    page.click('.side > button[data-top="system"]')
    page.click('#system-bar button[data-tab="hops"]')
    page.wait_for_timeout(600)
    snaps = [u for _, u in asked if '/api/snapshot' in u]
    # Places first (the home), then Hops: aav_web sends only the heavy parts it draws,
    # fresh once a second, held (heavy=0) between.
    assert snaps[0].endswith('?tab=places'), snaps
    assert any(u.endswith('?tab=places&heavy=0') for u in snaps), snaps
    hops = [u for u in snaps if 'tab=hops' in u]
    assert hops and hops[0].endswith('?tab=hops'), snaps
    assert errors == []
    page.close()


def test_the_monitor_says_cameras_off_plainly(browser):
    page, errors, asked = open_monitor(browser, cameras=False)
    page.click('.side > button[data-top="car"]')
    page.wait_for_function('window.aavMonitor && window.aavMonitor.now >= 12')
    page.wait_for_timeout(600)
    assert 'started without cameras' in page.locator('#mon-cams').inner_text()
    assert page.locator('#mon-cams img').count() == 0
    chips = page.locator('#mon-chips').inner_text()
    assert 'camera OFF' in chips and 'camera NEVER' not in chips
    assert errors == []
    page.close()


def test_a_held_button_beats_with_its_own_number_and_lets_go_when_refused(browser):
    # holds.rs (26 Dec): each press a new `hold`, each beat one higher; a 409 lets go.
    page, errors = open_page(browser)
    sent, refuse_after = [], 5

    def drive(route):
        q = {k: v[0] for k, v in parse_qs(urlparse(route.request.url).query).items()}
        sent.append(q)
        beats = [s for s in sent if s['do'] == 'go' and s['hold'] == q.get('hold')]
        route.fulfill(status=409 if q['do'] == 'go' and len(beats) > refuse_after else 200,
                      body='{}')
    page.route('**/api/drive?**', drive)
    held = 'document.getElementById("go").classList.contains("held")'
    # lastOk: no aav_web answers here, and the page's own no-news rule would let go first.
    press = ('lastOk = Infinity; last = {drive: {enabled: true}, car: {own: true}}; '
             'startGo(); ' + held)
    assert page.evaluate(press)
    page.wait_for_function('!' + held, timeout=5000)      # refused: it let go by itself
    page.wait_for_timeout(200)
    first = list(sent)
    assert [int(s['n']) for s in first if s['do'] == 'go'][:6] == [1, 2, 3, 4, 5, 6]
    assert first[-1]['do'] == 'up' and len({s['hold'] for s in first}) == 1
    assert page.evaluate(press)
    page.evaluate('stopGo()')
    page.wait_for_timeout(200)
    again = sent[len(first):]
    assert again[0]['n'] == '1' and again[0]['hold'] != first[0]['hold']
    assert not errors
    page.close()


def test_car_test_asks_with_buttons_and_only_its_own_page_answers(browser):
    said = {'stands_not_now': None, 'hallway_not_now': None, 'real': True, 'running': None,
            'test': None, 'by': None, 'seconds': 0, 'stopping': False, 'question': None,
            'last': None, 'lines': []}
    page, errors, asked = open_with(browser, {'/api/cartest': said})

    def posts(what):
        return [parse_qs(urlparse(u).query, keep_blank_values=True)
                for m, u in asked if m == 'POST' and f'do={what}&' in u + '&']
    page.click('.side > button[data-top="tests"]')
    page.click('.side button[data-tgroup="hall"]')
    page.wait_for_function('!document.getElementById("ct-go").disabled')
    assert page.locator('#ct-st').inner_text() == 'THE REAL CAR'
    assert not page.locator('#ct-only').is_visible() and page.locator('#ct-repeats').is_visible()
    assert posts('beat') == []
    page.click('#ct-go')
    page.wait_for_timeout(100)
    start = posts('start')[0]
    assert start['test'] == ['hallway'] and start['repeats'] == ['3']
    me = start['by'][0]
    # It runs and asks: this page beats, and shows the question's own buttons.
    said.update(running="the hallway's speed tests", by=me, lines=['[ ] The hall is empty'],
                question={'id': '7-1', 'ask': 'Type "hallway" to start', 'number': None,
                          'buttons': [{'say': 'hallway', 'words': 'YES, START', 'does': 'go'},
                                      {'say': 'cancel', 'words': 'NO', 'does': 'stop'}]})
    page.wait_for_selector('#ct-answers button')
    assert page.locator('#ct-answers button').all_inner_texts() == ['YES, START', 'NO']
    assert 'The hall is empty' in page.locator('#ct-lines').inner_text()
    page.wait_for_timeout(1000)
    assert len(posts('beat')) >= 2 and posts('beat')[-1]['by'] == [me]
    assert posts('answer') == [], 'nothing is answered by itself'
    page.click('#ct-answers button.go')
    page.wait_for_timeout(100)
    assert posts('answer')[0]['say'] == ['hallway'] and posts('answer')[0]['id'] == ['7-1']
    # A number: what is typed stays while the page is drawn again.
    said['question'] = {'id': '7-2', 'ask': 'How long is it?', 'number': [1, 200], 'buttons': []}
    page.wait_for_selector('#ct-number')
    page.fill('#ct-number', '14.5')
    page.wait_for_timeout(700)
    page.click('[data-ct-number]')
    page.wait_for_timeout(100)
    assert posts('answer')[-1]['say'] == ['14.5']
    # Another page's: watched, stoppable, not answered, not beaten for.
    said['by'] = 'somebody-else'
    page.wait_for_function('document.getElementById("ct-say").textContent.includes("Another")')
    assert page.locator('#ct-answers button').first.is_disabled()
    n = len(posts('beat'))
    page.wait_for_timeout(900)
    assert len(posts('beat')) == n
    page.click('#ct-stop')
    # Over: the report.
    said.update(running=None, question=None, by=None, last={
        'words': 'the hallway', 'passed': True, 'how': 'passed', 'folder': '/x',
        'report': '# Stops in 0.4 m <b>'})
    page.wait_for_selector('#ct-report:not([hidden])')
    page.click('#ct-report summary')
    assert '0.4 m <b>' in page.locator('#ct-report-text').inner_text()
    assert len(posts('stop')) == 1 and errors == []
    page.close()


def test_keep_saves_the_last_minutes_from_any_place(browser):
    said = {'at': 0, 'what': 'light', 'minutes': 30, 'doing': 'light', 'have': 754,
            'bytes': 2e8, 'free': 1e11, 'waiting': 0, 'said': '', 'last': None}
    page, errors, asked = open_with(browser, {'/api/always': said})
    page.wait_for_selector('#alw:not([hidden])')
    assert '12 min 34 s' in page.locator('#alw-have').inner_text()
    assert page.locator('#alw-min').input_value() == '30'
    page.click('.places button[data-place="hall"]')
    page.fill('#alw-words', 'near the cone & back')
    page.click('#alw-keep')
    page.select_option('#alw-what', 'lidar')
    page.wait_for_timeout(100)
    posts = [parse_qs(urlparse(u).query) for m, u in asked
             if m == 'POST' and '/api/always' in u]
    assert posts[0]['do'] == ['keep'] and posts[0]['place'] == ['hall']
    assert posts[0]['words'] == ['near the cone & back']
    assert posts[1] == {'do': ['set'], 'what': ['lidar'], 'minutes': ['30']}, posts[1]
    said.update(doing=None, said='paused: the disk is nearly full. Copy the bags off')
    page.wait_for_function('document.getElementById("alw-st").textContent === "PAUSED"')
    assert errors == []


def test_the_map_editor_is_the_garages_on_this_computer_only(browser):
    # The car has no maps to edit: its page, opened from a laptop, says where; no dead link.
    page, errors = open_page(browser)
    page.evaluate('plStep = "process"; copyShown = true; copyNow(null, false)')
    assert page.evaluate('!document.getElementById("pl-edit").hidden')
    assert page.evaluate('document.getElementById("pl-edit-go").hidden')
    assert 'pixi run virtualcar' in page.evaluate(
        'document.getElementById("pl-edit-say").textContent')
    page.evaluate('plStep = "map"; copyNow(null, false)')
    assert page.evaluate('document.getElementById("pl-edit").hidden')
    assert not errors
    page.close()
